"""Listen for F407 physical key presses; each new run scans once using the right camera."""
import argparse
import errno
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import json
from pathlib import Path
import sys
import time

from adaptive_pick_controller import AdaptivePickController
from mango_detector import MODEL, MangoDetector
from depthless_scout import DepthlessTracks
from pick_sight import load_front_mount, set_front_mount
from rdk_pick import FrontSight
from right_background import RightBackground
from row_scout import (FRONT_CAMERA_SERIAL, Journal, ObservedMotionInventory, Scout,
                       continuous_sighting, observed_stop, set_adaptive_controller, sightings, stroke_overtravel)
from x5_pick_link import PickError, RowLink, RowMotion, RowReceipt


class RightInventory(ObservedMotionInventory):
    def side(self, active):
        return 'right'

    def source_serial(self, active):
        return FRONT_CAMERA_SERIAL

    def matches(self,t,f,pos,at,s):
        if t.depth_track_id is not None and f.depth_track_id is not None:
            return t.depth_track_id==f.depth_track_id and 0<=at-t.last_at<1.6
        return super().matches(t,f,pos,at,s)

    def plan(self,t,f,at,s,active,direction,earliest,pos,*,single_box):
        if f.depth_source=='measured':
            return super().plan(t,f,at,s,active,direction,earliest,pos,single_box=single_box)
        # An inferred fruit position must never enter the stereo sample buffer.
        if f.depth_track_id is None or f.motion_rate is None or f.mark is None:
            return None,'awaiting_observed_motion',False
        stop=observed_stop(f,s,earliest,f.motion_rate,f.motion_span_mm,goal_mm=self.goal_mm)
        if stop is not None:
            reason='reachable_on_route'
        elif observed_stop(f,s,earliest,f.motion_rate,f.motion_span_mm,
                           require_interval=False,goal_mm=self.goal_mm) is not None:
            reason='estimated_stroke_interval_outside_calibration_or_travel'
        else:
            reason='out_of_reach' if f.reason=='out_of_reach' else 'no_measured_station_ahead'
        return stop,reason,stop is not None and t.stop is not None and abs(stop-t.stop)<=10


class RightJournal(Journal):
    inventory_type = RightInventory
    geometry_id = 'right_k1_AY4J53100HG_135_observed_motion_v1'
    camera_serials_by_body_side = {'right': FRONT_CAMERA_SERIAL}

    def __init__(self, folder, run, active_side):
        super().__init__(folder, run, active_side)
        self.run_metadata = {
            'source_serial': FRONT_CAMERA_SERIAL, 'camera_side': 'right',
            'arm_ids': [1, 3, 5], 'arm_side': 'left',
            'target_point_reference': FRONT_CAMERA_SERIAL,
            'raw_observations': f'right-{run}.jsonl',
        }


class RightScout(Scout):
    required_streams = (True,)
    source_serial = FRONT_CAMERA_SERIAL
    journal_type = RightJournal
    last_hint_frame = float('-inf')
    retry_after = float('-inf')

    def __init__(self,link,folder,active_side='left',clock=time.monotonic,*,calibration=None,hint_threshold=.60,allow_prior=False,rolling_pick=False):
        super().__init__(link,folder,active_side,clock,allow_prior=allow_prior,rolling_pick=rolling_pick)
        self.depthless=DepthlessTracks(calibration) if calibration is not None else None
        self.last_clear_frame=None
        self.last_hint_kind=None
        self.hint_threshold=hint_threshold

    def usable_camera_frame(self,report):
        # SharedCamera has delivered a paired, timestamped RGB-D exposure.
        # A zero-filled depth image still has a usable colour frame.
        return report.get('status') in ('observed','empty_depth')

    def minimum_stop_mm(self, motion, now):
        if motion.phase != 'scout':
            return super().minimum_stop_mm(motion, now)
        speed=max(0.,motion.v_mm_s)
        age=max(0.,now-motion.received_at)
        read_brake=getattr(self.link,'braking_at',None)
        brake=read_brake(motion,now) if read_brake else None
        # Older packets only carry actual speed; use the narrower ridge stopping
        # envelope. A new exposure after slowdown can still reserve a closer stop.
        decel=350.
        floor=0.
        if brake is not None:
            speed=max(speed,brake.command_mm_s)
            decel=brake.decel_mm_s2
            floor=brake.distance_mm  # Includes F407's OPEN positive-acceleration release.
        distance=max(floor,.42*speed+speed*speed/(2*decel))
        return motion.s_mm+speed*age+distance

    def event(self, event):
        journal = self.journal
        if (isinstance(event, RowReceipt) and event.command == 'plan' and event.status == 'not_ready'
                and journal and journal.pending and event.run_id == journal.run
                and event.target_id == journal.pending['token'] and journal.pending['action'] == 'plan'
                and self.motion.phase == 'scout'):
            p = journal.pending
            t = journal.inventory.targets[p['id']-1]
            if t.rejected_stop_mm is None and self.motion.s_mm <= p['stop']+10:
                t.rejected_stop_mm = p['stop']
                t.stop, t.streak = None, 0
                self.retry_after = event.received_at
                journal.finish('pending', 'awaiting_new_station_after_rejection')
                return
            journal.finish('skipped', 'station_passed' if self.motion.s_mm > p['stop']+10
                           else 'replanned_station_rejected')
            return
        super().event(event)

    def tick(self):
        if self.motion and self.motion.phase=='scout' and self.journal:
            now=self.clock()
            for t in self.journal.inventory.targets:
                if (t.rejected_stop_mm is not None and t.status in ('candidate','pending')
                        and not (self.journal.pending and self.journal.pending['id']==t.id)
                        and self.motion.s_mm > t.rejected_stop_mm+10 and now-t.last_at >= 1.6):
                    t.status,t.reason='skipped','station_passed_after_rejection'
                    self.journal.dirty=True
        super().tick()

    def range_sightings(self,report,fruits):
        at=report['rgb_epoch']
        motion=self.link.frame_state_at(at,self.journal.run)
        report['capture_motion']=motion
        views=fruits if self.usable_camera_frame(report) else []
        results=self.depthless.update_many(at,motion,views,background=report.get('background_pose'))
        decisions=[]
        resolved=[]
        for fruit,(estimate,track_id,reason,evidence) in zip(views,results):
            decision={'reason':reason,'evidence':evidence,'track_id':track_id}
            if estimate is None:
                f=replace(fruit,depth_track_id=track_id)
                if reason=='ambiguous_identity':
                    # Even a valid range cannot tell which crossing fruit owns a reservation.
                    f=replace(f,reason='overlapping_targets')
            else:
                f=replace(estimate.sighting,depth_source=estimate.source,depth_track_id=track_id,
                          motion_rate=estimate.motion_rate if estimate.source!='measured' else None,
                          motion_span_mm=estimate.motion_span_mm,station_confirmed=estimate.station_confirmed,
                          surface_min_mm=estimate.surface_min_mm,surface_max_mm=estimate.surface_max_mm)
                decision.update(source=f.depth_source,mark=f.mark,point_mm=f.point,surface_mm=f.surface,
                    stroke_mm=f.stroke,rate_per_mm=f.motion_rate,fit_span_mm=f.motion_span_mm,
                    station_confirmed=f.station_confirmed,measured_at=estimate.measured_at,
                    measured_surface_mm=estimate.measured_surface_mm,
                    surface_interval_mm=(f.surface_min_mm,f.surface_max_mm),range_basis=estimate.range_basis)
            resolved.append(f)
            decisions.append(decision)
        report['depth_decision']=(decisions[0] if len(decisions)==1 else
            {'reason':'multiple_boxes' if decisions else 'no_usable_boxes','targets':decisions})
        return resolved

    def frame_sightings(self, report, active, secondary):
        if report['rgb_epoch'] <= self.retry_after:
            return []
        fruits = super().frame_sightings(report, active, secondary)
        # This entry uses the green-mango-only detector. A 2D box can request
        # observation speed while its fruit surface is still missing depth.
        at = report['rgb_epoch']
        if self.depthless is not None and active and self.motion.direction==-1:
            fruits=self.range_sightings(report,fruits)
        if active:
            fruits=[continuous_sighting(f) if f.depth_track_id is not None else f for f in fruits]
        report['observe_hint']='not_requested'
        scouting=(active and self.motion.phase=='scout' and self.motion.pose_valid
                  and not self.motion.target_id and not self.journal.pending)
        tracking=any(0<=at-t.last_at<1.6 and t.status in ('candidate','pending','unreachable')
                     for t in self.journal.inventory.targets)
        empty=(scouting and report.get('status')=='observed' and report.get('yolo_boxes')==[]
               and report.get('clear_view_quality') is True and not tracking and 0<=self.clock()-at<=.5)
        clear=(empty and self.last_clear_frame is not None and 0<at-self.last_clear_frame<=.75)
        self.last_clear_frame=at if empty else None
        positive=scouting and self.usable_camera_frame(report) and any(f.score>=self.hint_threshold for f in fruits)
        kind='observe' if positive else 'clear'
        if (positive or clear) and at>self.last_hint_frame and (
                kind!=self.last_hint_kind or at-self.last_hint_frame>=.2):
            try:
                send=self.link.observe_right if positive else self.link.clear_right
                if send(self.journal.run, at):
                    self.last_hint_frame = at
                    self.last_hint_kind = kind
                    report['observe_hint']='sent' if positive else 'clear_sent'
                else:
                    report['observe_hint']='no_scouting_pose_pair'
            except PickError:
                report['observe_hint']='expired'
            except OSError as exc:
                if exc.errno not in TRANSIENT_LINK_ERRORS:
                    raise
                report['observe_hint']='link_unavailable'
        return fruits


def log_observation(out, report, scout, result_at):
    raw = [continuous_sighting(f) for f in sightings(report, active=True)]
    at=report['rgb_epoch']
    m=scout.motion
    read_brake=getattr(scout.link,'braking_at',None)
    brake=read_brake(m,result_at) if read_brake and m.phase=='scout' and m.pose_valid else None
    out.write(json.dumps({
        'capture_monotonic_s': at, 'result_monotonic_s':result_at, 'serial': FRONT_CAMERA_SERIAL,
        'capture_to_result_ms':round((result_at-at)*1000.,1),
        'capture_motion':(report['capture_motion'] if 'capture_motion' in report
                          else scout.link.frame_state_at(at,m.run_id)),
        'latest_motion':{'board_ms':m.board_ms,'received_monotonic_s':m.received_at,
                         'phase':m.phase,'pose_valid':m.pose_valid,'target_token':m.target_id,'s_mm':m.s_mm,
                         'v_mm_s':m.v_mm_s,'yaw_deg':m.yaw_deg,
                         'brake':None if brake is None else {'command_mm_s':brake.command_mm_s,
                             'decel_mm_s2':brake.decel_mm_s2,'distance_mm':brake.distance_mm}},
        'observation_speed_hint':report.get('observe_hint','not_evaluated'),
        'clear_view_quality':report.get('clear_view_quality'),
        'depth_decision':report.get('depth_decision'),'background_pose':report.get('background_pose'),
        'status': report['status'], 'targets': [
            {'bbox': f.box, 'score': f.score, 'camera_center_mm': f.point,
             'optical_surface_mm': f.surface, 'range_status':b.get('range_status'),
             'range_method':b.get('range_method'),
             'support_pixels':b.get('support_pixels'),'geometry_reason':f.reason,
             'mark':f.mark,'lift_height_mm':f.lift_height_mm,'stroke_mm':f.stroke,
             'required_stroke_mm':f.stroke,'excess_mm':stroke_overtravel(f.stroke)}
            for f,b in zip(raw,report['yolo_boxes'])],
    }, allow_nan=False) + chr(10))


TRANSIENT_LINK_ERRORS = (errno.ENETUNREACH, errno.ENETDOWN, errno.EHOSTUNREACH, errno.ECONNREFUSED)

def poll(link, timeout):
    try:
        return link.poll(timeout)
    except OSError as exc:
        if exc.errno not in TRANSIENT_LINK_ERRORS:
            raise
        time.sleep(.1)
        return []


def wait_for_trigger(link, events, started, folder, idle=None):
    while True:
        if not events:
            if idle is not None: idle()
            events.extend(poll(link, .1))
            continue
        event = events.popleft()
        if not (isinstance(event, RowMotion) and event.run_id and event.phase == 'wait'):
            continue
        if event.run_id in started:
            continue
        started.add(event.run_id)
        path = folder / f'run-{event.run_id}.json'
        if path.is_file() and json.loads(path.read_text(encoding='utf8'))['phase'] in ('done', 'fault', 'interrupted'):
            continue
        return event


def run_pass(link, camera, folder, trigger, events, started, pool, preview=None):
    source = '横移命令' if trigger.auto_pick_jog else '按键触发'
    print(f'{source} run={trigger.run_id}；开始右相机识别', flush=True)
    camera.background.reset()
    bpu_thresh = .30 if getattr(camera.detector, '_bpu_channels', 7) == 5 else .16
    scout = RightScout(link, folder, calibration=camera.cal,
                       hint_threshold=bpu_thresh if getattr(camera.detector, '_bpu', False) is True else .60,
                       allow_prior=True, rolling_pick=False)
    scout.event(trigger)
    if scout.journal is None:
        return 1
    pending = None
    frames = deque(maxlen=8)
    path = folder / f'right-{trigger.run_id}.jsonl'
    with path.open('a', encoding='utf8', buffering=1) as raw:
        try:
            while not scout.done:
                if not events:
                    events.extend(poll(link, .012))
                while events and not scout.done:
                    event = events.popleft()
                    if event.run_id != trigger.run_id:
                        if isinstance(event, RowMotion) and event.run_id and event.run_id not in started:
                            # A new board run supersedes this one even when the last
                            # terminal datagram was lost. Leave the new WAIT for the listener.
                            events.appendleft(event)
                            if scout.journal.pending:
                                scout.journal.finish('unknown_result', 'run_changed')
                            scout.journal.phase = 'interrupted'
                            return 1
                        continue
                    scout.event(event)
                    if preview is not None and isinstance(event, RowMotion):
                        preview.phase = event.phase
                    if preview is not None and isinstance(event, RowReceipt):
                        preview.load_result(scout.journal.file)
                if scout.done:
                    break
                if pending is not None and pending.done():
                    result = pending.result()
                    pending = None
                    if result is not None and result[0]['rgb_epoch'] >= trigger.received_at:
                        if len(frames)==frames.maxlen:
                            row,at=frames.popleft()
                            log_observation(raw,row,scout,at)
                        frames.append((result[0],time.monotonic()))
                while frames and scout.frame(True, frames[0][0], None):
                    row,at=frames.popleft()
                    log_observation(raw,row,scout,at)
                try:
                    scout.tick()
                except OSError as exc:
                    if exc.errno not in TRANSIENT_LINK_ERRORS:
                        raise
                    time.sleep(.1)
                if pending is None and time.monotonic() - scout.motion.received_at <= .3:
                    if hasattr(camera.detector, 'precise_fallback'):
                        camera.detector.precise_fallback = (scout.motion.phase == 'station')
                    pending = pool.submit(camera.read_report, captured_after=trigger.received_at)
        finally:
            if hasattr(camera.detector, 'precise_fallback'):
                camera.detector.precise_fallback = False
            if pending is not None:
                pending.cancel()
            for row,at in frames:
                log_observation(raw,row,scout,at)
            scout.journal.save(True)
    return int(scout.motion.phase == 'fault')


def run(link, args):
    args.output.mkdir(parents=True, exist_ok=True)
    ctrl = AdaptivePickController(args.output / 'adaptive_control_state.json')
    set_adaptive_controller(ctrl)
    print(f'已加载自适应阻抗RL+BO控制器 ({ctrl.stats.get("runs", 0)} 趟样本): {ctrl.params}', flush=True)
    camera = FrontSight(args.factory, args.shm, args.stream_map, MangoDetector(args.model))
    camera.background=RightBackground(camera.cal)
    events = deque()
    started = set()
    preview=None
    if getattr(args,'field_preview',None):
        from field_preview import FieldPreview
        preview=FieldPreview(args.field_preview,args.output,link)
        camera.preview=preview
    with ThreadPoolExecutor(max_workers=1) as pool:
        while True:
            print(f'等待 F407 四向按键；右相机 {FRONT_CAMERA_SERIAL}，左臂 ID1/3/5', flush=True)
            if hasattr(camera.detector, 'precise_fallback'):
                camera.detector.precise_fallback = True
            idle=(lambda:preview.idle(pool,camera)) if preview is not None else None
            trigger=wait_for_trigger(link,events,started,args.output,idle)
            if preview is not None:
                preview.run_id,preview.phase=trigger.run_id,'wait'
            status=run_pass(link,camera,args.output,trigger,events,started,pool,preview)
            if preview is not None:
                preview.load_result(args.output/f'run-{trigger.run_id}.json')
                preview.run_id,preview.phase=None,'idle'
            if args.once: return status


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--factory', type=Path, default=Path(__file__).resolve().parent/'factory')
    parser.add_argument('--shm', default='/dev/shm')
    parser.add_argument('--stream-map', type=Path, default=Path.home()/'projects/mango_robot/dual_camera/rgbd_status.json')
    parser.add_argument('--model', type=Path, default=MODEL)
    parser.add_argument('--output', type=Path, default=Path.home()/'projects/mango_robot/right_k1_runs')
    parser.add_argument('--once', action='store_true', help='完成一趟后退出')
    parser.add_argument('--field-preview',type=Path,help='publish matched native RGB, depth and detections for the field workstation')
    parser.add_argument('--front-mount', type=Path,
                        default=Path(__file__).resolve().parent / 'front_camera_mount.json',
                        help='front camera mount config JSON')
    args = parser.parse_args(argv)
    if args.front_mount and args.front_mount.is_file():
        active = load_front_mount(args.front_mount)
        set_front_mount(active)
        print(f'已加载前置相机安装参数: pitch={active.pitch_deg:.1f}deg height={active.camera_height_mm:.1f}mm speed_range={active.speed_range}', flush=True)
    with RowLink.open(right_k1=True) as link:
        return run(link, args)


if __name__ == '__main__':
    sys.exit(main())

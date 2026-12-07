"""Run one parked, camera-side fruit cycle over the PC USB-CAN adapter."""
from dataclasses import asdict
from contextlib import ExitStack
from datetime import datetime
import json
import math
from pathlib import Path
import tempfile
import time

import arm_usbcan as motor
import pc_pick
import pick_sight

LIFT, SLIDE, JAW = 1, 3, 5
JAW_OPEN = motor.ID5_PICK_OPEN_DEG
CAPTURE_SECONDS = .9
PREEXTEND_LIMIT_MM = 100.
FINAL_APPROACH_MM = 40.
# Near-full opening strokes in the ID5 logs take about 0.9 s.
NEAR_FULL_OPEN_DEG = 3300.


class _DetachExpired(Exception):
    """Vision changed while preparing the slide; no slide command has been sent."""


class PullObservation:
    """One camera connection, one selected low fruit and one grip attempt."""
    MAX_EVENT_AGE = .20

    def __init__(self,sight,token,log,allow_motion):
        self.sight,self.token,self.log=sight,token,log
        self.allow_motion=allow_motion
        self.started=None
        self.observed=None
        self.received=None
        self.lift_ready=None
        self.ready_monotonic=None
        self.failed=False
        self.closed=False
        self.lift_q=None
        self.lift_rpm=0.

    def call(self,method,*args):
        try:
            return getattr(self.sight,method)(self.token,*args)
        except Exception as exc:
            self.failed=True
            self.log('detach_vision_unavailable',operation=method,reason=str(exc))

    def close(self):
        if not self.closed:
            self.closed=True
            summary=self.call('end_detachment')
            if isinstance(summary,dict):
                self.log('detach_vision_summary',token=self.token,summary=summary)

    def motion_log(self,stage,**fields):
        if stage=='close_accepted':
            self.call('begin_close',time.time())
        elif stage=='position_accepted':
            self.started=time.time()
            self.call('begin_pull',self.started)
        elif stage=='moving':
            self.lift_q=fields['motor']['q']
            self.lift_rpm=fields['motor']['rpm']
        elif stage in ('approach_handoff','arrived') and self.lift_ready is None:
            self.lift_ready=time.time()
            self.ready_monotonic=time.monotonic()
        self.log(stage,**fields)

    def can_start_now(self):
        event=self.call('detach_event')
        if not self.matches(event) or getattr(self.sight,'detachment_motion_validated',False) is not True:
            return False
        return event['captured']>=self.observed

    def matches(self,event):
        if not isinstance(event,dict) or event.get('token')!=self.token or event.get('status')!='DETACHED':
            return False
        captured=event.get('captured')
        return (isinstance(captured,(int,float)) and self.started is not None and self.started<captured
                and 0<=time.time()-captured<=self.MAX_EVENT_AGE)

    def check(self,progress_deg):
        if self.failed or self.observed is not None or self.started is None or progress_deg<=2:
            return False
        event=self.call('detach_event')
        if not self.matches(event):
            return False
        captured=event['captured']
        self.observed=captured
        self.received=time.time()
        self.log('detach_observed',token=self.token,captured=captured,pull_ack=self.started,
                 received=self.received,after_pull_s=round(captured-self.started,3),progress_deg=round(progress_deg,1))
        return True


class PickCycle:
    def __init__(self,bus,cancel,log):
        self.bus,self.cancel,self.log = bus,cancel,log
        self.timeouts = {}
        self.finishing_rails = set()
        self.scale = {}
        self.grip = None
        self.last_grip_check = 0.
        self.hold_angle = None
        self.hold_pending_since = None
        self.hold_settled_sample = None

    def args(self,node,action,**fields):
        args=motor.parameters([action,'--id',str(node)])
        args.cancel=self.cancel
        args.stop_path=Path(tempfile.gettempdir())/f'mango_upper_ID{node}_stop'
        if node in (LIFT,SLIDE):
            args.rpm,args.accel,args.decel,args.current=motor.pick_rail_motion(node)
        for key,value in fields.items():
            setattr(args,key,value)
        motor.validate(args)
        return args

    def read(self,node,*,stationary=True):
        self.bus.node=node
        current=motor.ready(self.bus)
        motor.valid_drive(current)
        at_rest=abs(current.rpm)<=1 and abs(current.q-current.target)<=2
        if at_rest and current.flags & 2:
            self.finishing_rails.discard(node)
        if stationary and not at_rest:
            raise RuntimeError(f'ID{node} 未停稳或仍有旧运动目标')
        return current

    def preflight(self):
        offsets={}
        for node in (LIFT,SLIDE,JAW):
            motor.checkpoint(self.args(node,'status'))
            current=self.read(node)
            opts=motor.number(self.bus,0x1A)
            if opts & 2 or not opts & 4 or opts & 16:
                raise RuntimeError(f'ID{node} 需要 X 闭环固件且 CW 为正方向')
            self.scale[node]=100 if opts & 128 else 10
            motor.check_home_idle(self.bus)
            if node==JAW:
                settings=motor.read_home_settings(self.bus)
                if settings[:2]!=b'\x02\x00' or settings[-1]!=1 or not JAW_OPEN-5<=current.q<=100:
                    raise RuntimeError('ID5 开度基准未确认，请让夹爪完成上电回零')
                jaw=current
            else:
                offsets[node]=current.q-motor.rail_reference(self.bus,current)
        if abs(offsets[SLIDE])>2:
            stroke=offsets[SLIDE]/motor.extension_deg_per_mm(SLIDE)
            raise RuntimeError(f'ID3 伸缩距内端 {stroke:.1f} mm，请先收回内端再开始采摘')
        if not -2<=offsets[LIFT]<=20200:
            raise RuntimeError(f'ID1 升降距顶端 {offsets[LIFT]:.1f}°，超出已确认行程')
        return offsets[LIFT],jaw

    def arm(self,node):
        self.bus.node=node
        if node not in self.timeouts:
            self.timeouts[node]=motor.number(self.bus,0x16)
            motor.heartbeat(self.bus,300)

    def finish(self,node):
        self.bus.node=node
        current=motor.state(self.bus)
        if abs(current.rpm)>1:
            raise RuntimeError(f'ID{node} 未确认停稳')
        self.restore_heartbeat(node)
        return current

    def restore_heartbeat(self,node):
        self.bus.node=node
        motor.heartbeat(self.bus,self.timeouts[node])
        del self.timeouts[node]

    def watch_grip(self):
        if self.grip is None:
            return False
        if time.monotonic()-self.last_grip_check<.065:
            return self.hold_pending_since is None
        return self.verify_hold()

    def verify_hold(self):
        if self.grip is None:
            return False
        node=self.bus.node
        try:
            current=self.read(JAW,stationary=False)
            motor.check_gripper_supply(self.bus,self.log)
            now=time.monotonic()
            self.last_grip_check=now
            reference=self.grip.q if self.hold_angle is None else self.hold_angle
            self.log('grip_hold_sample',motor=asdict(current),reference_deg=reference)
            if current.mA>1750 or not JAW_OPEN-5<=current.q<=100:
                raise RuntimeError(f'ID5 夹持超限：{current.q:g}°、{current.mA} mA')
            if (self.hold_pending_since is None and abs(current.q-reference)<=120
                    and abs(current.rpm)<=35 and current.mA>=825):
                return True
            if self.hold_pending_since is None:
                self.hold_pending_since=now
            if now-self.hold_pending_since>.30:
                raise RuntimeError(f'ID5 夹持持续未稳定：{current.q:g}°、{current.rpm:g} rpm、{current.mA} mA')
            # Successful low-fruit holds in the recorded trials carried about 1500 mA.
            # A fruit settling between the fingers may change the contact angle.
            same_contact=abs(current.q-reference)<=2 and current.mA>=825
            if abs(current.rpm)<=15 and (same_contact or current.mA>1350):
                if self.hold_settled_sample is not None:
                    since,angle=self.hold_settled_sample
                    if abs(current.q-angle)<=2:
                        if now-since>=.055:
                            self.hold_angle=current.q
                            self.hold_pending_since=self.hold_settled_sample=None
                            self.log('grip_reseated',motor=asdict(current),previous_deg=reference)
                            self.log('cycle_status',message='ID5 边缘夹持已稳定，继续带果流程')
                            return True
                        return False
                self.hold_settled_sample=(now,current.q)
            else:
                self.hold_settled_sample=None
            return False
        finally:
            self.bus.node=node

    def confirm_hold_before_return(self):
        if self.grip is None:
            raise RuntimeError('ID5 尚无夹持接触反馈')
        check=self.args(JAW,'status')
        while True:
            motor.checkpoint(check)
            if self.verify_hold():
                return
            time.sleep(.012)

    def position(self,node,args,point,*,bounded_pull=False):
        return self.position_together(((node,args,point),),bounded_pull=bounded_pull)[node]

    def maybe_retract(self,observation,plan,lift_start,lift_arrived):
        if plan:
            # Keep the stationary slide's watchdog fed while the camera observes the pull.
            args,slide_start=plan
            self.bus.node=SLIDE
            parked=motor.state(self.bus)
            motor.valid_drive(parked)
            if abs(parked.q-slide_start.q)>2 or abs(parked.q-parked.target)>2 or abs(parked.rpm)>1:
                raise RuntimeError('离枝确认前 ID3 位置变动，无法同步回收')
        if observation.lift_q is None or not observation.check(observation.lift_q-lift_start):
            return None
        if not plan or lift_arrived or observation.lift_rpm<=1 or not observation.can_start_now():
            return None
        first_write=True
        def watch():
            if first_write:
                if not self.verify_hold() or not observation.can_start_now():
                    raise _DetachExpired()
            else:
                self.watch_grip()
        steps=motor.rail_steps(self.bus,args,self.log,parked,self.scale[SLIDE],point=0,
                               watch=watch,bounded_pull=False,observe_arrival=True,approach_handoff=False)
        try:
            # rail_steps invokes watch after reading the reference and immediately before CD.
            next(steps)
        except _DetachExpired:
            return None
        first_write=False
        self.log('detach_retract_started',token=observation.token,captured=observation.observed,
                 lift_deg=observation.lift_q)
        observation.close()
        return steps

    def position_together(self,moves,*,bounded_pull=False,open_at_inner=False,pull_observation=None):
        monitors={}
        jaw_steps=None
        seen_ready=set()
        both_seen_at=None
        deferred=None
        try:
            if pull_observation is not None:
                if len(moves)!=1 or moves[0][0]!=LIFT or moves[0][1].action!='pull' or not bounded_pull or self.grip is None:
                    raise ValueError('离枝监测只用于已夹持的有界下拉')
                if pull_observation.allow_motion:
                    deferred=self.args(SLIDE,'retract'),self.read(SLIDE)
                    self.arm(SLIDE)
            if open_at_inner:
                if len(moves)!=1 or moves[0][0]!=LIFT:
                    raise ValueError('内端同步张爪只允许配合升降定位')
                args=self.args(JAW,'open')
                initial=self.read(JAW)
                motor.check_gripper_supply(self.bus,self.log)
                if not JAW_OPEN-5<=initial.q<=100 or initial.mA>500:
                    raise RuntimeError('ID5 未确认处在空载作业范围，无法同步张爪')
                if initial.q>JAW_OPEN+2:
                    args.open_deg=initial.q-JAW_OPEN
                    self.arm(JAW)
                    jaw_steps=motor.open_steps(self.bus,args,self.log,initial,self.scale[JAW])
            for node,args,point in moves:
                motor.checkpoint(args)
                initial=self.read(node)
                if pull_observation is not None:
                    lift_start=initial.q
                self.watch_grip()
                self.arm(node)
                # A paired pre-extension is immediately followed by another relative slide command.
                approach=(node==LIFT or (len(moves)==1 and node==SLIDE and args.action=='extend'))
                monitors[node]=motor.rail_steps(self.bus,args,pull_observation.motion_log if pull_observation else self.log,
                    initial,self.scale[node],point=point,
                    watch=self.watch_grip,bounded_pull=bounded_pull,observe_arrival=True,approach_handoff=approach)
            while True:
                settled={}
                for node,steps in monitors.items():
                    self.bus.node=node
                    try:
                        sample=next(steps)
                    except StopIteration as done:
                        if done.value is False:
                            raise RuntimeError(f'ID{node} 下限提前触发') from None
                        raise RuntimeError(f'ID{node} 到位监测意外结束') from None
                    if sample is not None:
                        if (pull_observation and SLIDE in monitors and node==LIFT and
                                (abs(sample.q-sample.target)>2 or abs(sample.rpm)>1 or not sample.flags & 2)):
                            # rail_steps can keep reporting a near-goal handoff. Loaded overlap
                            # needs an actual settled lift before release, with a bounded wait.
                            if (pull_observation.ready_monotonic is not None and
                                    time.monotonic()-pull_observation.ready_monotonic>=1.):
                                raise RuntimeError('同步带果回收时 ID1 到达下拉位置后未停稳')
                            continue
                        settled[node]=sample
                if pull_observation and SLIDE not in monitors:
                    retract_steps=self.maybe_retract(pull_observation,deferred,lift_start,LIFT in settled)
                    if retract_steps is not None:
                        monitors[SLIDE]=retract_steps
                if jaw_steps is not None:
                    self.bus.node=JAW
                    try:
                        next(jaw_steps)
                    except StopIteration:
                        jaw_steps=None
                if open_at_inner and jaw_steps is None:
                    # The jaw can finish before the lift. Keep its watchdog and check its
                    # actual opening until both devices are ready for the outward sweep.
                    self.bus.node=JAW
                    jaw=motor.state(self.bus)
                    motor.valid_drive(jaw)
                    motor.check_gripper_supply(self.bus,self.log)
                    if (abs(jaw.q-JAW_OPEN)>3 or abs(jaw.q-jaw.target)>2 or
                            abs(jaw.rpm)>1 or jaw.mA>500):
                        raise RuntimeError('ID5 未保持张开卸载状态，无法开始外伸')
                if len(settled)==len(monitors) and jaw_steps is None:
                    break
                seen_ready.update(settled)
                if len(monitors)>1 and len(seen_ready)==len(monitors):
                    if both_seen_at is None:
                        both_seen_at=time.monotonic()
                    elif time.monotonic()-both_seen_at>=1.0:
                        raise RuntimeError('两轴未同时进入作业范围，请检查位置反馈')
                time.sleep(.008)
        finally:
            if jaw_steps is not None:
                jaw_steps.close()
            for steps in monitors.values():
                steps.close()
        if open_at_inner and JAW in self.timeouts:
            self.restore_heartbeat(JAW)
        if deferred and SLIDE not in monitors:
            self.restore_heartbeat(SLIDE)
        for node,sample in settled.items():
            if abs(sample.rpm)>1 or abs(sample.q-sample.target)>2 or not sample.flags & 2:
                self.finishing_rails.add(node)
            else:
                self.finishing_rails.discard(node)
            self.log('rail_handoff',node=node,motor=asdict(sample))
            self.restore_heartbeat(node)
        return settled

    def open_jaw(self):
        args=self.args(JAW,'open')
        motor.checkpoint(args)
        self.bus.node=JAW
        if self.grip is not None or JAW in self.timeouts:
            self.grip=None
            current=motor.stop(self.bus)
            motor.valid_drive(current)
        else:
            current=self.read(JAW)
        if current.q<JAW_OPEN-5:
            raise RuntimeError('ID5 开度超出已确认范围')
        if current.q>JAW_OPEN+2:
            args.open_deg=current.q-JAW_OPEN
            self.arm(JAW)
            motor.gripper(self.bus,args,self.log,current,self.scale[JAW])
        if JAW in self.timeouts:
            self.finish(JAW)

    def close_jaw(self,*,check_empty=False,observation=None):
        args=self.args(JAW,'close')
        motor.checkpoint(args)
        initial=self.read(JAW)
        self.arm(JAW)
        self.grip=motor.gripper(self.bus,args,observation.motion_log if observation else self.log,
                                initial,self.scale[JAW],hold=True,check_empty=check_empty)
        self.hold_angle=self.grip.q
        self.hold_pending_since=self.hold_settled_sample=None
        self.last_grip_check=0.

    def abort(self):
        errors=[]
        active=set(self.timeouts) | self.finishing_rails
        # Request both stops before waiting for either motor to settle.
        if len(active)>1:
            for node in sorted(active):
                self.bus.node=node
                try:
                    motor.command(self.bus,0xFE,b'\x98\x00')
                except Exception as exc:
                    self.log('cycle_stop_request_failed',node=node,reason=str(exc))
        for node in (LIFT,SLIDE,JAW):
            if node not in active:
                continue
            try:
                self.bus.node=node
                current=motor.stop(self.bus,fault=True)
                self.log('cycle_stopped',node=node,motor=asdict(current))
                self.finishing_rails.discard(node)
                if node in self.timeouts:
                    self.restore_heartbeat(node)
            except Exception as exc:
                errors.append(f'ID{node} 停机或心跳恢复未确认：{exc}')
        return errors


def measure_target(serial,mark,*,previous=None):
    report=pc_pick.camera_report(serial,capture_seconds=CAPTURE_SECONDS)
    return select_target(report,mark,previous=previous)


def select_target(report,mark,*,previous=None):
    options,_=pick_sight.suggestions(report,SLIDE)
    name='高芒果' if mark==1 else '低芒果'
    now=time.time()
    level=[s for s in options if s.mark==mark]
    if not level:
        if options:
            raise ValueError(f'已识别青果，未匹配到{name}高度')
        frames=report['frames']
        if any(f.get('yolo_boxes') for f in frames):
            raise ValueError(f'已识别青果，{name}的双目深度未通过多帧复核')
        raise ValueError(f'当前画面未识别到{name}')
    level=[s for s in level if 0<=now-s.captured<pc_pick.MAX_AGE]
    if not level:
        raise ValueError(f'{name}测距结果已过期，请重新识别')
    if previous is not None:
        # A lateral base correction changes camera X. Match the remaining dimensions.
        level=[s for s in level if math.dist(s.point[1:],previous.point[1:])<=20]
        if len(level)!=1:
            raise ValueError(f'底盘对位后未唯一复核到原{name}')
    available=[s for s in level if s.length is not None and 0<s.length<=motor.EXT_TRAVEL_MM]
    if len(available)==1:
        return available[0]
    if len(level)!=1:
        raise ValueError(f'检测到多个{name}，无法唯一选果')
    target=level[0]
    raise ValueError(f'{name} · 果面深度 {target.surface:g} mm · '
                     f'{target.calibration_note or "伸出量不可用"}')


def run(mark,serial,bottom,limit_file,pull_deg,cancel,report,*,parallel=False,wait_retry=None,live_sight=None,
        overlap_detached=False):
    if serial!=pick_sight.FRONT_CAMERA_SERIAL:
        raise ValueError('当前相机没有相机侧 ID1／ID3／ID5 的行程标定')
    if bottom=='unassigned' or not math.isfinite(pull_deg) or not 0<pull_deg<=5000:
        raise ValueError('请使用固定果位软件限位或已接下限，下拉角度应在 0～5000° 内')
    height=motor.LIFT_FRUIT_MARKS[mark].cw_deg_from_top
    label='高芒果' if mark==1 else '低芒果'
    path=motor.log_directory()/datetime.now().strftime('ID3_一键采摘_%Y%m%d_%H%M%S_%f.jsonl')
    started=time.monotonic()
    with path.open('x',encoding='utf8') as file, ExitStack() as tracking:
        def log(stage,**fields):
            record=dict(t=time.time(),stage=stage,**fields)
            file.write(json.dumps(record,ensure_ascii=False)+'\n')
            file.flush()
            if stage=='cycle_status':
                report(fields['message'])
        def status(message):
            log('cycle_status',message=message)
        def check_cancel():
            if cancel.is_set():
                raise InterruptedError('已停止一键采摘')
        def track(target):
            if mark!=2 or not hasattr(live_sight,'arm_detachment'):
                return None
            try:
                token=live_sight.arm_detachment(serial,target)
            except Exception as exc:
                log('detach_vision_unavailable',operation='arm_detachment',reason=str(exc))
                return None
            if token is None:
                return None
            observation=PullObservation(live_sight,token,log,overlap_detached)
            tracking.callback(observation.close)
            return observation
        def acquire(previous=None):
            if live_sight is None:
                return measure_target(serial,mark,previous=previous)
            # After the operator confirms a base correction, both exposures must be new.
            boundary=time.time() if previous is not None else None
            result=live_sight.wait(serial,lambda data:select_target(data,mark,previous=previous),
                                   after=boundary,cancel=cancel,timeout=3.)
            log('live_target',mark=mark,age_s=round(time.time()-result.captured,3),
                stroke_mm=result.length,surface_mm=result.surface)
            return result
        status(f'{label} · 正在识别果实')
        try:
            check_cancel()
            target=acquire()
            observation=track(target)
            vision_s=round(time.monotonic()-started,3)
            check_cancel()
        except Exception as exc:
            log('cycle_failed',reason=str(exc),cleanup_errors=[])
            raise
        with motor.connection(SLIDE) as bus:
            cycle=PickCycle(bus,cancel,log)
            height_args=cycle.args(LIFT,'fruit-height',fruit=mark,bottom=bottom,limit_file=limit_file)
            pull_args=cycle.args(LIFT,'pull',fruit=mark,bottom=bottom,limit_file=limit_file,degrees=pull_deg)
            try:
                lift_start,jaw_start=cycle.preflight()
                if not 0<=time.time()-target.captured<pc_pick.MAX_AGE:
                    raise ValueError(f'{label}测距结果已过期，请重试')
                scale=motor.extension_deg_per_mm(SLIDE)
                slide_args=cycle.args(SLIDE,'extend')
                preextend_mm=min(PREEXTEND_LIMIT_MM,max(0.,target.length-FINAL_APPROACH_MM)) if parallel else 0.
                lift_aligned=abs(lift_start-height)<=1
                open_travel=jaw_start.q-JAW_OPEN
                open_with_lift=(parallel and not lift_aligned and jaw_start.mA<=500 and open_travel>2
                                and (not preextend_mm or open_travel>=NEAR_FULL_OPEN_DEG))
                if lift_aligned or open_with_lift:
                    preextend_mm=0.
                if open_with_lift:
                    approach='lift_open_at_inner'
                    status(f'{label} · ID1 定位 {height}°，ID5 在内端同步张爪')
                    lift=cycle.position_together(((LIFT,height_args,height),),open_at_inner=True)[LIFT]
                elif preextend_mm:
                    approach='lift_preextend'
                    status(f'{label} · ID1 定位 {height}°，ID3 同步预伸 {preextend_mm:.1f} mm')
                    lift=cycle.position_together(((LIFT,height_args,height),
                                                  (SLIDE,slide_args,preextend_mm*scale)))[LIFT]
                else:
                    approach='direct_at_height' if lift_aligned else 'serial'
                    status(f'{label} · ID1 定位 {height}°')
                    lift=cycle.position(LIFT,height_args,height)
                if not open_with_lift:
                    status('ID5 张开到作业开度')
                    cycle.open_jaw()
                check_cancel()
                for attempt in (1,2):
                    status(f'ID3 从内端伸出 {target.length:.1f} mm'
                           + (f' · {target.calibration_note}' if target.calibration_note else ''))
                    slide=cycle.position(SLIDE,slide_args,target.length*scale)
                    aligned_s=round(time.monotonic()-started,3)
                    status('ID5 合爪并保持力矩')
                    try:
                        cycle.close_jaw(check_empty=True,observation=observation)
                        break
                    except motor.SuspectedEmptyGrip:
                        tracking.close()
                        if wait_retry is None:
                            raise
                        cycle.open_jaw()
                        current=cycle.read(SLIDE)
                        half_deg=max(0.,(current.q-motor.rail_reference(bus,current))/2)
                        cycle.position(SLIDE,cycle.args(SLIDE,'retract'),half_deg)
                        log('cycle_missed_grip',attempt=attempt,half_retract_mm=half_deg/scale)
                        if attempt==2:
                            raise RuntimeError(f'再次疑似抓空，ID3 已半收至 {half_deg/scale:.1f} mm')
                        status(f'疑似抓空 · ID3 已半收至 {half_deg/scale:.1f} mm')
                        wait_retry('half_retracted',target)
                        check_cancel()
                        cycle.position(SLIDE,cycle.args(SLIDE,'retract'),0)
                        status('ID3 已收至内端 · 请沿 X 轴对位，停稳后继续重抓')
                        wait_retry('repositioned',target)
                        check_cancel()
                        target=acquire(previous=target)
                        observation=track(target)
                        cycle.preflight()
                        lift=cycle.position(LIFT,height_args,height)
                        cycle.open_jaw()
                log('grasp_pose',fruit_mark=mark,camera_serial=serial,fruit_captured_at=target.captured,
                    fruit_surface_optical_z_mm=target.surface,fruit_center_camera_mm=target.point,
                    fruit_center_from_surface=target.surface_only,stroke_target_mm=target.length,
                    stroke_note=target.calibration_note,lift=asdict(lift),slide=asdict(slide),jaw=asdict(cycle.grip))
                status(f'ID1 下拉 {pull_deg:g}°')
                pulled=cycle.position_together(((LIFT,pull_args,height+pull_deg),),bounded_pull=True,
                                               pull_observation=observation)
                overlapped=SLIDE in pulled
                if observation is not None:
                    observation.close()
                    lead=None
                    if observation.received is not None and observation.lift_ready is not None:
                        lead=round(max(0.,observation.lift_ready-observation.received),3)
                    log('detach_pull_window',token=observation.token,pull_ack=observation.started,
                        lift_ready=observation.lift_ready,decision_lead_s=lead,overlapped=overlapped)
                if not overlapped:
                    status('ID3 带果收回内端')
                    cycle.confirm_hold_before_return()
                    cycle.position(SLIDE,cycle.args(SLIDE,'retract'),0)
                parked=cycle.read(SLIDE)
                if abs(parked.q-motor.rail_reference(bus,parked))>2:
                    raise RuntimeError('ID3 未确认回到内端，暂停放果')
                cycle.watch_grip()
                status('ID5 在内端松爪')
                cycle.open_jaw()
            except BaseException as exc:
                errors=cycle.abort()
                log('cycle_failed',reason=str(exc),cleanup_errors=errors)
                if errors:
                    raise RuntimeError(f'{exc}；'+ '；'.join(errors)) from exc
                raise
        total_s=round(time.monotonic()-started,3)
        log('cycle_timing',fruit_mark=mark,vision_s=vision_s,approach=approach,preextend_mm=preextend_mm,
            aligned_s=aligned_s,total_s=total_s,attempts=attempt,detach_overlap=overlapped,
            detach_observed=bool(observation and observation.observed is not None))
        return f'{label} · 动作完成 · 伸出 {target.length:.1f} mm · 总耗时 {total_s:.2f} s'

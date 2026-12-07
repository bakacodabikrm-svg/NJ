"""RDK X5 front camera, green mango recognition and F407 pick handoff."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

from mango_detector import MODEL, MangoDetector
from observe_pc import intrinsic, measure_registered
from pick_sight import FRONT_CAMERA_SERIAL, FRONT_LEVELS_MM, fruit_level, stroke_suggestion, surface_centre
from vision import Calibration, SharedCamera, Tuning, read_factory
from x5_pick_link import F407_IP, F407_PORT, X5_IP, X5_PORT, PickLink


# (Optical surface depth, camera-right fruit centre), both in mm. Labelled by
# visible fruit detachment / fruit remaining on tree. See Nov 27 18:22 low
# and 19:00 high trials. Untested space between good examples is not assumed good.
GOOD = {
    1: ((278,144.8),(233,156.8)),
    2: ((304,99.5),(310,102.3),(289,97.2),(284,105),(310,100),(298.5,104.9),
        (301,113.7),(300,95.6),(285,118),(298,115.1),(304,113.4),(272,148.7)),
}
MISSED = {
    1: ((334,152.9),(285,165.3),(281,121.1),(290,166.5),(281,130.6),(255,133.1)),
    2: ((285,158.4),(301,132.1),(300,139),(303,137.7),(282,168.1)),
}


@dataclass(frozen=True)
class Fruit:
    mark: int
    point: tuple
    surface: float
    stroke: float
    box: tuple

    def alignment_error(self, right=None):
        """Distance in a provisional 10 mm lateral by 15 mm depth neighborhood."""
        right = self.point[0] if right is None else right
        def nearest(samples):
            return min(math.hypot((self.surface-z)/15., (right-x)/10.) for z,x in samples)
        success = nearest(GOOD[self.mark])
        return success if success <= 1 and success+.2 < nearest(MISSED[self.mark]) else math.inf


@dataclass(frozen=True)
class Observation:
    captured_at: float
    fruits: tuple
    box_count: int
    boxes: tuple = ()
    depth_mm: object = None


def observations(entry, depth=None):
    result = []
    for b in entry['yolo_boxes']:
        x,y,r,bottom = b['xyxy']
        outlines = [t for t in entry['targets'] if x < t['uv'][0] < r and y < t['uv'][1] < bottom]
        if len(outlines) == 1:
            point = tuple(outlines[0]['estimated_center_camera_mm'])
            surface = outlines[0]['surface_optical_z_mm']
        elif not outlines:
            point = surface_centre(b)
            if point is None:
                continue
            surface = b['surface_optical_z_mm']
        else:
            continue
        mark = fruit_level(point, FRONT_LEVELS_MM)
        stroke, _, _ = stroke_suggestion(mark, surface, 3)
        if mark and stroke is not None:
            result.append(Fruit(mark, point, surface, stroke, tuple(b['xyxy'])))
    boxes = tuple(tuple(b['xyxy']) for b in entry['yolo_boxes'])
    return Observation(entry['rgb_epoch'], tuple(result), len(boxes), boxes, depth)


class RegisteredSight:
    def __init__(self, factory, shm, stream_map, detector, *, index, serial):
        data = read_factory(serial, factory)
        k = data['rgb_intrinsic']
        if ((k['width'],k['height']) != (640,480) or
                not data['color_mode'].startswith('native 640x360 padded top/bottom 60')):
            raise ValueError(f'Unexpected RGB-D mode for {serial}')
        matrix = intrinsic(k)
        matrix[1,2] -= 60
        self.cal = Calibration(matrix, np.eye(4), data['rgb_distortion'], (640,360))
        self.camera = SharedCamera(index, shm, serial=serial, size=(640,480), map_path=stream_map)
        self.focal_px = float(matrix[0,0])
        self.detector = detector
        self.tuning = Tuning(close_range=True)
        self.background = None
        self.preview = None

    def read_report(self, *, captured_after=None, preview_only=False):
        read_run_id=self.preview.run_id if self.preview is not None else None
        frame = self.camera.read()
        if frame is None or (captured_after is not None and frame.captured_s <= captured_after):
            if self.preview is not None:
                self.preview.unavailable()
            return None
        # Inference sees the same crop as training and the console. Both streams
        # already share colour pixels. Reprojecting the depth here would shift the fruit.
        bgr, depth = frame.bgr[60:420], frame.depth_mm[60:420]
        rgb_at=getattr(frame,'rgb_captured_s',None)
        if rgb_at is None:
            rgb_at=frame.captured_s
        if self.preview is not None and (not preview_only or read_run_id is None):
            self.preview.frame(bgr,depth,rgb_at,read_run_id=read_run_id)
        boxes = tuple(self.detector.detect(bgr))
        row = measure_registered({'rgb_epoch':rgb_at}, bgr, depth, boxes,
                                 self.cal, self.tuning)
        row['focal_px'] = self.focal_px
        if not boxes and not preview_only:
            # An occluded or underexposed lens must not signal an empty aisle.
            patch=bgr[::8,::8].astype(np.float32)
            luma=patch[:,:,0]*.114+patch[:,:,1]*.587+patch[:,:,2]*.299
            row['clear_view_quality']=bool(20<=luma.mean()<=235 and luma.std()>=6
                                           and np.count_nonzero(depth)>=.05*depth.size)
        if self.background is not None and not preview_only:
            row['background_pose'] = self.background.update(
                rgb_at,bgr,depth,[b.xyxy for b in boxes])
        if self.preview is not None and (not preview_only or read_run_id is None):
            self.preview.frame(bgr,depth,rgb_at,row,read_run_id=read_run_id)
        return row, depth


class FrontSight(RegisteredSight):
    def __init__(self, factory, shm, stream_map, detector):
        super().__init__(factory, shm, stream_map, detector, index=1, serial=FRONT_CAMERA_SERIAL)

    def read(self):
        result = self.read_report()
        return observations(*result) if result is not None else None


def same_fruit(last, frame, previous_time):
    gap = frame.captured_at - previous_time
    if not 0 < gap <= .55:
        return None
    candidates = []
    for other in frame.fruits:
        if other.mark != last.mark or abs(other.surface-last.surface) > 28:
            continue
        width = last.box[2]-last.box[0]
        height = last.box[3]-last.box[1]
        if not (.70 <= (other.box[2]-other.box[0])/width <= 1.43 and
                .70 <= (other.box[3]-other.box[1])/height <= 1.43):
            continue
        # No extrapolated identity across a lost target or ambiguous crossing.
        if math.dist(last.point, other.point) <= min(45., 12.+300.*gap):
            candidates.append(other)
    if len(candidates) != 1:
        return None
    match = candidates[0]
    l,t,r,b = match.box
    for box in frame.boxes:
        if box == match.box:
            continue
        x,y,right,bottom = box
        if max(l,x)<min(r,right) and max(t,y)<min(b,bottom):
            return None
    return match


def choose(previous, current, mark, now, brake_lead):
    if previous is None or not 0 <= now-current.captured_at <= .5:
        return None
    ranked = []
    for old in previous.fruits:
        if mark and old.mark != mark:
            continue
        new = same_fruit(old,current,previous.captured_at)
        if new is None:
            continue
        # Also require a single predecessor when two fruits merge into one box.
        if len([f for f in previous.fruits if same_fruit(f,current,previous.captured_at)==new]) != 1:
            continue
        vx = (new.point[0]-old.point[0])/(current.captured_at-previous.captured_at)
        predicted_x = new.point[0]+vx*(now-current.captured_at+brake_lead)
        error = new.alignment_error(predicted_x)
        if math.isfinite(error):
            ranked.append((error,new))
    return min(ranked, key=lambda pair:pair[0])[1] if ranked else None


class RecheckMiss(ValueError):
    def __init__(self, reason, last):
        super().__init__(reason)
        self.last = last


class PostStop:
    """Keep following the scout lock during braking. Authorize only fresh parked measurements."""
    def __init__(self, selected, captured_at):
        self.last, self.at = selected, captured_at
        self.post_count = 0
        self.stable = deque(maxlen=3)

    def observe(self, frame, parked_at):
        match = same_fruit(self.last,frame,self.at)
        if match is None:
            raise RecheckMiss('停车过程中目标丢失、换位或存在多个匹配，请重新对位', self.last)
        self.last, self.at = match, frame.captured_at
        if parked_at is None or frame.captured_at <= parked_at:
            return None
        # Legacy capture stamps arrival. Drain more than the four V4L2 buffers,
        # using independently increasing RGB *and* depth timestamps (SharedCamera).
        self.post_count += 1
        self.stable.append(match)
        if self.post_count < 5:
            return None
        if (max(math.dist(match.point,f.point) for f in self.stable)>8 or
                max(f.surface for f in self.stable)-min(f.surface for f in self.stable)>5 or
                any(not math.isfinite(f.alignment_error()) for f in self.stable)):
            return None
        return match


def pick(link, sight, selected, captured_at, *, bench_fixed=False):
    lock = PostStop(selected, captured_at)
    requested_at = time.monotonic()
    job = link.request_stop(bench_fixed=bench_fixed)
    submitted = False
    try:
        with ThreadPoolExecutor(max_workers=1) as pool:
            stopped = pool.submit(link.wait_stopped, job, timeout=5.)
            # The feedback reader and detector run concurrently so deceleration does
            # not leave a blind gap in target association.
            deadline = time.monotonic()+6.5
            motion = None
            while time.monotonic() < deadline:
                if motion is None and stopped.done():
                    motion = stopped.result()
                    print(json.dumps(dict(job=job, stop_confirm_ms=round((motion.received_at-requested_at)*1000),
                                          board_ms=motion.board_ms, vx_mm_s=motion.vx_mm_s,
                                          vy_mm_s=motion.vy_mm_s, yaw_deg=motion.yaw_deg,
                                          gyro_valid=motion.gyro_valid, wheels_valid=motion.wheels_valid,
                                          bench_fixed=motion.bench_fixed)), flush=True)
                frame = sight.read()
                if frame is None:
                    time.sleep(.005)
                    continue
                try:
                    final = lock.observe(frame, None if motion is None else motion.received_at)
                except RecheckMiss:
                    # A lost stop acknowledgement is a link failure, even if the
                    # detector independently lost its lock during the same stop.
                    stopped.result()
                    raise
                if final is None:
                    continue
                # After writing PICK its result can be uncertain if an ACK is lost.
                # Do not cancel that transaction or send another job in that case.
                submitted = True
                link.submit(job, 3, final.mark, final.stroke, captured_at=frame.captured_at)
                print(json.dumps(dict(job=job, mark=final.mark, stroke_mm=final.stroke,
                                      surface_mm=final.surface, camera_mm=final.point)), flush=True)
                return link.wait_result(job, timeout=60.), final
        raise RecheckMiss('停车后未取得同一果实的稳定可抓位置',lock.last)
    finally:
        if not submitted:
            link.cancel(job)


class Rearm:
    """After a pick or missed stop, require evidence that the old fruit has left."""
    def __init__(self, fruit):
        self.fruit = fruit
        self.first = self.last = None
        self.count = 0

    def cleared(self, obs):
        x,y,r,b = self.fruit.box
        pad_x,pad_y = (r-x)//4,(b-y)//4
        x,y,r,b = x+pad_x,y+pad_y,r-pad_x,b-pad_y
        blocked = any(max(x,l)<min(r,right) and max(y,top)<min(b,bottom)
                      for l,top,right,bottom in obs.boxes)
        depth = None if obs.depth_mm is None else obs.depth_mm[y:b,x:r]
        # An empty YOLO result alone may be occlusion or a missed detection.
        behind = (depth is not None and depth.size and
                  np.count_nonzero(depth > self.fruit.surface+20) >= .60*depth.size)
        if blocked or not behind:
            self.first = self.last = None
            self.count = 0
            return False
        if self.last is None or not 0 < obs.captured_at-self.last <= .55:
            self.first = obs.captured_at
            self.count = 0
        self.last = obs.captured_at
        self.count += 1
        return self.count>=5 and self.last-self.first>=.6


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--factory', type=Path, default=Path(__file__).resolve().parent/'factory')
    parser.add_argument('--stream-map', type=Path, default=Path('/home/sunrise/projects/mango_robot/dual_camera/rgbd_status.json'))
    parser.add_argument('--shm', default='/dev/shm')
    parser.add_argument('--model', type=Path, default=MODEL)
    parser.add_argument('--bind-ip', default=X5_IP, help='local Ethernet IPv4 address')
    parser.add_argument('--bind-port', type=int, default=X5_PORT)
    parser.add_argument('--peer-ip', default=F407_IP, help='F407 Ethernet IPv4 address')
    parser.add_argument('--peer-port', type=int, default=F407_PORT)
    parser.add_argument('--mark', type=int, choices=(1,2), help='1 high, 2 low, omitted for either')
    parser.add_argument('--brake-lead-ms', type=float, default=0., help='measured command-to-rest time at scouting speed')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--execute', action='store_true', help='request a chassis stop, recheck, and pick once')
    parser.add_argument('--bench-fixed', action='store_true',
                        help='single pick with chassis physically fixed and F407 bench mode armed')
    mode.add_argument('--link-status', action='store_true', help='query Ethernet telemetry once without moving or opening the camera')
    parser.add_argument('--continuous', action='store_true', help='with --execute, rearm after the previous fruit leaves')
    parser.add_argument('--timeout', type=float, default=0., help='timeout in seconds; default: scout indefinitely, link status 3s')
    args = parser.parse_args()
    if args.continuous and not args.execute:
        parser.error('--continuous requires --execute')
    if args.bench_fixed and (not args.execute or args.continuous):
        parser.error('--bench-fixed requires a single --execute')
    if not 0 <= args.brake_lead_ms <= 1500 or not (math.isfinite(args.timeout) and args.timeout>=0):
        parser.error('Invalid brake lead or scouting timeout')
    endpoints = (args.bind_ip, args.bind_port, args.peer_ip, args.peer_port)
    if args.link_status:
        try:
            with PickLink.open(*endpoints) as link:
                motion = link.status(timeout=args.timeout or 3.)
        except (OSError, ValueError) as exc:
            print(f'F407 UDP {args.peer_ip}:{args.peer_port}: {exc}', file=sys.stderr)
            return 1
        print(json.dumps(dict(peer=f'{args.peer_ip}:{args.peer_port}', **vars(motion))), flush=True)
        return 0
    sight = FrontSight(args.factory,args.shm,args.stream_map,MangoDetector(args.model))
    previous = None
    start = last_report = time.monotonic()
    last_frame = None
    rearm = None
    while not args.timeout or time.monotonic()-start < args.timeout:
        frame = sight.read()
        now = time.monotonic()
        if frame is None:
            if now-last_report >= 2 and (last_frame is None or now-last_frame > 2):
                print('等待 AY4J53100HG 的配准 RGB-D 帧，请核对采集进程及 stream-map',flush=True)
                last_report = now
            time.sleep(.005)
            continue
        last_frame = now
        if rearm is not None:
            if rearm.cleared(frame):
                rearm,previous = None,None
                print('原目标窗口已清空，继续侦测',flush=True)
            continue
        selected = choose(previous,frame,args.mark,now,args.brake_lead_ms/1000.)
        previous = frame
        if args.execute and selected is not None:
            try:
                with PickLink.open(*endpoints) as link:
                    result, last = pick(link,sight,selected,frame.captured_at,bench_fixed=args.bench_fixed)
                print(result, flush=True)
            except RecheckMiss as miss:
                if not args.continuous:
                    raise
                last = miss.last
                print(str(miss),flush=True)
            if not args.continuous:
                return 0
            rearm = Rearm(last)
            previous = None
            continue
        if now-last_report >= .5:
            print(json.dumps(dict(boxes=frame.box_count, age_ms=round((now-frame.captured_at)*1000),
                                  fruits=[dict(mark=f.mark, stroke_mm=f.stroke, camera_mm=f.point,
                                               surface_mm=f.surface, aligned=math.isfinite(f.alignment_error()))
                                          for f in frame.fruits],
                                  ready_to_stop=selected is not None)),flush=True)
            last_report = now
    return 2 if args.execute or last_frame is None else 0


if __name__ == '__main__':
    sys.exit(main())

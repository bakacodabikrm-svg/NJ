"""Record the right camera's paired RGB-D frames on the X5."""
from collections import deque
from datetime import datetime
import json
import os
from pathlib import Path
from queue import Empty, Queue
import shutil
import signal
import sys
import threading
import time
from uuid import uuid4

import cv2


SERIAL = 'AY4J53100HG'
SIZE = (640, 480)
FPS = 10
PRE_ROLL_S = 1
MAX_SECONDS = 180
ROUTE_TIMEOUT_S = 12
MIN_FREE_BYTES = 256 * 1024**2


def append_row(path, row):
    with path.open('a', encoding='utf-8') as out:
        out.write(json.dumps(row, ensure_ascii=False)+'\n')


def route_id(route):
    if route.get('kind') == 'jog':
        run = route.get('jog_run_id')
        return (run, route.get('start_board_ms')) if run else None
    return route.get('run_id') or None


class Capture:
    def __init__(self, root, factory, start, now):
        self.start = now
        self.last_route = now
        self.run = None
        self.matched = False
        self.frames = 0
        self.post_trigger_frames = 0
        self.previous_frame = None
        self.max_gap_s = 0.
        self.video = None
        self.previous_route = start['previous_route']
        command = start['command'].split()
        self.kind = 'patrol' if command[1] == 'start' or command[2] == 'pick' else 'jog'
        self.direction = self.goal = None
        if self.kind == 'jog':
            offset = 3 if command[2] == 'ridge' else 2
            self.direction, self.goal = command[offset].upper(), int(command[offset+1])
        self.folder = root/(datetime.now().strftime('%Y%m%d-%H%M%S-')+uuid4().hex[:10])
        (self.folder/'depth').mkdir(parents=True)
        self.meta = dict(state='recording', command=start['command'], serial=SERIAL,
                         width=SIZE[0], height=SIZE[1], video_fps=FPS, depth_unit='mm',
                         depth_invalid_value=0, x5_start_epoch_s=time.time(), x5_start_monotonic_s=now)
        self.summary()
        (self.folder/'calibration.json').write_text(json.dumps(factory, indent=2), encoding='utf-8')
        self.event(start, now)

    def summary(self):
        tmp = self.folder/'capture.tmp'
        tmp.write_text(json.dumps(self.meta, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        tmp.replace(self.folder/'capture.json')

    def event(self, event, now):
        append_row(self.folder/'motion.jsonl', dict(event, x5_received_monotonic_s=now))

    def route(self, event, now):
        route = event['route']
        state = route.get('state')
        if route.get('kind') != self.kind or state not in ('RUN', 'STOPPING', 'DONE', 'STOPPED'):
            return None
        if self.kind == 'jog' and (route['direction'], route['goal_mm']) != (self.direction, self.goal):
            return None
        run = route_id(route)
        if self.matched:
            if run != self.run:
                return None
        else:
            if self.kind == 'patrol' and run is None:
                return None
            if run is not None and self.previous_route.get('kind') == self.kind and run == route_id(self.previous_route):
                return None
            if run is None and state in ('DONE', 'STOPPED') and all(
                    route.get(key) == self.previous_route.get(key)
                    for key in ('kind', 'state', 'direction', 'goal_mm', 's_mm', 'reason')):
                return None
            self.run, self.matched = run, True
        self.last_route = now
        self.event(event, now)
        if state in ('DONE', 'STOPPED'):
            self.meta['final_route'] = route
            return state.lower()
        return None

    def write(self, frame, stamps):
        rgb_s, depth_s = stamps
        frame_s = min(stamps)
        if self.previous_frame is not None:
            self.max_gap_s = max(self.max_gap_s, frame_s-self.previous_frame)
        elif frame_s > self.start:
            self.max_gap_s = frame_s-self.start
        if self.video is None:
            self.video = cv2.VideoWriter(str(self.folder/'rgb.avi'), cv2.VideoWriter_fourcc(*'MJPG'), FPS, SIZE)
            if not self.video.isOpened():
                raise OSError('X5 无法创建 MJPG 录像')
        name = f'depth/{self.frames:06d}.png'
        if not cv2.imwrite(str(self.folder/name), frame.depth_mm, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
            raise OSError('X5 无法保存 16 位深度图')
        self.video.write(frame.bgr)
        append_row(self.folder/'frames.jsonl', dict(video_index=self.frames, depth_file=name,
                   rgb_monotonic_s=rgb_s, depth_monotonic_s=depth_s))
        self.previous_frame = frame_s
        self.frames += 1
        self.post_trigger_frames += frame_s >= self.start

    def close(self, reason, now):
        if self.video is not None:
            self.video.release()
        state = 'error'
        if self.frames:
            self.max_gap_s = max(self.max_gap_s, now-self.previous_frame)
            state = 'partial'
        if reason in ('done', 'stopped'):
            if not self.post_trigger_frames:
                reason = 'no_motion_frames'
            elif self.max_gap_s > 1:
                reason = 'camera_frame_gap'
            else:
                state = 'saved'
        self.meta.update(state=state, reason=reason, frames=self.frames,
                         post_trigger_frames=self.post_trigger_frames,
                         x5_end_monotonic_s=now, max_frame_gap_s=round(self.max_gap_s, 3))
        self.summary()


class Recorder:
    def __init__(self, root, camera, factory):
        self.root, self.camera, self.factory = root, camera, factory
        self.history = deque(maxlen=FPS+1)
        self.active = None
        self.status = dict(state='idle')

    def finish(self, reason, now):
        capture, self.active = self.active, None
        if capture is not None:
            try:
                capture.close(reason, now)
            except (OSError, cv2.error) as exc:
                self.status = dict(state='error', reason=str(exc), folder=str(capture.folder), frames=capture.frames)
            else:
                self.status = dict(state=capture.meta['state'], reason=capture.meta['reason'],
                                   folder=str(capture.folder), frames=capture.frames)

    def handle(self, event, now):
        kind = event['event']
        if kind == 'start':
            self.finish('superseded', now)
            self.check_space()
            self.active = Capture(self.root, self.factory, event, now)
            for frame, stamps in self.history:
                if now-min(stamps) <= PRE_ROLL_S:
                    self.active.write(frame, stamps)
        elif self.active is not None:
            if kind == 'route':
                reason = self.active.route(event, now)
                if reason:
                    self.finish(reason, now)
            elif kind in ('stop', 'end'):
                self.active.event(event, now)
                if kind == 'end':
                    self.finish(event['reason'], now)

    def sample(self):
        frame = self.camera.read()
        if frame is None:
            return False
        stamps = self.camera.last_pair
        self.history.append((frame, stamps))
        if self.active:
            self.active.write(frame, stamps)
        return True

    def check_space(self):
        volume = self.root if self.root.is_dir() else self.root.parent
        if shutil.disk_usage(volume).free < MIN_FREE_BYTES:
            raise OSError('X5 剩余空间不足 256 MiB')

    def heartbeat(self, now):
        capture = self.active
        if capture:
            if now-capture.start >= MAX_SECONDS:
                self.finish('duration_limit', now)
            elif now-capture.last_route >= ROUTE_TIMEOUT_S:
                self.finish('missing_route' if capture.matched else 'start_unconfirmed', now)
            else:
                self.check_space()
        status = (dict(state='recording', frames=self.active.frames, folder=str(self.active.folder))
                  if self.active else self.status)
        print(json.dumps(dict(status, camera=bool(self.history and now-min(self.history[-1][1]) < .75))), flush=True)

    def run(self, events, stopped):
        next_sample = next_beat = 0.
        try:
            while not stopped.is_set():
                try:
                    try:
                        received = events.get(timeout=.02)
                    except Empty:
                        pass
                    else:
                        if received is None:
                            break
                        self.handle(*received)
                    now = time.monotonic()
                    if now >= next_sample and self.sample():
                        next_sample = now+1/FPS
                    if now >= next_beat:
                        next_beat = now+.75
                        self.heartbeat(now)
                except BrokenPipeError:
                    break
                except (OSError, cv2.error) as exc:
                    if self.active:
                        self.finish(str(exc), time.monotonic())
                    else:
                        self.status = dict(state='error', reason=str(exc))
        finally:
            self.finish('link_closed', time.monotonic())


def main():
    root = Path.home()/'projects/mango_robot'
    release = root/'pick_r31'
    sys.path[:0] = [str(release/'deps'), str(release)]
    from vision import SharedCamera, read_factory

    cv2.setNumThreads(1)
    camera_dir = Path(os.environ.get('MANGO_CAPTURE_DIR', root/'dual_camera'))
    camera = SharedCamera(1, serial=SERIAL, size=SIZE, map_path=camera_dir/'rgbd_status.json')
    recorder = Recorder(root/'motion_captures', camera, read_factory(SERIAL, release/'factory'))
    events = Queue(maxsize=96)
    stopped = threading.Event()

    def receive():
        try:
            for line in sys.stdin:
                events.put((json.loads(line), time.monotonic()))
        finally:
            events.put(None)

    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: stopped.set())
    threading.Thread(target=receive, daemon=True).start()
    recorder.run(events, stopped)


if __name__ == '__main__':
    try:
        main()
    except (ImportError, OSError, ValueError, KeyError) as exc:
        print(json.dumps(dict(state='error', reason=str(exc), camera=False)), flush=True)

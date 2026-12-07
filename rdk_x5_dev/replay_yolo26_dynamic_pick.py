"""Offline replay of YOLO26n 3-class ONNX + motor(+200mm) reference + DynamicJogPicker on Dec 1 capture."""
import json
from pathlib import Path
import sys

import cv2
import numpy as np

X5_DIR = Path(r'D:\NJ\工程\F407_Mango_Logic\x5')
sys.path.insert(0, str(X5_DIR))

from dynamic_jog_pick import DynamicJogPicker
import observe_pc
from scene_yolo26_x5 import SceneDetector
import vision
from yolo26_vision import analyze_yolo26_frame

MODEL = Path(r'D:\NJ\training\20261201_yolo26_scene\scene_yolo26_20261201\yolo26n_scene_288x160.onnx')
RUN_DIR = Path(r'D:\NJ\capture_data\20261201-125027_rgbd_jog\raw\20261201-125039-575ef4134a')


def main():
    det = SceneDetector(MODEL, threads=2, confidence=0.10)
    calib_raw = json.loads((RUN_DIR / 'calibration.json').read_text(encoding='utf-8'))
    K = observe_pc.intrinsic(calib_raw['rgb_intrinsic'])
    K[1, 2] -= 60.0
    cal = vision.Calibration(K, np.eye(4), calib_raw['rgb_distortion'], (640, 360))
    frames_meta = [json.loads(l) for l in (RUN_DIR / 'frames.jsonl').read_text(encoding='utf-8').splitlines() if l.strip()]
    motion = [m for m in (json.loads(l) for l in (RUN_DIR / 'motion.jsonl').read_text(encoding='utf-8').splitlines() if l.strip()) if m.get('route')]
    ts_key = 'x5_received_monotonic_s' if 'x5_received_monotonic_s' in motion[0] else 'pc_monotonic_s'
    m_ts = np.array([m[ts_key] for m in motion])
    s_vals = np.array([float(m['route']['s_mm']) for m in motion])

    cap = cv2.VideoCapture(str(RUN_DIR / 'rgb.avi'))
    rgbs = []
    while True:
        ok, im = cap.read()
        if not ok:
            break
        rgbs.append(im[60:420] if im.shape[0] == 480 else im)
    cap.release()

    def load_depth(fi):
        d = cv2.imread(str(RUN_DIR / frames_meta[fi]['depth_file']), cv2.IMREAD_UNCHANGED)
        return d[60:420] if d.shape[0] == 480 else d

    motor_xs, jaw_xs = [], []
    per_frame = []
    print(f'=== YOLO26n 3-CLASS REPLAY ON RUN 2209253493 ({len(rgbs)} frames) ===')
    for fi, bgr in enumerate(rgbs):
        d = load_depth(fi)
        at = frames_meta[fi]['rgb_monotonic_s']
        s_mm = float(np.interp(at, m_ts, s_vals))
        dets = det.detect(bgr)
        res = analyze_yolo26_frame(bgr, d, dets, cal, captured_s=at)
        res['s_mm'] = s_mm
        mr = res['motor_ref']
        if mr['motor_measured']:
            motor_xs.append(mr['motor_x_mm'])
            jaw_xs.append(mr['jaw_x_mm'])
        per_frame.append(res)
        if res['targets'] and fi in (18, 22, 30, 42, 46, 50, 54, 92, 95, 99, 100, 104, 106, 108, 110):
            t0 = res['targets'][0]
            print(f'  f={fi:03d} s={s_mm:6.1f} motorX={mr["motor_x_mm"]:+5.1f}({int(mr["motor_measured"])}) jawX={mr["jaw_x_mm"]:+5.1f} | '
                  f'sc={t0["confidence"]:.2f} m={t0["mark"]} h={t0["height_mm"]} z={t0["depth_mm"]} '
                  f'dx={t0["dx_jaw_mm"]} st={t0["stroke_mm"]} reach={t0["reach_status"]} side={t0["fruit_side"]}')

    print(f'Motor ref summary: measured={len(motor_xs)}/{len(rgbs)}, X_motor median={np.median(motor_xs):.1f} mm, X_jaw median={np.median(jaw_xs):.1f} mm')
    false_green = [i for i, r in enumerate(per_frame) if r['targets'] and not (15 <= i <= 60 or 89 <= i <= 112)]
    print(f'Green mango detections outside Fruit A/B intervals: frames={false_green}')

    # Simulate DynamicJogPicker stepping over Fruit A (s=200..900) and Fruit B (s=1750..2200)
    idx_by_s = [r['s_mm'] for r in per_frame]
    clock = [0.0]

    class ReplayChassis:
        def __init__(self):
            self.run_id = 1
            self.state = 'READY'
            self.s_mm = 0.0
            self.total_s = 0.0
            self.goal = 0
            self.events = []

        def snapshot(self):
            return {
                'connection_epoch': 1,
                'route': {'fresh': True, 'kind': 'jog', 'state': self.state, 'direction': 'RIGHT',
                          's_mm': int(round(self.s_mm)), 'goal_mm': self.goal, 'jog_run_id': self.run_id},
                'drive': {'fresh': True, 'feedback_mm_s': [0, -180 if self.state == 'RUN' else 0]},
                'wheel_status': {'fresh': True, 'rpm': [0, 0, 0, 0] if self.state != 'RUN' else [-20, 20, 20, -20]},
            }

        def jog(self, direction, mm, guide='auto', rear_mm=None, *, speed_mm_s=None):
            self.run_id += 1
            self.state = 'RUN'
            self.s_mm = 0.0
            self.goal = mm
            self.events.append(f'JOG {direction} {mm} speed={speed_mm_s}')

        def stop(self):
            self.state = 'STOPPED'
            self.events.append(f'STOP at s={self.total_s:.0f}')

    ch = ReplayChassis()
    cur_res = [per_frame[0]]

    def get_vis():
        return cur_res[0]

    picks = []
    picker = DynamicJogPicker(ch, get_vis, lambda m, st, ts: picks.append((m, st)) or {'status': 'done', 'message': f'果{m} {st}mm done'}, clock=lambda: clock[0])
    picker.start(direction='right', total_mm=2200, guide='ridge', rear_mm=10, speed_mm_s=450, mode='pick')

    for fi, r in enumerate(per_frame):
        clock[0] += 0.11
        if ch.state == 'RUN':
            ds = max(0.0, r['s_mm'] - ch.total_s)
            ch.s_mm += ds
            ch.total_s = r['s_mm']
        # Feed frame with strictly increasing monotonic ts matching simulated clock
        cur_res[0] = dict(r, capture_monotonic_s=clock[0])
        ph = picker.step()
        if ph in ('SLOWDOWN_STOP', 'BRAKING'):
            clock[0] += 0.12
            picker.step()
        elif ph == 'SETTLING':
            # Provide 3 stationary frames (simulating updated X after any ALIGN_MICRO_JOG)
            shift_x = 0.0
            for _ in range(10):
                clock[0] += 0.12
                shifted = dict(r, capture_monotonic_s=clock[0], targets=[
                    dict(t, camera_center_mm=[t['camera_center_mm'][0] + shift_x, *t['camera_center_mm'][1:]],
                         dx_jaw_mm=round(t['dx_jaw_mm'] - shift_x, 1))
                    if t.get('camera_center_mm') else t
                    for t in r['targets']
                ])
                cur_res[0] = shifted
                ph = picker.step()
                if ph == 'ALIGN_MICRO_JOG':
                    shift_x += (1.0 if ch.events[-1].startswith('JOG right') else -1.0) * ch.goal * 0.68
                    ch.s_mm = ch.goal
                    ch.state = 'DONE'
                    clock[0] += 0.15
                    picker.step()
                elif ph == 'RESUMING':
                    break
            clock[0] += 0.1
            picker.step()

    snap = picker.snapshot()
    print('\n=== DYNAMIC JOG PICK REPLAY TRACE ===')
    for ev in reversed(snap['events']):
        print(' ', ev['msg'])
    print('Summary:', {k: snap[k] for k in ('phase', 'picked_count', 'aligned_count', 'skipped_count', 'last_message')})


if __name__ == '__main__':
    main()

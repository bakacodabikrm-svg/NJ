"""Standalone X5 -> PC SSH telemetry & vision streamer (YOLO26n 30Hz + legacy preview fallback)."""
import base64
import collections
import hashlib
import json
import math
from pathlib import Path
import struct
import time

import cv2
import numpy as np


RGB_HEADER = struct.Struct('<QdII')
DEPTH_HEADER = struct.Struct('<QdIIf')
CAMERA_SERIAL = 'AY4J53100HG'
DEFAULT_FX = 359.6047058
DEFAULT_FY = 359.6047058
DEFAULT_CX = 321.13
DEFAULT_CY = 181.60  # native 241.60 - 60 top crop
MOUNT_PITCH_DEG = 40.2
MOUNT_HEIGHT_MM = 586.1
LEVELS_MM = (462.0, 369.0)
FRONT_DEPTH_STROKES = {1: ((189, 105.), (256, 180.), (276, 200.)), 2: ((273, 160.),)}
LIMIT_MM = 200.0
MOTOR_DEFAULT_X_MM = -79.4
JAW_OFFSET_MM = 184.4
DEFAULT_OUTWARD_OFFSETS = {1: 42.0, 2: 42.0}


def load_camera_intrinsics(root):
    for p in (
        root / 'pick_r31' / 'factory' / f'calibration_{CAMERA_SERIAL}.json',
        Path.home() / 'projects' / 'mango_robot' / 'dual_camera' / f'calibration_{CAMERA_SERIAL}.json',
    ):
        try:
            data = json.loads(p.read_text(encoding='utf8'))
            k = data['rgb_intrinsic']
            return float(k['fx']), float(k['fy']), float(k['cx']), float(k['cy']) - 60.0
        except (OSError, ValueError, KeyError, TypeError):
            pass
    return DEFAULT_FX, DEFAULT_FY, DEFAULT_CX, DEFAULT_CY


def load_mount_params(root):
    p = root / 'pick_r31' / 'front_camera_mount.json'
    try:
        data = json.loads(p.read_text(encoding='utf8'))
        raw_offsets = data.get('outward_offsets_mm')
        if isinstance(raw_offsets, dict) and raw_offsets:
            offsets = {int(k): float(v) for k, v in raw_offsets.items()}
        else:
            offsets = dict(DEFAULT_OUTWARD_OFFSETS)
        return (
            float(data.get('pitch_deg', MOUNT_PITCH_DEG)),
            float(data.get('camera_height_mm', MOUNT_HEIGHT_MM)),
            tuple(map(float, data.get('levels_mm', LEVELS_MM))),
            float(data.get('motor_default_x_mm', MOTOR_DEFAULT_X_MM)),
            float(data.get('motor_to_jaw_offset_mm', JAW_OFFSET_MM)),
            offsets,
        )
    except (OSError, ValueError, KeyError, TypeError):
        return MOUNT_PITCH_DEG, MOUNT_HEIGHT_MM, LEVELS_MM, MOTOR_DEFAULT_X_MM, JAW_OFFSET_MM, dict(DEFAULT_OUTWARD_OFFSETS)


def read_shm_rgb(path):
    try:
        with path.open('rb') as f:
            seq, ts, w, h = RGB_HEADER.unpack(f.read(RGB_HEADER.size))
            if (w, h) != (640, 480) or not 0 <= time.monotonic() - ts <= 0.45:
                return None
            raw = f.read(w * h * 3 + 1)
        if len(raw) != w * h * 3:
            return None
        return seq, ts, np.frombuffer(raw, dtype=np.uint8).reshape(h, w, 3)[60:420].copy()
    except (OSError, struct.error):
        return None


def read_shm_depth(path):
    try:
        with path.open('rb') as f:
            seq, ts, w, h, scale = DEPTH_HEADER.unpack(f.read(DEPTH_HEADER.size))
            if (w, h) != (640, 480) or scale != 1.0 or not 0 <= time.monotonic() - ts <= 0.45:
                return None
            raw = f.read(w * h * 2 + 1)
        if len(raw) != w * h * 2:
            return None
        return seq, ts, np.frombuffer(raw, dtype=np.uint16).reshape(h, w)[60:420].copy()
    except (OSError, struct.error):
        return None


def measure_motor_ref(depth_360, fx, cx, *, default_motor_x, offset_mm):
    measured = False
    motor_x = float(default_motor_x)
    motor_z = 128.0
    motor_u = float(cx + motor_x * fx / motor_z)
    if depth_360 is not None and depth_360.shape == (360, 640):
        u0, u1, v0, v1 = 30, 115, 50, 235
        roi = depth_360[v0:v1, u0:u1]
        ys, xs = np.where((roi >= 95) & (roi <= 165))
        if len(xs) >= 80:
            u_pts = xs.astype(float) + float(u0)
            z_pts = roi[ys, xs].astype(float)
            cand_x = float(np.median((u_pts - cx) * z_pts / fx))
            if -110.0 <= cand_x <= -55.0:
                measured = True
                motor_x = cand_x
                motor_z = float(np.median(z_pts))
                motor_u = float(np.median(u_pts))
    return {
        'motor_measured': measured,
        'motor_x_mm': round(motor_x, 1),
        'motor_z_mm': round(motor_z, 1),
        'motor_u_px': round(motor_u, 1),
        'jaw_offset_mm': round(float(offset_mm), 1),
        'jaw_x_mm': round(motor_x + float(offset_mm), 1),
    }


def surface_range_green(box, score, bgr, depth, fx, fy, cx, cy):
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    if not (0 < x1 < x2 < bgr.shape[1] and 0 < y1 < y2 < bgr.shape[0]) or min(w, h) < 8:
        return {'range_status': 'partial_box'}
    vv, uu = np.ogrid[:h, :w]
    core = ((uu - (w - 1) / 2) / (.28 * w)) ** 2 + ((vv - (h - 1) / 2) / (.28 * h)) ** 2 <= 1
    hsv = cv2.cvtColor(bgr[y1:y2, x1:x2], cv2.COLOR_BGR2HSV)
    # Lowered green threshold to keep shadowed or immature green mangoes measurable.
    green = cv2.inRange(hsv, (30, 35, 22), (96, 255, 255)) != 0
    z = depth[y1:y2, x1:x2]
    finite_pos = core & np.isfinite(z) & (z > 0)
    valid = finite_pos & green
    min_support = max(12, .45 * core.sum())
    if valid.sum() < min_support:
        core_green = int((core & green).sum())
        if score >= 0.06 and finite_pos.sum() >= min_support and core_green >= max(6, .20 * core.sum()):
            relaxed = cv2.inRange(hsv, (25, 15, 20), (102, 255, 255)) != 0
            specular = cv2.inRange(hsv, (0, 0, 140), (179, 65, 255)) != 0
            valid = finite_pos & (green | relaxed | specular)
        if valid.sum() < min_support:
            return {'range_status': 'insufficient_support'}
    surface = float(np.median(z[valid]))
    consistent = valid & (np.abs(z.astype(float) - surface) <= max(9., .035 * surface))
    if consistent.sum() < .72 * valid.sum():
        return {'range_status': 'mixed_depth'}
    iy, ix = np.nonzero(consistent)
    uv = (x1 + float(np.median(ix)), y1 + float(np.median(iy)))
    x_cam = (uv[0] - cx) * surface / fx
    y_cam = (uv[1] - cy) * surface / fy
    diam = min(w, h) * surface / fx
    if not 10.0 <= diam <= 110.0:
        return {'range_status': 'size_out_of_range'}
    scale = 1.0 + 0.42 * diam / surface
    return {
        'range_status': 'measured',
        'surface_optical_z_mm': surface,
        'surface_camera_mm': [x_cam, y_cam, surface],
        'center_camera_mm': [x_cam * scale, y_cam * scale, surface * scale],
        'support_pixels': int(consistent.sum()),
    }


def _box_iou(a, b):
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    if ix2 <= ix1 or iy2 <= iy1:
        return 0.0
    inter = (ix2 - ix1) * (iy2 - iy1)
    area_a = max(1, (a[2] - a[0]) * (a[3] - a[1]))
    area_b = max(1, (b[2] - b[0]) * (b[3] - b[1]))
    return inter / float(area_a + area_b - inter)


def load_scout_green_fallback(preview_dir, *, max_age_s=0.95, min_score=0.20, now_epoch=None):
    """Read fresh ONNX green_mango boxes from right_arm_scout preview JSON as YOLO26n fallback."""
    latest = Path(preview_dir) / 'latest.json'
    try:
        now = time.time() if now_epoch is None else float(now_epoch)
        if not latest.is_file() or now - latest.stat().st_mtime > max_age_s:
            return []
        snap = json.loads(latest.read_text(encoding='utf8'))
        captured = snap.get('captured_at') or snap.get('timestamp')
        if captured is not None and abs(now - float(captured)) > max_age_s:
            return []
        out = []
        for t in snap.get('targets') or []:
            if t.get('class_name') != 'green_mango':
                continue
            bx = t.get('bbox')
            sc = float(t.get('confidence', 0.0))
            if not bx or len(bx) != 4 or sc < min_score:
                continue
            out.append({
                'name': 'green_mango',
                'score': sc,
                'box': [int(round(v)) for v in bx],
                'source': 'scout_onnx',
            })
        return out
    except (OSError, ValueError, TypeError):
        return []


def stroke_from_mark(mark, surface_mm, pitch_rad, *, outward=None, outward_offsets=None):
    if outward is not None and outward_offsets and mark in outward_offsets:
        return round(float(outward) - float(outward_offsets[mark]), 1)
    if mark == 1:
        samples = FRONT_DEPTH_STROKES[1]
        depth = round(surface_mm)
        for obs, st in samples:
            if depth == obs:
                return st
        for (a, sx), (b, sy) in zip(samples, samples[1:]):
            if a < depth < b:
                return round(sx + (depth - a) * (sy - sx) / (b - a), 1)
        if surface_mm > samples[-1][0]:
            (z0, q0), (z1, q1) = samples[-2:]
            return round(q1 + (surface_mm - z1) * (q1 - q0) / (z1 - z0), 1)
        return None
    if mark == 2:
        z_ref, st_ref = FRONT_DEPTH_STROKES[2][0]
        return round(st_ref + (surface_mm - z_ref) / math.cos(pitch_rad), 1)
    return None


def analyze_yolo26_live(root, intrinsics, mount_params):
    y_json = Path('/dev/shm/mango_scene_yolo26/latest.json')
    if not y_json.is_file():
        return None
    try:
        age = max(0.0, time.time() - y_json.stat().st_mtime)
        if age > 1.5:
            return None
        y_data = json.loads(y_json.read_text(encoding='utf8'))
    except (OSError, ValueError):
        return None
    rgb_sample = read_shm_rgb(Path('/dev/shm/mango_yolo26_rgb1.bin'))
    depth_sample = read_shm_depth(Path('/dev/shm/mango_yolo26_depth1.bin'))
    if rgb_sample is None:
        return None
    r_seq, r_ts, bgr = rgb_sample
    d_seq, d_ts, depth = depth_sample if depth_sample is not None else (None, None, None)
    depth_valid = depth is not None and abs(r_ts - d_ts) <= 0.05

    fx, fy, cx, cy = intrinsics
    if len(mount_params) >= 6:
        pitch_deg, cam_h, levels, def_motor_x, jaw_off, outward_offsets = mount_params[:6]
    else:
        pitch_deg, cam_h, levels, def_motor_x, jaw_off = mount_params[:5]
        outward_offsets = dict(DEFAULT_OUTWARD_OFFSETS)
    pitch_rad = math.radians(pitch_deg)
    motor_ref = measure_motor_ref(depth if depth_valid else None, fx, cx,
                                  default_motor_x=def_motor_x, offset_mm=jaw_off)
    jaw_x = motor_ref['jaw_x_mm']
    dets = y_data.get('detections') or []
    trees = [d for d in dets if d.get('name') == 'green_tree']
    yolo_greens = [
        {**d, 'source': 'yolo26_bpu'}
        for d in dets
        if d.get('name') == 'green_mango' and float(d.get('score', 0.0)) >= 0.06
    ]
    scout_greens = [
        sg for sg in load_scout_green_fallback(root / 'field_preview')
        if not any(_box_iou(sg['box'], list(map(int, yg['box']))) >= 0.30 for yg in yolo_greens)
    ]
    candidates = yolo_greens + scout_greens
    used_scout_fallback = False

    targets = []
    accepted_scout_boxes = []
    for d in candidates:
        bx = list(map(int, d['box']))
        sc = float(d.get('score', 0.0))
        det_src = d.get('source', 'yolo26_bpu')
        u_mid = 0.5 * (bx[0] + bx[2])
        v_mid = 0.5 * (bx[1] + bx[3])
        sr = surface_range_green(bx, sc, bgr, depth, fx, fy, cx, cy) if depth_valid else {'range_status': 'depth_pending'}
        # Stale-box motion safety guard: scout_onnx boxes come from an async stream (~0.03-0.9s old),
        # so accept them only when CURRENT live RGB-D inside the box confirms a real measured green fruit.
        if det_src == 'scout_onnx' and sr.get('range_status') != 'measured':
            continue
        if det_src == 'scout_onnx':
            used_scout_fallback = True
            accepted_scout_boxes.append(
                {'class_name': 'green_mango', 'confidence': round(sc, 4), 'bbox': bx, 'source': 'scout_onnx'}
            )
        pt = sr.get('center_camera_mm')
        surf = sr.get('surface_optical_z_mm')
        mark = height = lift_deg = stroke = excess = ow = dx_jaw = reason = None
        if pt is not None and surf is not None:
            height = round(cam_h - pt[1] * math.cos(pitch_rad) - pt[2] * math.sin(pitch_rad), 1)
            ow = round(pt[2] * math.cos(pitch_rad) - pt[1] * math.sin(pitch_rad), 1)
            matches = [i for i, h_band in enumerate(levels, 1) if abs(h_band - height) <= 25.0]
            mark = matches[0] if len(matches) == 1 else (1 if height >= 0.5 * (levels[0] + levels[1]) else 2)
            span = max(1.0, float(levels[0] - levels[1]))
            lift_deg = int(max(1000, min(11000, round(1000.0 + (levels[0] - height) / span * 10000.0))))
            stroke = stroke_from_mark(mark, surf, pitch_rad, outward=ow, outward_offsets=outward_offsets)
            if stroke is not None:
                excess = round(max(0.0, stroke - LIMIT_MM), 1)
                if stroke < 0 or stroke > LIMIT_MM + 400.0:
                    reason = 'out_of_reach'
                elif stroke > LIMIT_MM:
                    reason = 'lean_trial_pick'
                elif abs(jaw_x - pt[0]) <= 15.0:
                    reason = 'reachable'
                else:
                    reason = 'unverified_grasp_window'
            else:
                reason = 'outside_depth_calibration'
            dx_jaw = round(jaw_x - pt[0], 1)
        else:
            reason = sr.get('range_status', 'depth_pending')
        z_ref = pt[2] if pt is not None else 255.0
        jaw_u = round(cx + jaw_x * fx / max(150.0, z_ref), 1)
        fruit_side = None
        if trees:
            parent = min(trees, key=lambda t: abs(0.5 * (t['box'][0] + t['box'][2]) - u_mid))
            fruit_side = 'right' if u_mid >= 0.5 * (parent['box'][0] + parent['box'][2]) else 'left'
        targets.append({
            'bbox': bx, 'u_center_px': round(u_mid, 1), 'v_center_px': round(v_mid, 1),
            'jaw_u_px': jaw_u, 'du_jaw_px': round(jaw_u - u_mid, 1), 'dx_jaw_mm': dx_jaw,
            'confidence': round(sc, 4), 'class_name': 'green_mango',
            'detector_source': det_src,
            'depth_mm': round(surf, 1) if surf is not None else None,
            'height_mm': height, 'lift_deg': lift_deg, 'outward_mm': ow, 'mark': mark,
            'stroke_mm': stroke, 'required_stroke_mm': stroke, 'excess_mm': excess,
            'stroke_limit_mm': LIMIT_MM, 'range_status': sr.get('range_status'),
            'reason': reason, 'fruit_side': fruit_side,
            'camera_center_mm': [round(v, 1) for v in pt] if pt is not None else None,
            'surface_camera_mm': sr.get('surface_camera_mm'),
        })

    targets.sort(key=lambda t: (t['dx_jaw_mm'] is None, abs(t['dx_jaw_mm']) if t['dx_jaw_mm'] is not None else 9999.0))
    snap = {
        'mode': 'yolo26_live',
        'vision_source': 'yolo26_bpu+scout_onnx' if used_scout_fallback else 'yolo26_bpu',
        'frame_id': f'yolo26-{r_seq}',
        'camera_serial': CAMERA_SERIAL,
        'state': 'detected' if targets else 'no_target',
        'width': 640, 'height': 360,
        'timestamp': time.time(),
        'capture_monotonic_s': r_ts,
        'depth_frame': d_seq if depth_valid else None,
        'pair_delta_ms': (d_ts - r_ts) * 1000 if depth_valid else None,
        'depth_file': 'depth.png' if depth_valid else None,
        'detection_fps': y_data.get('detection_fps'),
        'latency_ms': y_data.get('latency_ms'),
        'motor_ref': motor_ref,
        'jaw_x_mm': jaw_x,
        'jaw_u_px': round(cx + jaw_x * fx / 255.0, 1),
        'targets': targets,
        'scene_boxes': [
            {'class_name': d.get('name'), 'confidence': round(float(d.get('score', 0.0)), 4),
             'bbox': list(map(int, d['box']))}
            for d in dets
        ] + accepted_scout_boxes,
        'devices': {'camera': True, 'depth': bool(depth_valid), 'yolo26': True},
    }
    return r_seq, age, snap, bgr, (depth if depth_valid else None)


def run_record(path):
    meta = json.loads(path.read_text())
    track = path.with_name('right-%s.jsonl' % meta['run_id'])
    first = last = None
    frames = detections = 0
    speeds, intervals = [], []
    causes = collections.Counter()
    if track.is_file():
        with track.open() as f:
            for line in f:
                try:
                    frame = json.loads(line)
                except ValueError:
                    continue
                t = frame.get('capture_monotonic_s')
                if t is not None:
                    if first is None:
                        first = t
                    if last is not None and t > last:
                        intervals.append(t - last)
                    last = t
                frames += 1
                targets = frame.get('targets') or []
                detections += bool(targets)
                for obj in targets:
                    reason = obj.get('reason') or obj.get('range_status')
                    if reason:
                        causes[reason] += 1
                motion = frame.get('latest_motion') or {}
                if motion.get('phase') == 'scout' and motion.get('v_mm_s') is not None:
                    speeds.append(motion['v_mm_s'])
    targets = [{k: t.get(k) for k in ('id', 'status', 'reason', 'mark', 'camera_x', 'surface', 'stroke', 'stop', 'score',
                                      'serial', 'depth_source', 'camera_point_mm', 'view_rate', 'view_fit_span_mm', 'last_s', 'last_at', 'lift_deg',
                                      'required_stroke_mm', 'excess_mm', 'largest_overtravel_mm')}
               for t in meta.get('targets', [])]
    return dict(run_id=meta['run_id'], phase=meta['phase'], s=meta.get('last_route_mm'),
                at=path.stat().st_mtime, frames=frames, detections=detections, targets=targets,
                attempts=meta.get('attempts', []), pending=meta.get('pending_command'),
                counts=meta.get('counts', {}), reasons=causes, duration=(last - first if last and first else None),
                frame_gap=round(max(intervals), 3) if intervals else None,
                mean_speed=round(sum(speeds) / len(speeds), 1) if speeds else None)


def stream(root):
    preview = root / 'field_preview'
    intrinsics = load_camera_intrinsics(root)
    mount_params = load_mount_params(root)
    last_id = None
    last_seq = None
    last_image_at = 0.0
    next_runs = next_beat = 0.0
    history = {}
    while True:
        now = time.monotonic()
        if now >= next_runs:
            next_runs = now + 3
            for path in sorted((root / 'right_k1_runs').glob('run-*.json'),
                               key=lambda p: p.stat().st_mtime, reverse=True)[:100]:
                try:
                    stamp = (path.stat().st_mtime_ns, path.with_name('right-' + path.stem[4:] + '.jsonl').stat().st_size)
                except OSError:
                    stamp = (path.stat().st_mtime_ns, 0)
                if history.get(path) == stamp:
                    continue
                try:
                    record = run_record(path)
                    print(json.dumps({'run': record}), flush=True)
                    history[path] = stamp
                except (OSError, ValueError, KeyError):
                    pass
        if now >= next_beat:
            next_beat = now + 1
            print(json.dumps({'heartbeat': time.time()}), flush=True)

        live = analyze_yolo26_live(root, intrinsics, mount_params)
        if live is not None:
            r_seq, age, snap, bgr, depth = live
            if r_seq != last_seq:
                body = {'vision': snap, 'source_age': round(age, 3)}
                if now - last_image_at >= 0.22:
                    ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, 82])
                    if ok:
                        body['jpeg'] = base64.b64encode(jpg.tobytes()).decode('ascii')
                        if depth is not None:
                            ok_d, png = cv2.imencode('.png', depth, [cv2.IMWRITE_PNG_COMPRESSION, 1])
                            if ok_d:
                                body['depth'] = base64.b64encode(png.tobytes()).decode('ascii')
                        last_image_at = now
                print(json.dumps(body), flush=True)
                last_seq = r_seq
            time.sleep(0.05)
            continue

        try:
            snap = json.loads((preview / 'latest.json').read_text())
            key = (snap.get('frame_id'), snap.get('timestamp'), snap.get('state'))
            if key != last_id:
                age = max(0, time.time() - (preview / 'latest.json').stat().st_mtime)
                body = {'vision': snap, 'source_age': age}
                name = snap.get('image_file')
                if name and Path(name).name == name:
                    jpg = (preview / name).read_bytes()
                    if hashlib.sha256(jpg).hexdigest() != snap.get('image_sha256'):
                        time.sleep(.03)
                        continue
                    body['jpeg'] = base64.b64encode(jpg).decode('ascii')
                    depth_name = snap.get('depth_file')
                    if depth_name and Path(depth_name).name == depth_name:
                        dep = (preview / depth_name).read_bytes()
                        if hashlib.sha256(dep).hexdigest() == snap.get('depth_sha256'):
                            body['depth'] = base64.b64encode(dep).decode('ascii')
                print(json.dumps(body), flush=True)
                last_id = key
        except (OSError, ValueError):
            pass
        time.sleep(.13)


if __name__ == '__main__':
    stream(Path.home() / 'projects/mango_robot')

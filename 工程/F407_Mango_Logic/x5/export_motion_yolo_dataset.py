"""Sync X5 motion_captures and export sharp RGB-D keyframes into a YOLO dataset.

Generates Ultralytics-ready images, depth maps, pseudo-labels (from the existing
ONNX green-mango detector when available), classes.txt, dataset.yaml, and manifest.jsonl.
"""
import argparse
import bisect
import json
from pathlib import Path
import shutil
import subprocess

import cv2


DEFAULT_SCAN_ROOT = Path(r'D:\NJ\capture_data\motion_scans')
DEFAULT_OUT_ROOT = Path(r'D:\NJ\capture_data\motion_yolo_dataset')
DEFAULT_ONNX = Path(__file__).resolve().parent / 'mango_yolo' / 'green_mango_low_edge_20261127.onnx'
CLASSES = ('mango', 'tree_trunk_branch', 'canopy_foliage')


def _laplacian_sharpness(bgr):
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


def _load_motion_timeline(motion_path):
    epochs = []
    rows = []
    if not motion_path.is_file():
        return epochs, rows
    for line in motion_path.read_text(encoding='utf-8').splitlines():
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except ValueError:
            continue
        ts = row.get('x5_received_monotonic_s')
        if ts is None:
            continue
        route = row.get('route') or {}
        drive = row.get('drive') or {}
        s_mm = route.get('s_mm', drive.get('s_mm'))
        if s_mm is None:
            continue
        epochs.append(float(ts))
        rows.append({
            's_mm': float(s_mm),
            'direction': route.get('direction'),
            'yaw_deg': drive.get('yaw_deg'),
            'v_mm_s': (drive.get('feedback_mm_s') or [None])[0],
            'phase': route.get('state'),
        })
    return epochs, rows


def _nearest_motion(epochs, rows, ts):
    if not epochs:
        return {}
    idx = bisect.bisect_left(epochs, ts)
    if idx == 0:
        return rows[0]
    if idx >= len(rows):
        return rows[-1]
    if abs(epochs[idx] - ts) < abs(ts - epochs[idx - 1]):
        return rows[idx]
    return rows[idx - 1]


def _load_pseudo_detector(model_path):
    if not model_path or not Path(model_path).is_file():
        return None
    try:
        from mango_detector import MangoDetector
        return MangoDetector(Path(model_path))
    except Exception:
        return None


def _pseudo_yolo_lines(detector, bgr):
    if detector is None:
        return [], []
    h, w = bgr.shape[:2]
    if h <= 0 or w <= 0:
        return [], []
    try:
        dets = detector.detect(bgr)
    except Exception:
        return [], []
    lines = []
    boxes = []
    for d in dets:
        x1, y1, x2, y2 = [float(v) for v in d.xyxy]
        xc = max(0.0, min(1.0, 0.5 * (x1 + x2) / w))
        yc = max(0.0, min(1.0, 0.5 * (y1 + y2) / h))
        bw = max(0.0, min(1.0, (x2 - x1) / w))
        bh = max(0.0, min(1.0, (y2 - y1) / h))
        lines.append(f'0 {xc:.6f} {yc:.6f} {bw:.6f} {bh:.6f}')
        boxes.append({
            'class_id': 0,
            'label': 'mango',
            'score': round(float(d.score), 4),
            'xyxy': [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
        })
    return lines, boxes


def sync_recent_captures(host='rdk-x5', remote_root='/home/sunrise/projects/mango_robot/motion_captures',
                         local_root=DEFAULT_SCAN_ROOT, limit=2):
    """Fetch the latest N motion_captures folders from X5 when not yet downloaded."""
    local_root = Path(local_root)
    local_root.mkdir(parents=True, exist_ok=True)
    proc = subprocess.run(
        ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=4', host,
         f'ls -1t {remote_root} 2>/dev/null | head -n {int(limit)}'],
        capture_output=True, text=True, timeout=15, check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(f'SSH list failed ({proc.returncode}): {proc.stderr.strip()}')
    synced = []
    for name in [line.strip() for line in proc.stdout.splitlines() if line.strip()]:
        dest = local_root / name
        if not (dest / 'rgb.avi').is_file():
            if dest.exists():
                shutil.rmtree(dest, ignore_errors=True)
            scp_proc = subprocess.run(
                ['scp', '-r', '-o', 'BatchMode=yes', f'{host}:{remote_root}/{name}', str(local_root)],
                capture_output=True, text=True, timeout=60, check=False,
            )
            if scp_proc.returncode != 0:
                raise RuntimeError(f'SCP failed for {name}: {scp_proc.stderr.strip()}')
        if dest.is_dir():
            synced.append(dest)
    return synced


def export_captures(capture_dirs, output_dir=DEFAULT_OUT_ROOT, *, min_sharpness=35.0,
                    stride_mm=35.0, frame_step=3, pseudo_model=DEFAULT_ONNX):
    """Extract sharp RGB-D keyframes from motion_captures folders into a YOLO dataset."""
    out = Path(output_dir)
    img_dir = out / 'images' / 'train'
    lbl_dir = out / 'labels' / 'train'
    dep_dir = out / 'depth' / 'train'
    img_dir.mkdir(parents=True, exist_ok=True)
    lbl_dir.mkdir(parents=True, exist_ok=True)
    dep_dir.mkdir(parents=True, exist_ok=True)

    (out / 'classes.txt').write_text('\n'.join(CLASSES) + '\n', encoding='utf-8')
    yaml_text = (
        f'path: {out.as_posix()}\n'
        'train: images/train\n'
        'val: images/train\n'
        'names:\n'
        + ''.join(f'  {idx}: {name}\n' for idx, name in enumerate(CLASSES))
    )
    (out / 'dataset.yaml').write_text(yaml_text, encoding='utf-8')

    detector = _load_pseudo_detector(pseudo_model)
    manifest_rows = []
    total_frames = 0
    kept_frames = 0
    total_pseudo_boxes = 0

    for cap_dir in sorted(Path(p) for p in capture_dirs):
        avi_path = cap_dir / 'rgb.avi'
        frames_path = cap_dir / 'frames.jsonl'
        if not avi_path.is_file() or not frames_path.is_file():
            continue
        frame_rows = [json.loads(line) for line in frames_path.read_text(encoding='utf-8').splitlines() if line.strip()]
        epochs, motion_rows = _load_motion_timeline(cap_dir / 'motion.jsonl')

        cap = cv2.VideoCapture(str(avi_path))
        if not cap.isOpened():
            continue
        last_kept_s = None
        last_kept_idx = None
        try:
            for meta in frame_rows:
                idx = int(meta['video_index'])
                cap.set(cv2.CAP_PROP_POS_FRAMES, idx)
                ok, bgr = cap.read()
                if not ok or bgr is None:
                    continue
                total_frames += 1
                sharpness = _laplacian_sharpness(bgr)
                if sharpness < min_sharpness:
                    continue
                ts = float(meta.get('rgb_monotonic_s', 0.0))
                pose = _nearest_motion(epochs, motion_rows, ts)
                s_mm = pose.get('s_mm')
                if last_kept_idx is not None:
                    if s_mm is not None and last_kept_s is not None:
                        if abs(s_mm - last_kept_s) < stride_mm and (idx - last_kept_idx) < frame_step:
                            continue
                    elif (idx - last_kept_idx) < frame_step:
                        continue

                stem = f'{cap_dir.name}_f{idx:06d}'
                jpg_path = img_dir / f'{stem}.jpg'
                txt_path = lbl_dir / f'{stem}.txt'
                cv2.imwrite(str(jpg_path), bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])

                depth_rel = meta.get('depth_file')
                depth_copied = None
                if depth_rel and (cap_dir / depth_rel).is_file():
                    dst_depth = dep_dir / f'{stem}.png'
                    shutil.copy2(cap_dir / depth_rel, dst_depth)
                    depth_copied = dst_depth.relative_to(out).as_posix()

                lines, boxes = _pseudo_yolo_lines(detector, bgr)
                txt_path.write_text('\n'.join(lines) + ('\n' if lines else ''), encoding='utf-8')
                total_pseudo_boxes += len(boxes)

                manifest_rows.append({
                    'stem': stem,
                    'image': jpg_path.relative_to(out).as_posix(),
                    'label': txt_path.relative_to(out).as_posix(),
                    'depth': depth_copied,
                    'source_capture': cap_dir.name,
                    'video_index': idx,
                    'sharpness': round(sharpness, 2),
                    's_mm': s_mm,
                    'v_mm_s': pose.get('v_mm_s'),
                    'yaw_deg': pose.get('yaw_deg'),
                    'direction': pose.get('direction'),
                    'phase': pose.get('phase'),
                    'pseudo_boxes': boxes,
                })
                last_kept_s = s_mm
                last_kept_idx = idx
                kept_frames += 1
        finally:
            cap.release()

    with (out / 'manifest.jsonl').open('w', encoding='utf-8') as f:
        for row in manifest_rows:
            f.write(json.dumps(row, ensure_ascii=False) + '\n')

    return {
        'output_dir': str(out),
        'captures': [Path(p).name for p in capture_dirs],
        'total_frames': total_frames,
        'kept_frames': kept_frames,
        'pseudo_detector_active': detector is not None,
        'total_pseudo_boxes': total_pseudo_boxes,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description='Export sharp RGB-D motion keyframes for YOLO training.')
    parser.add_argument('--input', type=Path, nargs='*', default=None, help='Local capture folders to export')
    parser.add_argument('--sync-latest', type=int, default=2, help='Sync latest N captures from rdk-x5 when --input is omitted')
    parser.add_argument('--host', default='rdk-x5')
    parser.add_argument('--output', type=Path, default=DEFAULT_OUT_ROOT)
    parser.add_argument('--min-sharpness', type=float, default=35.0)
    parser.add_argument('--stride-mm', type=float, default=35.0)
    parser.add_argument('--frame-step', type=int, default=3)
    parser.add_argument('--pseudo-model', type=Path, default=DEFAULT_ONNX)
    args = parser.parse_args(argv)

    if args.input:
        dirs = args.input
    else:
        dirs = sync_recent_captures(host=args.host, limit=args.sync_latest)
    summary = export_captures(
        dirs,
        args.output,
        min_sharpness=args.min_sharpness,
        stride_mm=args.stride_mm,
        frame_step=args.frame_step,
        pseudo_model=args.pseudo_model,
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

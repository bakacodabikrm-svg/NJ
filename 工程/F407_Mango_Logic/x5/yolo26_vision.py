"""YOLO26n 3-class scene perception + left-motor(+200 mm) claw reference for dynamic picking."""
import math
from pathlib import Path

from arm_geometry import MAX_PICK_STROKE_MM
from mango_detector import Detection
import numpy as np
from pick_sight import (FRONT_CAMERA_SERIAL, FRONT_FOCAL_PX, load_front_mount,
                        outward_mm, surface_centre, use_front_mount, vertical)
from row_reach_policy import StationReach, classify_reach
from row_scout import LIMIT_MM, continuous_sighting, required_stroke, sightings, stroke_overtravel
from vision import Tuning


DEFAULT_MOUNT_PATH = Path(__file__).with_name('front_camera_mount.json')


def measure_motor_reference(depth_360, fx, cx, *, offset_mm=200.0, default_motor_x=-79.4):
    """Measure the left stepper motor's 3D camera-X offset and project the claw plane (+200 mm)."""
    measured = False
    motor_x = float(default_motor_x)
    motor_z = 128.0
    motor_u = float(cx + motor_x * fx / motor_z)
    if depth_360 is not None and depth_360.shape[:2] == (360, 640):
        u0, u1 = 30, 115
        v0, v1 = 50, 235
        roi = depth_360[v0:v1, u0:u1]
        ys, xs = np.where((roi >= 95) & (roi <= 165))
        if len(xs) >= 80:
            u_pts = xs.astype(float) + float(u0)
            z_pts = roi[ys, xs].astype(float)
            x_pts = (u_pts - cx) * z_pts / fx
            cand_x = float(np.median(x_pts))
            if -110.0 <= cand_x <= -55.0:
                measured = True
                motor_x = cand_x
                motor_z = float(np.median(z_pts))
                motor_u = float(np.median(u_pts))
    jaw_x = motor_x + float(offset_mm)
    return {
        'motor_measured': measured,
        'motor_x_mm': round(motor_x, 1),
        'motor_z_mm': round(motor_z, 1),
        'motor_u_px': round(motor_u, 1),
        'jaw_offset_mm': round(float(offset_mm), 1),
        'jaw_x_mm': round(jaw_x, 1),
    }


def _find_parent_tree(box, trees):
    cx_b = 0.5 * (box[0] + box[2])
    cy_b = 0.5 * (box[1] + box[3])
    inside = [t for t in trees if t['box'][0] <= cx_b <= t['box'][2] and t['box'][1] <= cy_b <= t['box'][3]]
    if len(inside) == 1:
        return inside[0]
    if trees:
        return min(trees, key=lambda t: abs(0.5 * (t['box'][0] + t['box'][2]) - cx_b))
    return None


def analyze_yolo26_frame(bgr_360, depth_360, detections, cal, *, mount=None,
                         jaw_offset_mm=None, green_min_score=0.10, captured_s=0.0):
    """Evaluate YOLO26n green/yellow/tree detections into dynamic-pick targets with motor reference."""
    if mount is None and DEFAULT_MOUNT_PATH.is_file():
        mount = load_front_mount(DEFAULT_MOUNT_PATH)
    fx = float(cal.K[0, 0]) if cal is not None else FRONT_FOCAL_PX
    cx = float(cal.K[0, 2]) if cal is not None else 321.13
    tuning = Tuning(close_range=True)

    ctx_mount = mount
    if ctx_mount is None:
        from pick_sight import get_front_mount
        ctx_mount = get_front_mount()

    eff_offset = ctx_mount.motor_to_jaw_offset_mm if jaw_offset_mm is None else float(jaw_offset_mm)
    motor_ref = measure_motor_reference(
        depth_360, fx, cx,
        offset_mm=eff_offset,
        default_motor_x=ctx_mount.motor_default_x_mm,
    )
    jaw_x = motor_ref['jaw_x_mm']

    trees = [d for d in detections if d.get('name') == 'green_tree']
    green_raw = [d for d in detections if d.get('name') == 'green_mango' and float(d.get('score', 0.)) >= green_min_score]
    green_dets = [Detection(tuple(map(int, d['box'])), float(d['score'])) for d in green_raw]

    has_depth = depth_360 is not None and np.any(depth_360)
    report = {
        'rgb_epoch': float(captured_s),
        'status': 'observed' if has_depth else 'empty_depth',
        'focal_px': fx,
        'targets': [],
        'yolo_boxes': [
            dict(xyxy=b.xyxy, score=round(b.score, 4),
                 **b.surface_range(bgr_360, depth_360, cal, tuning, glare_score_threshold=green_min_score))
            for b in green_dets
        ],
    }

    targets = []
    with use_front_mount(ctx_mount):
        for yb, sg in zip(report['yolo_boxes'], sightings(report, active=True)):
            sg_c = continuous_sighting(sg)
            bx = tuple(map(int, sg_c.box))
            u_mid = 0.5 * (bx[0] + bx[2])
            v_mid = 0.5 * (bx[1] + bx[3])
            pt = sg_c.point
            height = vertical(pt) if pt is not None else None
            stroke = sg_c.stroke
            if stroke is None and sg_c.mark in (1, 2) and sg_c.surface is not None:
                stroke = required_stroke(sg_c.mark, sg_c.surface, point=pt)
            ow = outward_mm(pt) if pt is not None else None
            z_ref = pt[2] if pt is not None else 255.0
            jaw_u_at_fruit = round(cx + jaw_x * fx / max(150.0, z_ref), 1)
            dx_jaw = round(jaw_x - pt[0], 1) if pt is not None else None

            parent = _find_parent_tree(bx, trees)
            fruit_side = None
            if parent is not None:
                tree_cx = 0.5 * (parent['box'][0] + parent['box'][2])
                fruit_side = 'right' if u_mid >= tree_cx else 'left'

            reach = None
            if stroke is not None:
                grasp_ok = bool(sg_c.mark in (1, 2) and dx_jaw is not None and abs(dx_jaw) <= 20.0
                                and 0.0 <= stroke <= float(MAX_PICK_STROKE_MM[3]))
                reach = classify_reach(
                    [StationReach(0.0, (stroke, stroke), grasp_window_verified=grasp_ok)],
                    fruit_side=fruit_side,
                )

            targets.append({
                'bbox': list(bx),
                'u_center_px': round(u_mid, 1),
                'v_center_px': round(v_mid, 1),
                'jaw_u_px': jaw_u_at_fruit,
                'du_jaw_px': round(jaw_u_at_fruit - u_mid, 1),
                'dx_jaw_mm': dx_jaw,
                'confidence': round(float(sg_c.score), 4),
                'class_name': 'green_mango',
                'depth_mm': round(float(sg_c.surface), 1) if sg_c.surface is not None else None,
                'height_mm': round(float(height), 1) if height is not None else None,
                'outward_mm': round(float(ow), 1) if ow is not None else None,
                'mark': sg_c.mark,
                'stroke_mm': stroke,
                'required_stroke_mm': stroke,
                'excess_mm': stroke_overtravel(stroke),
                'stroke_limit_mm': LIMIT_MM,
                'range_status': yb.get('range_status'),
                'reason': sg_c.reason,
                'fruit_side': fruit_side,
                'reach_status': reach.status if reach else None,
                'camera_center_mm': [round(float(v), 1) for v in pt] if pt is not None else None,
            })

    # Sort primarily by closeness to jaw plane or confidence
    targets.sort(key=lambda t: (t['dx_jaw_mm'] is None, abs(t['dx_jaw_mm']) if t['dx_jaw_mm'] is not None else 9999.0))
    jaw_u_nom = round(cx + jaw_x * fx / 255.0, 1)
    return {
        'mode': 'yolo26_live',
        'vision_source': 'yolo26_bpu',
        'camera_serial': FRONT_CAMERA_SERIAL,
        'state': 'detected' if targets else 'no_target',
        'width': 640,
        'height': 360,
        'timestamp': float(captured_s),
        'capture_monotonic_s': float(captured_s),
        'motor_ref': motor_ref,
        'jaw_x_mm': jaw_x,
        'jaw_u_px': jaw_u_nom,
        'targets': targets,
        'scene_boxes': [
            {'class_name': d.get('name'), 'confidence': round(float(d.get('score', 0.)), 4), 'bbox': list(map(int, d['box']))}
            for d in detections
        ],
        'devices': {'camera': bool(bgr_360 is not None), 'depth': bool(has_depth), 'yolo26': True},
    }

"""Replay the sampled tree on X5 and classify its green fruit at the observed pose."""
import argparse
from collections import Counter
from dataclasses import asdict
import json
import math
from pathlib import Path

import cv2
import numpy as np

from analyze_geometry import calibrate, load_json, summarize_frame
from mango_detector import Detection
from observe_pc import intrinsic, measure_registered
from pick_sight import FRONT_DEPTH_STROKES
from rdk_pick import GOOD
from row_reach_policy import StationReach, classify_reach
from row_scout import grasp_error, required_stroke, sightings
from scene_yolo26_x5 import SceneDetector
from vision import Calibration, Tuning


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('model', type=Path)
    parser.add_argument('result', type=Path)
    args = parser.parse_args()

    cv2.setNumThreads(1)
    detector = SceneDetector(args.model, 2, .10)
    cal_data = load_json('calibration.json', args.capture)
    matrix = intrinsic(cal_data['rgb_intrinsic'])
    matrix[1, 2] -= 60
    cal = Calibration(matrix, np.eye(4), cal_data['rgb_distortion'], (640, 360))
    tuning = Tuning(close_range=True)
    rays = calibrate(args.capture)
    measurements = []
    for frame in load_json('frames.json', args.capture):
        rgb = cv2.imread(str(args.capture/frame['rgb']))[60:420]
        depth = cv2.imread(str(args.capture/frame['depth']), cv2.IMREAD_UNCHANGED)[60:420]
        detections = detector.detect(rgb)
        row, geometry = summarize_frame(frame, detections, rays, args.capture)
        _, _, fruits, _, right, forward = geometry
        picked = fruits['right']
        if picked[2] != 'green_mango':
            raise ValueError('The measured fruit on the far side was not green')
        [green] = [d for d in detections if d['name'] == 'green_mango']
        measured = measure_registered(dict(rgb_epoch=frame['rgb_s']), rgb, depth,
                                      [Detection(tuple(green['box']), green['score'])], cal, tuning)
        [current] = sightings(measured, active=True)
        xyz = picked[0]
        measurements.append(dict(frame=frame['rgb'], fruit_optical_mm=round(float(xyz[2]), 2),
                                 fruit_camera_xyz_mm=[round(float(v), 2) for v in xyz],
                                 fruit_ground_forward_mm=round(float(xyz@forward), 2),
                                 fruit_ground_right_mm=round(float(xyz@right), 2),
                                 fruit_angle_deg=round(row['fruit_angle_deg'], 3),
                                 branch_angle_deg=round(row['branch_angle_deg'], 3),
                                 fruit_side='right', in_window_depth_fraction=round(picked[3], 4),
                                 frame_pair_skew_ms=round(row['pair_skew_ms'], 2),
                                 existing_geometry=current.reason, existing_mark=current.mark,
                                 existing_required_mm=current.stroke))

    optical = [r['fruit_optical_mm'] for r in measurements]
    depths = (min(optical), max(optical))
    angles = [r[k] for r in measurements for k in ('fruit_angle_deg', 'branch_angle_deg')]
    tree_angle = (min(angles), max(angles))
    by_level = {level: required_stroke_interval(level, depths) for level in (1, 2)}
    required = (min(v[0] for v in by_level.values()), max(v[1] for v in by_level.values()))
    pose = StationReach(None, required)
    decision = classify_reach([pose], tree_yaw_deg=tree_angle, fruit_side='right')
    taught_z = FRONT_DEPTH_STROKES[2][0][0]
    reference_z, reference_x = min(GOOD[2], key=lambda item: abs(item[0]-taught_z))
    reference_stroke = required_stroke(2, reference_z)
    reference_window = math.isfinite(grasp_error(2, reference_z, reference_x))
    assert reference_stroke is not None and 0 <= reference_stroke <= 200 and reference_window
    historical_near = dict(level=2, labelled_success=True, optical_z_mm=reference_z,
                           camera_right_mm=reference_x, required_stroke_mm=reference_stroke,
                           matches_verified_window=reference_window)

    # These are rules tested under explicit station assumptions, separate from the observed replay.
    near_z, near_stroke = FRONT_DEPTH_STROKES[1][1]
    near = StationReach(800., (near_stroke, near_stroke), grasp_window_verified=True)
    far = StationReach(780., required)
    cases = {
        'calibrated_upper_depth_mm': near_z,
        'calibrated_upper_stroke_mm': near_stroke,
        'above_20_deg_with_reachable_later_stop': asdict(classify_reach(
            [far, near], tree_yaw_deg=tree_angle, fruit_side='right')),
        'above_20_deg_if_all_stops_confirmed_far': asdict(classify_reach(
            [far], tree_yaw_deg=tree_angle, fruit_side='right', row_coverage_complete=True)),
        'at_20_deg_if_all_stops_confirmed_far': asdict(classify_reach(
            [far], tree_yaw_deg=(20., 20.), fruit_side='right', row_coverage_complete=True)),
        'interval_crosses_rail_limit': asdict(classify_reach(
            [StationReach(800., (197., 203.), grasp_window_verified=True)],
            tree_yaw_deg=tree_angle, fruit_side='right', row_coverage_complete=True)),
        'one_stop_has_missing_depth': asdict(classify_reach(
            [far, StationReach(850., None)], tree_yaw_deg=tree_angle,
            fruit_side='right', row_coverage_complete=True)),
    }
    assert decision.status == 'far_at_observed_positions'
    assert cases['above_20_deg_with_reachable_later_stop']['status'] == 'near'
    assert cases['above_20_deg_if_all_stops_confirmed_far']['status'] == 'defer_next_row'
    assert cases['at_20_deg_if_all_stops_confirmed_far']['status'] == 'far_in_current_row'
    assert cases['interval_crosses_rail_limit']['status'] == 'reobserve'
    assert cases['one_stop_has_missing_depth']['status'] == 'reobserve'
    result = dict(
        replay_backend=detector.backend, samples=len(measurements), target='right_green_mango',
        scope='stationary_fixture_observed_pose', fruit_optical_z_mm=depths,
        tree_yaw_evidence_deg=tree_angle, stroke_diagnostic_by_level_mm=by_level,
        existing_geometry_status=dict(Counter(row['existing_geometry'] for row in measurements)),
        observed_decision=asdict(decision), historical_near_reference=historical_near,
        policy_cases=cases, observations=measurements)
    args.result.write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({key: value for key, value in result.items() if key != 'observations'}))


def required_stroke_interval(level, depth_interval):
    result = tuple(required_stroke(level, z) for z in depth_interval)
    if any(value is None for value in result):
        raise ValueError('Unresolved diagnostic demand')
    return result


if __name__ == '__main__':
    main()

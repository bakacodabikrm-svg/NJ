"""Tests for glare-tolerant core surface extraction and configurable front camera mounts."""
import math
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "x5"))
from depthless_scout import DepthlessScout
from mango_detector import Detection, height_from_camera
from pick_sight import (FrontCameraMount, get_front_mount, load_front_mount,
                        outward_mm, use_front_mount, vertical)
from row_scout import ObservedMotionInventory, Sighting, front_geometry, required_stroke
from vision import Calibration, Tuning


CAL = Calibration(np.array([[360., 0, 320], [0, 360, 180], [0, 0, 1]]),
                  np.eye(4), image_size=(640, 360))
MOUNT_PATH = Path(__file__).resolve().parents[1] / "x5" / "front_camera_mount.json"


def _glare_scene(depth_mm=360):
    bgr = np.full((180, 220, 3), 95, np.uint8)
    depth = np.full(bgr.shape[:2], depth_mm, np.uint16)
    cv2.ellipse(bgr, (110, 90), (22, 26), 0, 0, 360, (30, 165, 55), -1)
    cv2.rectangle(bgr, (86, 62), (134, 98), (135, 160, 138), -1)
    return bgr, depth, (86, 62, 134, 118)


class GlareFallbackTests(unittest.TestCase):
    def test_glare_core_recovers_with_confident_yolo_and_keeps_guards(self):
        bgr, depth, box = _glare_scene(360)
        tuning = Tuning(close_range=True)

        low_score = Detection(box, .15)
        self.assertEqual(low_score.surface_range(bgr, depth, CAL, tuning)['range_status'],
                         'insufficient_support')

        # Lower glare threshold allows YOLO26n BPU green detections with glare recovery.
        res_yolo26 = Detection(box, .14).surface_range(bgr, depth, CAL, tuning, glare_score_threshold=0.10)
        self.assertEqual(res_yolo26['range_status'], 'measured')
        self.assertEqual(res_yolo26['surface_optical_z_mm'], 360.0)

        high_score = Detection(box, .92)
        res = high_score.surface_range(bgr, depth, CAL, tuning)
        self.assertEqual(res['range_status'], 'measured')
        self.assertEqual(res['surface_optical_z_mm'], 360.0)

        mixed = depth.copy()
        mixed[:, 112:] = 800
        self.assertEqual(high_score.surface_range(bgr, mixed, CAL, tuning)['range_status'],
                         'mixed_depth')

        zero = np.zeros_like(depth)
        self.assertEqual(high_score.surface_range(bgr, zero, CAL, tuning)['range_status'],
                         'insufficient_support')

        gray = np.full_like(bgr, 150)
        self.assertEqual(Detection(box, .95).surface_range(gray, depth, CAL, tuning)['range_status'],
                         'insufficient_support')

    def test_shadowed_core_recovers_with_foreground_depth_clustering(self):
        # Simulate dim/desaturated shadowed mango under leaves: S=30 (<44) and V=43 (<140),
        # so strict green and glare fallbacks fail, while foreground clustering (S>=24, V>=28) recovers it.
        bgr = np.full((180, 220, 3), (38, 43, 38), np.uint8)
        cv2.ellipse(bgr, (110, 90), (24, 28), 0, 0, 360, (36, 42, 36), -1)
        depth = np.full(bgr.shape[:2], 285, np.uint16)
        box = (86, 62, 134, 118)
        tuning = Tuning(close_range=True)

        # Low-confidence box must still reject
        self.assertEqual(Detection(box, .30).surface_range(bgr, depth, CAL, tuning)['range_status'],
                         'insufficient_support')
        # Confident box recovers surface via foreground depth clustering
        res = Detection(box, .75).surface_range(bgr, depth, CAL, tuning)
        self.assertEqual(res['range_status'], 'measured')
        self.assertEqual(res['surface_optical_z_mm'], 285.0)
        # Bimodal foreground/background depth still triggers mixed_depth guard
        bimodal = depth.copy()
        bimodal[:, 112:] = 500
        self.assertEqual(Detection(box, .75).surface_range(bgr, bimodal, CAL, tuning)['range_status'],
                         'mixed_depth')


class FrontMountConfigTests(unittest.TestCase):
    def test_load_and_restore_front_mount(self):
        mount = load_front_mount(MOUNT_PATH)
        self.assertAlmostEqual(mount.pitch_deg, 40.2)
        self.assertAlmostEqual(mount.camera_height_mm, 586.1)
        self.assertEqual(mount.speed_range, (0.55, 0.95))
        self.assertAlmostEqual(mount.motor_default_x_mm, -79.4)
        self.assertAlmostEqual(mount.motor_to_jaw_offset_mm, 184.4)

        baseline_h = height_from_camera((0, 0, 400))['estimated_height_mm']
        self.assertAlmostEqual(baseline_h, 400.6, places=1)

        with use_front_mount(mount):
            h_b = vertical((143.2, -58.0, 272.0))
            h_a = vertical((135.7, -13.0, 368.0))
            self.assertEqual(front_geometry((143.2, -58.0, 272.0), 254.0)[0], 1)
            self.assertEqual(front_geometry((135.7, -13.0, 368.0), 346.0)[0], 2)
            self.assertAlmostEqual(h_b, 455.3, delta=2.0)
            self.assertAlmostEqual(h_a, 359.0, delta=3.0)

        self.assertAlmostEqual(height_from_camera((0, 0, 400))['estimated_height_mm'], baseline_h, places=1)
        self.assertAlmostEqual(get_front_mount().pitch_deg, 35.0)

    def test_geometric_stroke_when_outward_offsets_configured(self):
        mount = FrontCameraMount(pitch_deg=40.2, camera_height_mm=586.1,
                                 outward_offsets_mm={1: 39.3, 2: 14.9})
        with use_front_mount(mount):
            pt_b = (143.2, -58.0, 272.0)
            expected = round(outward_mm(pt_b) - 39.3, 1)
            self.assertEqual(required_stroke(1, 254.0, point=pt_b), expected)

    def test_depthless_and_observed_motion_with_lateral_slip_mount(self):
        mount = load_front_mount(MOUNT_PATH)
        p = math.radians(mount.pitch_deg)
        with use_front_mount(mount):
            for h, mark in ((462.0, 1), (369.0, 2)):
                with self.subTest(mark=mark):
                    est = DepthlessScout(CAL)
                    z = 250.0 if mark == 1 else 330.0
                    y = (mount.camera_height_mm - h - z * math.sin(p)) / math.cos(p)
                    out = None
                    for i, s in enumerate((0., 25., 50., 75., 100.)):
                        xyz = np.array([25. + s * 0.68, y, z])
                        uv, _ = CAL.pixel(xyz)
                        depth = z - 15.
                        width = (z / depth - 1.) * 360. / .42
                        dx, dy = width * .5, width * .65
                        box = (uv[0] - dx, uv[1] - dy, uv[0] + dx, uv[1] + dy)
                        sight = Sighting(box, .92, None, None, None, None, None, 'depth_pending')
                        out = est.update(5. + i * .25,
                                         dict(s_mm=s, yaw_deg=0., phase='scout', pose_valid=True),
                                         [sight])
                    self.assertIsNotNone(out)
                    self.assertEqual(out.source, 'height_plane')
                    self.assertEqual(out.sighting.mark, mark)

            inv = ObservedMotionInventory()
            t = None
            for i, s in enumerate((1960., 1990., 2020., 2050.)):
                x = 60. + (s - 1960.) * 0.64
                z_surf = 223. + (s - 1960.) * 0.14
                z = z_surf + 18.
                y = (mount.camera_height_mm - 462.0 - z * math.sin(p)) / math.cos(p)
                pt = (x, y, z)
                sight = Sighting((380 + i * 25, 100, 420 + i * 25, 150), .94,
                                 pt, z_surf, *front_geometry(pt, z_surf), p)
                t, = inv.observe(True, 1. + i * .25, s, [sight], direction=-1)
            self.assertIsNotNone(t.view_rate)
            self.assertIsNotNone(t.stop)


if __name__ == '__main__':
    unittest.main()

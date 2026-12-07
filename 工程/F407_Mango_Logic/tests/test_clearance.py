"""Regression cases for batched projection and depth sampling of the open jaw."""
from dataclasses import replace
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'x5'))
from test_vision import CAL, scene
from vision import Calibration, Tuning, _clear, find_targets


def scalar_probes(frame, cal, target, tuning):
    """Point-by-point oracle for the sampled free-space part of the check."""
    for offset in np.linspace(tuning.inspect_approach_mm, 0, 7):
        dy = -np.sign(target.xyz_mm[1]) * offset
        for dx in (-tuning.tool_half_width_mm, 0., tuning.tool_half_width_mm):
            for dz in (-tuning.tool_half_height_mm, 0., tuning.tool_half_height_mm):
                projection = cal.pixel(target.xyz_mm + [dx, dy, dz])
                if projection is None:
                    return False
                uv, expected = projection
                x, y = np.rint(uv).astype(int)
                height, width = frame.depth_mm.shape
                if not (1 <= x < width-1 and 1 <= y < height-1):
                    return False
                patch = frame.depth_mm[y-1:y+2, x-1:x+2]
                data = patch[np.isfinite(patch) & (patch > 0)]
                if len(data) < 3:
                    return False
                seen = np.percentile(data, 25)
                if seen >= expected-5:
                    continue
                if (offset > target.short_mm*.75 or
                        abs(seen-target.surface_z_mm) > target.short_mm*.35 or
                        cv2.pointPolygonTest(target.contour, (float(x),float(y)),False) < 0):
                    return False
    return True


class ClearanceTests(unittest.TestCase):
    def setUp(self):
        self.frame = scene(pads=False)
        self.target, = find_targets(self.frame, CAL, 1.0, check_clearance=False)
        self.tuning = Tuning()
        self.yellow = np.zeros_like(self.frame.depth_mm, dtype=np.uint8)

    def compare(self, cal, target):
        before = scalar_probes(self.frame, cal, target, self.tuning)
        after = _clear(self.frame, cal, target, self.tuning, self.yellow)
        self.assertEqual(after, before)
        return after

    def test_edges_both_sides_and_distorted_lens(self):
        for sign in (1,-1):
            side = np.diag([sign,sign,1,1])
            cal = Calibration(CAL.K, side @ CAL.body_from_camera,
                              [.12,-.06,.001,-.001,.02])
            target = replace(self.target, xyz_mm=side[:3,:3] @ self.target.xyz_mm)
            self.assertTrue(self.compare(cal, target))
            for shift in ([150,0,0], [0,-sign*450,0], [0,0,-150]):
                self.assertFalse(self.compare(cal, replace(target, xyz_mm=target.xyz_mm+shift)))

    def test_sparse_depth_and_fractional_detection_boundary(self):
        frame = self.frame
        frame.depth_mm = np.full(frame.depth_mm.shape, 850., dtype=np.float64)
        # Separate the first 3x3 patch from its neighbouring cross-sections.
        self.tuning = replace(self.tuning, tool_half_width_mm=40,
                              tool_half_height_mm=30, inspect_approach_mm=130)
        first = self.target.xyz_mm + [-self.tuning.tool_half_width_mm,
                                      -self.tuning.inspect_approach_mm,
                                      -self.tuning.tool_half_height_mm]
        uv, z = CAL.pixel(first)
        x,y = np.rint(uv).astype(int)
        patch = frame.depth_mm[y-1:y+2, x-1:x+2]
        rng = np.random.default_rng(42)
        # Construct mixed-depth patches whose interpolated quartile differs by
        # a fraction of a millimetre across the obstruction threshold.
        for count in range(2,10):
            for delta in (-.125,.125):
                vals = np.arange(count, dtype=float)*4
                vals += z-5+delta-np.percentile(vals,25)
                invalid = np.resize([np.nan,0.,np.inf], 9-count)
                patch[:] = rng.permutation(np.concatenate((vals,invalid))).reshape(3,3)
                self.assertEqual(self.compare(CAL,self.target), count>=3 and delta>0)


if __name__ == '__main__':
    unittest.main()

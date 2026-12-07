import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'x5'))
from mango_detector import Detection
from observe_pc import FrameObserver, RegisteredColor, observe


def factory_data():
    intrinsic = dict(fx=400., fy=400., cx=320., cy=240., width=640, height=480)
    return dict(serial='station', depth_intrinsic=intrinsic.copy(), rgb_intrinsic=intrinsic.copy(),
                color_mode='native 640x360 padded top/bottom 60', rgb_distortion=[0.]*5,
                depth_distortion=[0.]*5, d2c_rotation=np.eye(3).ravel().tolist(),
                d2c_translation_mm=[0., 0., 0.])


def opencv_z_buffer(registered, depth):
    z = depth.ravel()
    points = registered.rays[z > 0]*z[z > 0, None] + registered.translation
    points = points[(points[:, 2] > 0) & (points[:, 2] < 65535)]
    uv, _ = cv2.projectPoints(points, np.zeros(3), np.zeros(3), registered.cal.K, registered.cal.distortion)
    x, y = np.rint(uv.reshape(-1, 2)).astype(int).T
    keep = (0 <= x) & (x < 640) & (0 <= y) & (y < 360)
    result = np.full((360, 640), 65535, dtype=np.uint16)
    np.minimum.at(result, (y[keep], x[keep]), np.rint(points[keep, 2]).astype(np.uint16))
    result[result == 65535] = 0
    return result


class LiveFrameAnalysis(unittest.TestCase):
    def test_registered_frame_matches_burst_and_reuses_supplied_boxes(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root/'calibration_station.json').write_text(json.dumps(factory_data()))
            color = np.full((360, 640, 3), 90, np.uint8)
            cv2.ellipse(color, (340, 180), (20, 30), 0, 0, 360, (28, 170, 55), -1)
            depth = np.full((480, 640), 290, np.uint16)
            boxes = (Detection((320, 150, 361, 211), .91),)
            detector = Mock()
            detector.detect.return_value = boxes
            observer = FrameObserver('station', root, detector=detector)
            args = dict(rgb_epoch=100., depth_epoch=100.01, depth_frame=51)
            live = observer.analyze(color, depth, **args, boxes=boxes)
            self.assertEqual(live['yolo_boxes'][0]['range_status'], 'measured')
            self.assertEqual(live['targets'][0]['surface_optical_z_mm'], 290.)
            self.assertEqual(live['pair_delta_ms'], 10.)
            self.assertEqual(observer.analyze(color, depth, **args, boxes=())['targets'], [])
            detector.detect.assert_not_called()

            (root/'capture_meta.json').write_text(json.dumps({'serial':'station'}))
            (root/'rgb.json').write_text(json.dumps([dict(epoch=100., width=640, height=360, file='c.png')]))
            (root/'depth.json').write_text(json.dumps([dict(system_us=100010000, frame=51, file='d.png')]))
            cv2.imencode('.png', color)[1].tofile(root/'c.png')
            cv2.imencode('.png', depth)[1].tofile(root/'d.png')
            self.assertEqual(observe(root, root, detector=detector)['frames'], [live])
            detector.detect.assert_called_once()

            for skew in (-.035, .035):
                result = observer.analyze(color, depth, rgb_epoch=100., depth_epoch=100.+skew, depth_frame=0, boxes=())
                self.assertEqual(result['status'], 'observed')
            late = observer.analyze(color, depth, rgb_epoch=100., depth_epoch=100.036, depth_frame=51, boxes=boxes)
            self.assertEqual(late['status'], 'unsynchronized')
            self.assertNotIn('surface_optical_z_mm', late['yolo_boxes'][0])
            self.assertEqual(observer.analyze(color, None, rgb_epoch=100., boxes=boxes)['status'], 'missing_depth')
            self.assertEqual(observer.analyze(color[:300], depth, **args)['status'], 'uncalibrated_color_profile')

    def test_projection_matches_opencv_at_edges_ties_and_for_extended_distortion(self):
        cfg = factory_data()
        cfg['rgb_intrinsic']['cx'] += .5
        depth = np.zeros((480, 640), np.uint16)
        rng = np.random.default_rng(580)
        depth[::3, ::2] = rng.integers(150, 900, size=depth[::3, ::2].shape, dtype=np.uint16)
        brown = [-.19, .081, .006, -.002, .012]
        for distortion, shift in [([0.]*4, 0.), (brown, -12.42), (brown+[0.]*3, -12.42),
                                  (brown+[.04, -.01, .002], -12.42), (brown+[0.]*7, -12.42),
                                  (brown+[0.]*7+[.02, -.04], -12.42)]:
            with self.subTest(distortion=distortion):
                cfg.update(rgb_distortion=distortion, d2c_translation_mm=[shift, 0., 0.])
                registered = RegisteredColor(cfg)
                np.testing.assert_array_equal(registered.project(depth), opencv_z_buffer(registered, depth))


if __name__ == '__main__':
    unittest.main()

import hashlib
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from field_preview import FieldPreview


class FieldPreviewTests(unittest.TestCase):
    def test_matching_native_capture_depth_and_intermediate_height(self):
        with tempfile.TemporaryDirectory() as home:
            directory=Path(home)
            p=FieldPreview(directory,directory,SimpleNamespace(last_chassis=None))
            color=np.zeros((360,640,3),np.uint8)
            depth=np.full((360,640),298,np.uint16)
            box={'xyxy':[280,171,330,240],'score':.92,'range_status':'measured',
                 'surface_optical_z_mm':298.,'surface_camera_mm':[-12.,20.,298.]}
            p.frame(color,depth,time.monotonic(),{'targets':[],'yolo_boxes':[box]},read_run_id=None)
            row=json.loads((directory/'latest.json').read_text())
            self.assertEqual((row['state'],row['mode'],row['width'],row['height']),('detected','standby',640,360))
            self.assertEqual(row['targets'][0]['reason'],'out_of_reach')
            self.assertEqual(row['targets'][0]['mark'],3)
            self.assertGreater(row['targets'][0]['stroke_mm'],200)
            self.assertEqual(row['targets'][0]['required_stroke_mm'],row['targets'][0]['stroke_mm'])
            self.assertAlmostEqual(row['targets'][0]['excess_mm'],round(row['targets'][0]['stroke_mm']-200,2))
            self.assertEqual(row['targets'][0]['depth_mm'],298)
            for name in ['image','depth']:
                self.assertEqual(hashlib.sha256((directory/row[f'{name}_file']).read_bytes()).hexdigest(),row[f'{name}_sha256'])
            saved=cv2.imread(str(directory/row['depth_file']),cv2.IMREAD_UNCHANGED)
            np.testing.assert_equal(saved,depth)
            p.run_id=51
            p.frame(color,depth,time.monotonic(),{'targets':[],'yolo_boxes':[]},read_run_id=None)
            self.assertEqual(json.loads((directory/'latest.json').read_text())['frame_id'],row['frame_id'])

    def test_fault_or_completed_route_does_not_mean_a_grasp(self):
        with tempfile.TemporaryDirectory() as home:
            directory=Path(home)
            (directory/'run-101.json').write_text(json.dumps(dict(run_id=101,phase='done',targets=[])))
            p=FieldPreview(directory,directory,SimpleNamespace(last_chassis=None))
            self.assertEqual(p.last_run['phase'],'done')
            self.assertIsNone(p.last_pick)
            p.unavailable()
            row=json.loads((directory/'latest.json').read_text())
            self.assertEqual(row['state'],'camera_unavailable')
            self.assertEqual(row['targets'],[])

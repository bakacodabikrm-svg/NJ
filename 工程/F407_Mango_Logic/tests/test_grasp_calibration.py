from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'x5'))
import grasp_calibration as grasp
from vision import Calibration


class GraspCalibrationTests(unittest.TestCase):
    def test_marker_uses_registered_depth_at_the_optical_centre(self):
        image=np.full((360,640),220,np.uint8)
        image[127:233,267:373]=cv2.resize(grasp.marker_image(),(106,106),interpolation=cv2.INTER_NEAREST)
        rgb=cv2.cvtColor(image,cv2.COLOR_GRAY2BGR)
        depth=np.full(image.shape,430,np.uint16)
        cal=Calibration([[420,0,319.5],[0,420,179.5],[0,0,1]],np.eye(4))
        detector=cv2.aruco.ArucoDetector(grasp.dictionary())
        np.testing.assert_allclose(grasp.marker_point(rgb,depth,cal,detector),[0,0,430],atol=.5)
        depth[154:206,292:320]=0
        self.assertIsNone(grasp.marker_point(rgb,depth,cal,detector))

    def test_fit_solves_intermediate_angles_and_chassis_error(self):
        pitch=np.deg2rad(35)
        s,c=np.sin(pitch),np.cos(pitch)
        j=np.array([[0,0],[-s/60,c/72],[c/60,s/72]])
        origin=np.array([120,-80,410])
        def point(q):
            return origin+j@q
        angles=[(0,0),(4800,0),(0,7200),(4800,7200),(1000,1500),(3500,4400),(1500,5600)]
        cal=grasp.GraspCalibration([(q,point(q)) for q in angles])
        aim=cal.aim(point((2450,3710))+[28,0,0])
        np.testing.assert_allclose([aim.extension_deg,aim.lift_deg,aim.camera_right_mm],[2450,3710,28])
        self.assertTrue(aim.within_calibration)
        self.assertFalse(cal.aim(point((6500,3600))).within_calibration)
        samples=[(q,point(q)) for q in angles]
        samples[-1]=(angles[-1],point(angles[-1])+[0,20,0])
        with self.assertRaisesRegex(ValueError,'核验误差'):
            grasp.GraspCalibration(samples)

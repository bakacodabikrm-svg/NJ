import math
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from right_background import RightBackground
from vision import Calibration


class TestRightBackground(unittest.TestCase):
    def setUp(self):
        self.k=np.array([[360.,0,320.],[0,360.,180.],[0,0,1.]])
        self.bg=RightBackground(Calibration(self.k,np.eye(4)), budget_s=2.)
        rng=np.random.default_rng(174)
        # Turquoise textured wall at 1 m; green detection and orange/white claw
        # in front of it must never contribute to the pose.
        noise=cv2.GaussianBlur(rng.integers(0,255,(360,640),np.uint8),(3,3),0)
        self.image=cv2.merge((noise,noise,np.zeros_like(noise)))
        self.depth=np.full(noise.shape,1000,np.uint16)

    def view(self, dx, angle):
        th=math.radians(angle)
        r=np.array([[math.cos(th),-math.sin(th),0.],[math.sin(th),math.cos(th),0.],[0.,0.,1.]])
        center=np.array([dx,0.,0.])
        cam_from_plane=r.T-np.outer(r.T@center,[0,0,.001])
        h=self.k@cam_from_plane@np.linalg.inv(self.k)
        rgb=cv2.warpPerspective(self.image,h,(640,360))
        return rgb

    def test_motion_direction_rotation_and_segment(self):
        at=10.
        seed=self.bg.update(at,self.image,self.depth,[])
        self.assertTrue(seed['valid']); self.assertEqual(seed['steps'],0)
        for dx,rot in [(40,1.),(75,2.)]:
            at+=.35
            frame=self.bg.update(at,self.view(dx,rot),self.depth,[(220,110,330,240)])
            self.assertTrue(frame['valid'],frame)
            self.assertEqual(frame['segment'],seed['segment'])
            self.assertGreaterEqual(frame['inliers'],14)
            pose=np.asarray(frame['anchor_from_camera'])
            np.testing.assert_allclose(pose[:3,3],(dx,0,0),atol=3.)
            self.assertAlmostEqual(math.degrees(math.atan2(pose[1,0],pose[0,0])),rot,delta=.4)
        self.assertEqual(self.bg.update(at,self.image,self.depth,[])['reason'],'duplicate_frame')
        self.assertFalse(self.bg.update(at+.1,self.image,self.depth,[(0,0,640,360)])['valid'])
        restart=self.bg.update(at+.2,self.image,self.depth,[])
        self.assertNotEqual(restart['segment'],seed['segment']); self.assertEqual(restart['steps'],0)

    def test_near_field_and_failed_frame(self):
        near=self.depth.copy(); near.fill(265)
        self.assertFalse(self.bg.update(2.,self.image,near,[])['valid'])
        self.bg.update(2.1,self.image,self.depth,[])
        # A foreign texture has no rigid registration with the prior wall.
        other=np.flip(self.image,axis=1).copy()
        fail=self.bg.update(2.4,other,self.depth,[])
        self.assertFalse(fail['valid'])
        self.assertNotIn('anchor_from_camera',fail)


if __name__=='__main__':
    unittest.main()

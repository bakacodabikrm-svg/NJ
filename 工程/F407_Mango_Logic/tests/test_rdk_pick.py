import json
from pathlib import Path
import struct
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT/'x5'))
from mango_detector import Detection
from rdk_pick import FrontSight, Fruit, Observation, PostStop, Rearm, RecheckMiss, choose, pick


def fruit(x=104., depth=298., mark=2, stroke=190.):
    return Fruit(mark,(x,96.,depth+20),depth,stroke,(400,220,455,275))


def observed(at,*fruits):
    return Observation(at, fruits, len(fruits))


class MovingPick(unittest.TestCase):
    def test_request_stop_tracks_motion_and_processing_delay(self):
        before = observed(3,fruit(134.))
        current = observed(3.1,fruit(124.))
        self.assertIsNone(choose(before,current,None,3.1,0.))
        self.assertEqual(choose(before,current,None,3.15,.12), current.fruits[0])
        self.assertIsNone(choose(before,current,1,3.15,.12))
        self.assertIsNone(choose(before,current,None,4.,.12))

    def test_verified_marks_and_counterexamples(self):
        for mark,depth,x in [(1,278,144.8),(1,233,156.8),(2,272,148.7),(2,310,100.)]:
            self.assertLess(fruit(x,depth,mark).alignment_error(),1)
        for mark,depth,x in [(1,281,121.1),(2,301,132.1),(2,316,75.9)]:
            self.assertEqual(fruit(x,depth,mark).alignment_error(), float('inf'))

    def test_post_stop_requires_new_stable_pairs_and_recomputes_stroke(self):
        lock = PostStop(fruit(stroke=160.), 20.)
        for i in range(1,7):
            self.assertIsNone(lock.observe(observed(20+i*.05,fruit()),20.31))
        for i in range(7,11):
            self.assertIsNone(lock.observe(observed(20+i*.05,fruit(stroke=192.)),20.31))
        final = lock.observe(observed(20.55,fruit(stroke=192.)),20.31)
        self.assertEqual(final.stroke,192.)

    def test_lost_ambiguous_or_replaced_target_does_not_pick(self):
        for frame in (observed(3.1),observed(3.1,fruit(100),fruit(110)),
                      observed(3.1,fruit(150)),observed(3.1,fruit(mark=1)),observed(4.,fruit())):
            with self.subTest(frame=frame), self.assertRaises(ValueError):
                PostStop(fruit(),3.).observe(frame,3.05)

    def test_after_braking_outside_pick_window_does_not_pick(self):
        lock = PostStop(fruit(), 20.)
        for i,x in enumerate([112,121,130,137,139,139,139],1):
            self.assertIsNone(lock.observe(observed(20+i*.05,fruit(x)),20.01))

    def test_pick_transaction_uses_final_length_and_does_not_retry_uncertain_submission(self):
        def setup():
            stamp=time.monotonic()
            link=Mock()
            link.request_stop.return_value=902
            link.wait_stopped.return_value=SimpleNamespace(received_at=stamp,board_ms=123,
                vx_mm_s=0,vy_mm_s=0,yaw_deg=3.2,gyro_valid=True,wheels_valid=True,bench_fixed=False)
            link.wait_result.return_value='done'
            def read():
                time.sleep(.002)
                return observed(time.monotonic(),fruit(stroke=193.2))
            return stamp,link,SimpleNamespace(read=read)
        stamp,link,sight=setup()
        result,_=pick(link,sight,fruit(stroke=150.),stamp)
        self.assertEqual(result,'done')
        link.request_stop.assert_called_once_with(bench_fixed=False)
        self.assertEqual(link.submit.call_args.args,(902,3,2,193.2))
        self.assertGreater(link.submit.call_args.kwargs['captured_at'],stamp)
        stamp,link,sight=setup()
        link.submit.side_effect=TimeoutError('ACK unknown')
        with self.assertRaises(TimeoutError):
            pick(link,sight,fruit(),stamp)
        link.submit.assert_called_once()
        link.cancel.assert_not_called()
        stamp,link,sight=setup()
        sight.read=lambda:observed(time.monotonic(),fruit(mark=1))
        with self.assertRaises(RecheckMiss):
            pick(link,sight,fruit(),stamp)
        link.submit.assert_not_called()
        link.cancel.assert_called_once_with(902)

    def test_rearm_requires_measured_background_and_no_remaining_fruit(self):
        gate=Rearm(fruit())
        missing=np.zeros((360,640),np.uint16)
        background=np.full_like(missing,450)
        for i in range(10):
            self.assertFalse(gate.cleared(Observation(i*.1,(),0,(),missing)))
            self.assertFalse(gate.cleared(Observation(i*.1,(),1,(fruit().box,),background)))
        for i in range(6):
            self.assertFalse(gate.cleared(Observation(2+i*.1,(),0,(),background)))
        self.assertTrue(gate.cleared(Observation(2.7,(),0,(),background)))


class BoardFrames(unittest.TestCase):
    def test_native_crop_identity_depth_and_frame_replay(self):
        factory = PROJECT.parents[1]/'rdk_x5_dev/yolo26'
        class Detector:
            def detect(self,image):
                if image.shape != (360,640,3):
                    raise AssertionError('Padded image was passed into trained detector')
                return (Detection((405,250,461,320),.95),)
        color = np.zeros((480,640,3),np.uint8)
        cv2.ellipse(color,(433,345),(27,34),0,0,360,(25,150,40),-1)
        depth = np.zeros((480,640),np.uint16)
        depth[color[:,:,1]>0] = 300
        with tempfile.TemporaryDirectory() as tmp:
            directory=Path(tmp)
            manifest=directory/'rgbd_status.json'
            rows=[dict(type=k,serial='AY4J53100HG',stream_index=1,live=True,width=640,height=480)
                  for k in ['rgb','depth']]
            manifest.write_text(json.dumps(dict(timestamp=time.time(),streams=rows)))
            sight=FrontSight(factory,directory,manifest,Detector())
            stamp=time.monotonic()
            for kind,array in [('rgb',color),('depth',depth)]:
                header=struct.pack('<QdII',1,stamp,640,480)
                if kind=='depth':
                    header+=struct.pack('<f',1.)
                (directory/f'mango_yolo26_{kind}1.bin').write_bytes(header+array.tobytes())
            frame=sight.read()
            self.assertEqual(frame.box_count,1)
            self.assertEqual(len(frame.fruits),1)
            self.assertEqual(frame.fruits[0].mark,2)
            self.assertEqual(frame.fruits[0].surface,300)
            self.assertAlmostEqual(frame.fruits[0].stroke,193.0,delta=.2)
            self.assertIsNone(sight.read())


if __name__=='__main__':
    unittest.main()

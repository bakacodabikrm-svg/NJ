"""Two-class observations stay in the RGB preview, outside the picking report."""
import asyncio
from contextlib import asynccontextmanager, nullcontext, ExitStack
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
import capture_pc
import console_preview
import live_depth
import mango_detector as models
import observe_pc


class ScenePreviewTests(unittest.TestCase):
    def test_front_jaw_ambiguity_includes_partial_entry_and_unresolved_ties(self):
        bgr=np.zeros((80,160,3),np.uint8)
        a=models.SceneDetection((0,0,80,80),.91,'gripper')
        b=models.SceneDetection((80,0,160,80),.72,'gripper')
        fruit=models.SceneDetection((35,30,75,60),.8,'yellow_mango')
        bgr[20:50,18:35]=255
        # The first visible fingertips might be the only evidence at entry.
        self.assertEqual(models.front_scene_observations(bgr,[fruit,a]),([fruit,a],False))
        self.assertEqual(models.front_scene_observations(bgr,[fruit,a,b]),([fruit],True))
        bgr[30:57,35:62]=(0,120,250)
        self.assertEqual(models.front_scene_observations(bgr,[fruit,b,a]),([fruit,a],False))
        bgr[:,80:]=bgr[:,:80]
        self.assertEqual(models.front_scene_observations(bgr,[a,fruit,b]),([fruit],True))
        bgr[:,:80]=0
        self.assertEqual(models.front_scene_observations(bgr,[fruit,a,b]),([fruit],True))

    def test_overlapping_classes_survive_and_duplicates_are_suppressed(self):
        detector=object.__new__(models.SceneDetector)
        detector.size,detector.threshold,detector.input=320,.45,'images'
        detector.names=('yellow_mango','gripper')
        detector.session=Mock()
        raw=np.array([[160,160,64,40,.9,.1],[160,160,64,40,.8,.2],
                      [160,160,64,40,.1,.85],[80,80,10,10,.1,.2]],np.float32).T[None]
        detector.session.run.return_value=[raw]
        boxes=detector.detect(np.zeros((360,640,3),np.uint8))
        self.assertEqual([(b.label,b.xyxy) for b in boxes],
                         [('yellow_mango',(256,140,384,220)),('gripper',(256,140,384,220))])

    def test_overlay_and_overlay_failure_never_enter_pick_report(self):
        green=models.Detection((100,100,160,140),.95)
        scene_box=models.SceneDetection((90,100,170,160),.87,'gripper')
        for broken in (False,True):
            with self.subTest(broken=broken), ExitStack() as stack:
                image=np.zeros((360,640,3),np.uint8)
                stop=threading.Event()
                @asynccontextmanager
                async def camera(*args,**kwargs):
                    yield None,None,{'rgb_profile':{}}
                stack.enter_context(patch.object(capture_pc,'colour_reader',camera))
                stack.enter_context(patch.object(capture_pc,'calibrated',return_value=True))
                stack.enter_context(patch.object(capture_pc,'latest_colour',return_value=(9.,image)))
                depth=Mock()
                depth.nearest.return_value=None
                stack.enter_context(patch.object(live_depth,'DepthStream',return_value=nullcontext(depth)))
                analyzer=stack.enter_context(patch.object(observe_pc,'FrameObserver')).return_value
                analyzer.analyze.return_value={'status':'observed','yolo_boxes':[{'surface_optical_z_mm':240.}]}
                green_detector, scene, sight=Mock(),Mock(),Mock()
                green_detector.detect.return_value=[green]
                scene.detect.return_value=[scene_box]
                if broken:
                    scene.detect.side_effect=ValueError('invalid observation model')
                sight.wait.return_value=[]
                output=[]
                def publish(frame):
                    output.append(frame)
                    stop.set()
                asyncio.run(console_preview._stream(console_preview.DEFAULT_SERIAL,stop,publish,
                            green_detector,'',sight,1,scene))
                self.assertIs(green_detector.detect.call_args.args[0],scene.detect.call_args.args[0])
                self.assertEqual(analyzer.analyze.call_args.kwargs['boxes'],[green])
                self.assertEqual(sight.push.call_args.args[1]['yolo_boxes'],[{'surface_optical_z_mm':240.}])
                self.assertEqual(output[0][1],[green] if broken else [green,scene_box])
                self.assertEqual(output[0][4],[240.])
                self.assertEqual('识别出错' in output[0][2],broken)

from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from detachment import DetachmentTracker


def frame(drop=0, connected=False):
    image=np.full((360,640,3),120,np.uint8)
    cv2.line(image,(160,55),(255,73),(35,145,40),12)
    cv2.line(image,(220,64),(220,100+drop if connected else 100),(25,128,35),6)
    cv2.ellipse(image,(220,127+drop),(19,27),0,0,360,(26,135,36),-1)
    return image,[200,100+drop,240,155+drop],[190,103+drop,250,180+drop]


class Tests(unittest.TestCase):
    def tracker(self):
        image,fruit,_=frame()
        tracker=DetachmentTracker(image,fruit)
        tracker.start_pull(10.)
        return tracker

    def test_requires_separate_stalk_and_persistent_motion_with_the_jaw(self):
        tracker=self.tracker()
        for i,(t,drop) in enumerate([(10.1,46),(10.22,49)]):
            image,fruit,jaw=frame(drop)
            result=tracker.observe(image,t,[fruit],[jaw])
            self.assertEqual(result.status,'DETACHED' if i else 'UNKNOWN',result)
        self.assertEqual(tracker.observe(image,10.22,[fruit],[jaw]).status,'UNKNOWN')

    def test_continuous_green_stalk_occlusion_and_held_still_are_unknown(self):
        for attached,jaws,increment in [(True,True,3),(False,False,3),(False,True,0)]:
            tracker=self.tracker()
            for i,t in enumerate([10.1,10.23,10.34]):
                image,fruit,jaw=frame(46+i*increment,connected=attached)
                result=tracker.observe(image,t,[fruit],[jaw] if jaws else [])
                self.assertEqual(result.status,'UNKNOWN',result)

    def test_split_and_stale_exposures_cannot_join_a_window(self):
        tracker=self.tracker()
        for t,drop in [(10.01,28),(10.5,48)]:
            image,fruit,jaw=frame(drop)
            self.assertEqual(tracker.observe(image,t,[fruit],[jaw]).status,'UNKNOWN')
        image,fruit,jaw=frame(51)
        self.assertEqual(tracker.observe(image,10.65,[fruit,fruit],[jaw]).status,'UNKNOWN')

    def test_partial_fruit_is_recovered_from_pixels_but_empty_jaws_never_confirm(self):
        for fruit_visible in (True,False):
            tracker=self.tracker()
            for i,drop in enumerate((42,48,54)):
                image,_,jaw=frame(drop)
                if not fruit_visible:
                    image[136:242,195:246]=120
                cv2.rectangle(image,(217,100+drop),(222,161+drop),(231,232,235),-1)
                result=tracker.observe(image,10.1+.11*i,[],[jaw])
            self.assertEqual(result.status,'DETACHED' if fruit_visible else 'UNKNOWN',result)

    def test_bent_support_outside_straight_corridor_still_vetoes_release(self):
        tracker=self.tracker()
        for i,drop in enumerate((42,48,54)):
            image,fruit,jaw=frame(drop)
            path=np.array([(220,98),(239,104),(241,113+drop),(227,112+drop)],np.int32)
            cv2.polylines(image,[path],False,(25,128,35),3)
            self.assertEqual(tracker.observe(image,10.1+.11*i,[fruit],[jaw]).status,'UNKNOWN')

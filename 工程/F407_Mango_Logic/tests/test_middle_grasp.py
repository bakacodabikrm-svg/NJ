"""Measured intermediate heights and cooperative routing, with no socket or devices."""
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from pick_sight import FRONT_PITCH
from rdk_pick import FrontSight
from right_arm_scout import RightScout
from row_scout import Sighting, continuous_sighting, front_geometry, middle_lift_deg
from test_right_arm_scout import FakeLink
from x5_pick_link import RowMotion, RowReceipt


def point(x, height, surface):
    z=surface+20.
    down=(630-height-z*math.sin(FRONT_PITCH))/math.cos(FRONT_PITCH)
    return x,down,z


class RecordingLink(FakeLink):
    def frame_state_at(self,at,run):
        return dict(phase=self.phase,s_mm=self.s,yaw_deg=0.,pose_valid=True)

    def pick(self,run,token,mark,stroke,at,*,lift_deg=None):
        self.commands.append(('pick',run,token,mark,stroke,lift_deg))

    def clear_right(self,run,at):
        self.commands.append(('clear',run,at))
        return True


class MiddleGraspTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cal=FrontSight(Path(__file__).resolve().parents[3]/'rdk_x5_dev/yolo26',
                           '/dev/shm',None,Mock()).cal

    def test_continuous_geometry_and_old_bands(self):
        self.assertEqual(middle_lift_deg(420.4),5473)
        for height,mark in ((369,2),(394,2),(437,1),(462,1),(500,None)):
            p=point(127.,height,284.)
            old=Sighting((0,0,50,50),.9,p,284.,*front_geometry(p,284.))
            self.assertEqual(continuous_sighting(old),old)
            self.assertEqual(old.mark,mark)
        p=point(206.,420.4,292.)
        f=continuous_sighting(Sighting((),.9,p,292.,*front_geometry(p,292.)))
        self.assertEqual((f.mark,f.reason),(3,'out_of_reach'))
        self.assertAlmostEqual(f.stroke,202.92)
        p=point(206.,420.4,284.)
        f=continuous_sighting(Sighting((),.9,p,284.,*front_geometry(p,284.)))
        self.assertLess(f.stroke,200)
        self.assertEqual(f.reason,'unverified_grasp_window')

    def test_future_station_pick_requires_five_fresh_measured_frames_and_keeps_token(self):
        link=RecordingLink()
        clock=[5.]
        with tempfile.TemporaryDirectory() as folder:
            scout=RightScout(link,folder,clock=lambda:clock[0],calibration=self.cal)
            def advance(s,phase,token=0,quality=True):
                clock[0]+=.18
                link.phase,link.s=phase,s
                at=clock[0]-.02
                m=RowMotion(9,token,round(clock[0]*1000),s,55 if phase=='scout' else 0,
                            0,-1,phase,True,clock[0])
                scout.event(m)
                p=point(125+s-1050.,420.4,284.)
                u,v=self.cal.pixel(p)[0]
                box=[u-25,v-24,u+25,v+24]
                row=dict(status='observed' if quality else 'empty_depth',rgb_epoch=at,
                    targets=[dict(uv=(u,v),estimated_center_camera_mm=p,surface_optical_z_mm=284.)] if quality else [],
                    yolo_boxes=[dict(xyxy=box,score=.9)])
                scout.frame(True,row,None)
                scout.tick()
            for s in range(875,1040,12):
                advance(s,'scout')
                if scout.journal.pending:
                    break
            pending=scout.journal.pending
            self.assertTrue(pending)
            self.assertEqual(pending['mark'],3)
            token,stop=pending['token'],pending['stop']
            self.assertTrue(stop>s)
            for approach in range(s+12,stop,12):
                advance(approach,'approach',token)
            advance(stop,'approach',token)
            for _ in range(3):
                advance(stop,'station',token)
            advance(stop,'station',token,False)
            self.assertFalse(any(cmd[0]=='pick' for cmd in link.commands))
            for _ in range(5):
                advance(stop,'station',token)
            picks=[c for c in link.commands if c[0]=='pick']
            self.assertEqual(len(picks),1)
            self.assertEqual(picks[0][1:4],(9,token,3))
            self.assertEqual(picks[0][5],5473)
            self.assertLess(picks[0][4],200)
            scout.event(RowReceipt(9,token,'pick','empty',clock[0]))
            record=scout.journal.attempts[-1]
            self.assertEqual((record['wire_token'],record['result']),(token,'empty'))
            self.assertEqual(record['pick_observation']['depth_source'],'measured')

    def test_clear_requires_two_recent_valid_target_free_exposures(self):
        link=RecordingLink()
        clock=[2.]
        with tempfile.TemporaryDirectory() as folder:
            scout=RightScout(link,folder,clock=lambda:clock[0])
            def frame(phase='scout',valid=True,status='observed',quality=True,delta=.25,fruit=False):
                clock[0]+=delta
                m=RowMotion(9,0,1000,100,100,0,-1,phase,valid,clock[0])
                scout.event(m)
                row=dict(status=status,yolo_boxes=[dict(score=.9,xyxy=[20,30,80,90])] if fruit else [],
                         targets=[],rgb_epoch=clock[0]-.02,clear_view_quality=quality)
                scout.frame(True,row,None)
            frame();frame(status='empty_depth');frame()
            frame(quality=False);frame();frame(delta=1.);frame(valid=False);frame()
            self.assertEqual(link.commands,[])
            frame()
            self.assertEqual([c[0] for c in link.commands],['clear'])
            frame(fruit=True); frame(); frame()
            self.assertEqual([c[0] for c in link.commands],['clear','observe'])

import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
import front_pick as pick


def sample(q,rpm,mA):
    return pick.motor.State(q,rpm,mA,1,-3500.)


class EdgeGripTests(unittest.TestCase):
    def setUp(self):
        self.logs=[]
        self.bus=SimpleNamespace(node=1)
        self.cycle=pick.PickCycle(self.bus,threading.Event(),lambda stage,**kw:self.logs.append(stage))
        self.cycle.grip=sample(-29.,0,1500)
        self.enterContext(patch.object(pick.motor,'check_gripper_supply'))

    def playback(self,times,states):
        with patch.object(pick.time,'monotonic',side_effect=times),patch.object(self.cycle,'read',side_effect=states):
            return [self.cycle.verify_hold() for _ in states]

    def test_edge_reseats_with_changed_angle_and_full_load(self):
        self.cycle.grip=sample(-240,0,1500)
        states=[sample(-125,52,790),sample(-26.5,8,1480),sample(-26,1,1500),sample(-25.8,0,1500)]
        self.assertEqual(self.playback([10.,10.045,10.12,10.21],states),[False,False,True,True])
        self.assertEqual(self.logs.count('grip_reseated'),1)
        self.assertEqual(self.bus.node,1)

    def test_unloaded_motion_and_weak_endstop_do_not_confirm(self):
        for state in (sample(25,0,1200),sample(-30,100,1490),sample(-29,0,400)):
            self.cycle.hold_pending_since=self.cycle.hold_settled_sample=None
            with self.assertRaisesRegex(RuntimeError,'持续未稳定'):
                self.playback([10.,10.09,10.32],[sample(-29,50,600),state,state])

    def test_overcurrent_and_mechanical_range_still_stop_immediately(self):
        for state in (sample(-15,0,1801),sample(105,0,1500)):
            with self.assertRaisesRegex(RuntimeError,'超限'):
                self.playback([10.],[state])

    def test_normal_hold_has_no_dwell(self):
        self.assertEqual(self.playback([10.],[sample(-29,0,1498)]),[True])

    def test_previous_contact_with_restored_load_recovers(self):
        states=[sample(-29,40,770),sample(-28,3,1180),sample(-28.2,1,1100)]
        self.assertEqual(self.playback([10.,10.06,10.13],states),[False,False,True])

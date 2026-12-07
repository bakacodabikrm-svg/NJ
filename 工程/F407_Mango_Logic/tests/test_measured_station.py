"""Regression of station estimates from one empirically calibrated camera and live odometry."""
import math
from pathlib import Path
import sys
import unittest
from dataclasses import replace

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from row_scout import ObservedMotionInventory, Sighting, front_geometry, observed_view_rate, robust_view_fit
from pick_sight import FRONT_PITCH


def seen(s,rate,when=1000.):
    dx,dy,dz=rate
    d=s-when
    point=(156.8+dx*d,19.+dy*d,253.+dz*d)
    depth=233.+dz*d
    return Sighting((120,80,160,140),.9,point,depth,*front_geometry(point,depth))


class ObservedStopTests(unittest.TestCase):
    def test_robust_recursive_fit_keeps_the_track_after_a_single_spike(self):
        samples=[(s,100.-.8*s+(32 if s==32 else 0),30.,300.,290.)
                 for s in range(0,81,8)]
        rate, point, span=robust_view_fit(samples,speed_bounds=(.5,1.))
        self.assertAlmostEqual(rate[0],-.8,delta=.08)
        self.assertAlmostEqual(point[0],36.,delta=4.)
        self.assertEqual(span,80.)

    def test_two_unique_box_depth_holes_preserve_only_measured_history(self):
        inv=ObservedMotionInventory()
        positions=[900,912,924,936,948,960,972]
        for i,s in enumerate(positions):
            f=seen(s,(1,0,0))
            if i in (3,4):
                f=replace(f,point=None,surface=None,mark=None,stroke=None,reason='depth_pending')
            t,=inv.observe(True,1+i*.31,s,[f],direction=-1)
            if i in (3,4):
                self.assertEqual(len(inv.samples[t.id]),3)
                self.assertIsNone(t.stop)
                self.assertNotEqual(t.status,'candidate')
            if i==5:
                self.assertEqual(len(inv.samples[t.id]),4)
                self.assertNotEqual(t.status,'candidate')
        self.assertEqual(len(inv.targets),1)
        self.assertEqual((t.status,t.stop),('candidate',1000))

    def test_reacquisition_projects_from_last_3d_station_and_rejects_different_fruit(self):
        for shift,count in ((0,1),(65,2)):
            with self.subTest(shift=shift):
                inv=ObservedMotionInventory()
                rate=(1,0,0)
                for i,s in enumerate((880,898,916,934,952,970,988,1006)):
                    f=seen(s,rate)
                    if i in (5,6):
                        f=replace(f,point=None,surface=None,mark=None,stroke=None,reason='depth_pending')
                    if i==7:
                        f=replace(f,point=(f.point[0]+shift,*f.point[1:]))
                    t,=inv.observe(True,2+i*.30,s,[f],direction=-1)
                self.assertEqual(len(inv.targets),count)
                if shift:
                    self.assertNotEqual(t.status,'candidate')
                    self.assertEqual(len(inv.samples[t.id]),1)

    def test_long_or_ambiguous_depth_gap_requires_new_history(self):
        for gap in ('three_frames','two_boxes','late','too_far'):
            with self.subTest(gap=gap):
                inv=ObservedMotionInventory()
                for i,s in enumerate((924,932,940,948,956)):
                    t,=inv.observe(True,1+i*.1,s,[seen(s,(1,0,0))],direction=-1)
                for i in range({'three_frames':3,'too_far':2}.get(gap,1)):
                    at=1.6+i*.2 if gap!='late' else 2.7
                    s=964+i*8 if gap!='too_far' else 1016+i*60
                    f=replace(seen(s,(1,0,0)),point=None,surface=None,mark=None,stroke=None,reason='depth_pending')
                    boxes=[f,replace(f,box=(400,80,440,140))] if gap=='two_boxes' else [f]
                    inv.observe(True,at,s,boxes,direction=-1)
                current=inv.observe(True,at+.1,s+8,[seen(s+8,(1,0,0))],direction=-1)
                self.assertFalse(any(t.status=='candidate' for t in current))
                self.assertTrue(all(len(inv.samples.get(t.id,[]))<=1 for t in current))

    def test_native_camera_axes_and_both_firmware_directions(self):
        c,s=math.cos(FRONT_PITCH),math.sin(FRONT_PITCH)
        for rate in ((0.,-s,c),(0.,s,-c),(1.,0.,0.),(-1.,0.,0.),(.6,-.8*s,.8*c)):
            for direction in (-1,1):
                with self.subTest(rate=rate,route_direction=direction):
                    inv=ObservedMotionInventory()
                    for count,station in enumerate((944,952,960,968,976)):
                        t,=inv.observe(True,1.+count/10,station,[seen(station,rate)],direction=direction)
                    self.assertEqual(len(inv.targets),1)
                    self.assertEqual((t.status,t.stop),('candidate',1000))
                    for a,b in zip(t.view_rate,(*rate,rate[2])):
                        self.assertAlmostEqual(a,b)
                    t,=inv.observe(True,1.75,1000,[seen(1000,rate)],direction=direction)
                    self.assertTrue(t.aligned)
                    self.assertLessEqual(t.stroke,200.)

    def test_temporally_distinct_frames_with_no_relative_odometry_do_not_authorize(self):
        inv=ObservedMotionInventory()
        for i in range(25):
            t,=inv.observe(True,1.+i/12,1000,[seen(1000,(1,0,0))],direction=-1)
            self.assertIsNone(t.stop)
            self.assertNotEqual(t.status,'candidate')

    def test_old_frame_location_cannot_schedule_a_station_already_passed(self):
        inv=ObservedMotionInventory()
        for i,s in enumerate((944,952,960,968,976)):
            t,=inv.observe(True,i+1.,s,[seen(s,(1,0,0))],direction=-1,earliest_s=1012)
        self.assertIsNone(t.stop)

    def test_ambiguous_track_clears_motion_and_duplicate_frames_do_not_rebuild_it(self):
        inv=ObservedMotionInventory()
        for i,s in enumerate((944,952,960,968,976)):
            t,=inv.observe(True,1+i/10,s,[seen(s,(1,0,0))],direction=-1)
        self.assertEqual(t.status,'candidate')
        f=seen(980,(1,0,0))
        self.assertEqual(inv.observe(True,1.6,980,[f,f],direction=-1),[])
        self.assertIsNone(t.view_rate)
        for i in range(6):
            t,=inv.observe(True,1.7+i/10,980,[f],direction=-1)
        self.assertIsNone(t.stop)

    def test_inconsistent_depth_flat_slope_or_non_rigid_observations_do_not_fit(self):
        for samples in (
                [(s,124.,50.,300.,290.) for s in (0,8,16,24,32)],
                [(s,100+s,50.,300.,290+s) for s in (0,8,16,24,32)],
                [(s,100+s,50.,300.+(18. if s==8 else 0.),290.) for s in (0,8,16,24,32)]):
            self.assertIsNone(observed_view_rate(samples))

if __name__=='__main__':
    unittest.main()

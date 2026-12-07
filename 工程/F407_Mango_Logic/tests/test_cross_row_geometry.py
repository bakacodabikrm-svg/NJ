import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from row_scout import (FRONT_PITCH, Inventory, Sighting, capture_station,
                       front_geometry, grasp_error, required_stroke, route_location)


def high(surface, camera_x=156.8):
    optical=surface+20
    down=(630.-462.-optical*math.sin(FRONT_PITCH))/math.cos(FRONT_PITCH)
    point=(camera_x,down,optical)
    return Sighting((260,80,320,140),.9,point,surface,*front_geometry(point,surface),FRONT_PITCH)


class BodySideGeometry(unittest.TestCase):
    def test_constant_landmark_when_chassis_slides_towards_or_away_from_each_camera(self):
        for direction in (-1,1):
            for active, side_sign in ((True,1),(False,-1)):
                pitch=FRONT_PITCH if active else math.radians(17.)
                point=(135.,20.,300.)
                delta=40*side_sign*direction
                after=(point[0],point[1]+delta*math.sin(pitch),point[2]-delta*math.cos(pitch))
                p=route_location(point,pitch,active,direction,800.)
                q=route_location(after,pitch,active,direction,840.)
                self.assertLess(math.dist(p,q),1e-6)
                self.assertEqual(p[1],side_sign*point[0])
        self.assertIsNone(route_location((50,0,250),None,False,1,800))

    def test_shallower_or_deeper_station_with_fixed_fore_aft_coordinate(self):
        for direction,current in ((1,260.),(-1,210.)):
            seen=high(current)
            station=capture_station(seen,1000,direction,1000)
            self.assertAlmostEqual(station,1000+(current-233.)/(direction*math.cos(FRONT_PITCH)),delta=.51)
            self.assertIsNone(capture_station(high(current,205),1000,direction,1000))
        self.assertIsNone(capture_station(high(260.),2198,1,2198))
        self.assertIsNone(capture_station(high(260.),1000,-1,1000))

    def test_actual_stroke_and_future_station_stay_distinct(self):
        inv=Inventory()
        t,=inv.observe(True,1,700,[high(288.,144.8)],direction=1)
        t,=inv.observe(True,1.1,705,[high(288.-5*math.cos(FRONT_PITCH),144.8)],direction=1)
        self.assertEqual(t.status,'candidate')
        self.assertFalse(t.aligned)
        self.assertGreater(t.stroke,200)
        self.assertGreater(t.largest_overtravel_mm,0)
        at_stop=t.surface-(t.stop-t.last_s)*math.cos(FRONT_PITCH)
        self.assertLessEqual(required_stroke(1,at_stop),200)
        self.assertTrue(math.isfinite(grasp_error(1,at_stop,144.8)))
        away=Inventory()
        for i in range(3):
            t,=away.observe(True,1+i*.1,700,[high(288.,144.8)],direction=-1)
        self.assertEqual((t.status,t.stop),('unreachable',None))

    def test_side_fixed_unknown_right_pitch_and_known_fore_aft_miss(self):
        for direction in (-1,1):
            inv=Inventory()
            for i in range(3):
                t,=inv.observe(True,1+i*.1,890,[high(245.,205)],direction=direction)
            self.assertEqual((t.side,t.reason,t.status,t.stop),
                             ('left','outside_measured_grasp_plane','unreachable',None))
            seen=Sighting((100,100,180,180),.9,(20,50,265),250,None,None,None,'secondary_geometry_unknown')
            t,=inv.observe(False,1,890,[seen],direction=direction)
            self.assertEqual((t.side,t.location,t.stop,t.camera_point_mm),('right',None,None,seen.point))

    def test_one_observation_cannot_reuse_candidate_after_identity_ambiguity(self):
        inv=Inventory()
        for i in range(2):
            t,=inv.observe(True,1+i*.1,900,[high(250.)],direction=1)
        self.assertEqual(t.status,'candidate')
        inv.observe(True,1.2,900,[high(250.),high(250.,153.)],direction=1)
        self.assertEqual((t.status,t.stop,t.aligned,t.reason),('pending',None,False,'ambiguous_identity'))


if __name__=='__main__':
    unittest.main()

import math
from pathlib import Path
import sys
import unittest
from dataclasses import replace

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from depthless_scout import DepthlessScout, DepthlessTracks, yaw_rotation
from pick_sight import FRONT_PITCH
from row_scout import Sighting, front_geometry
from vision import Calibration


CAL=Calibration(np.array([[360.,0,320],[0,360,180],[0,0,1]]),np.eye(4),image_size=(640,360))


def fruit(s,h=462.,speed=1.,yaw=0.,real=False,shift=0.,z=None):
    z=(250. if h==462. else 320.) if z is None else z
    y=(630.-h-z*math.sin(FRONT_PITCH))/math.cos(FRONT_PITCH)
    xyz=yaw_rotation(-yaw)@np.array([25.+s*speed+shift,y,z])
    uv,_=CAL.pixel(xyz)
    depth=xyz[2]-15.
    width=(xyz[2]/depth-1.)*360./.42
    dx,dy=width*.5,width*.65
    box=(uv[0]-dx,uv[1]-dy,uv[0]+dx,uv[1]+dy)
    if real:
        return Sighting(box,.9,tuple(xyz),depth,*front_geometry(xyz,depth))
    return Sighting(box,.9,None,None,None,None,None,'depth_pending')


def feed(est,s,i,*,phase='scout',h=462.,speed=1.,yaw=0.,real=False,shift=0.,background=False,z=None):
    at=5.+i*.25
    m=np.eye(4)
    m[:3,:3]=yaw_rotation(yaw)
    m[0,3]=-s
    bg={'valid':True,'frame_s':at,'segment':1,'anchor_s':0,'anchor_from_camera':m.tolist()} if background else None
    return est.update(at,dict(s_mm=s,yaw_deg=yaw,phase=phase,pose_valid=True),
                      [fruit(s,h,speed,yaw,real,shift,z)],background=bg)


class DepthlessGeometryTests(unittest.TestCase):
    def test_moving_between_level_identity_survives_measurements_and_holes(self):
        tracker=DepthlessTracks(CAL)
        ids=[]
        for i,s in enumerate((0.,15.,30.,45.)):
            f=fruit(s,h=425.,real=i!=2)
            pose=dict(s_mm=s,yaw_deg=0.,phase='scout',pose_valid=True)
            est,gid,reason,_=tracker.update_many(5.+i*.25,pose,[f])[0]
            self.assertIsNone(est)
            self.assertIn(reason,('measured_height_outside_marks','waiting_for_new_measured_height'))
            ids.append(gid)
        self.assertIsNotNone(ids[0])
        self.assertEqual(len(set(ids)),1)

    def test_unique_height_with_motion_then_station_still_uses_new_box(self):
        for h,mark in ((462.,1),(369.,2)):
            with self.subTest(h=h):
                est=DepthlessScout(CAL)
                for i,s in enumerate((0,20,40,60,80)):
                    q=feed(est,s,i,h=h,yaw=.3*i)
                self.assertEqual((q.source,q.sighting.mark),('height_plane',mark))
                self.assertIsNone(q.measured_surface_mm)
                self.assertGreaterEqual(q.motion_span_mm,40)
                self.assertEqual(q.range_basis,'height_tolerance')
                self.assertLess(q.surface_min_mm,q.sighting.surface)
                self.assertGreater(q.surface_max_mm,q.sighting.surface)
                first=q.track_id
                at_stop=feed(est,84,5,phase='station',h=h,yaw=1.2)
                self.assertTrue(at_stop.station_confirmed)
                self.assertEqual(at_stop.track_id,first)
                self.assertFalse(q.station_confirmed)
                self.assertIsNone(feed(est,84,6,phase='station',h=h,shift=100.))
                self.assertNotEqual(est.track_id,first)

    def test_cannot_create_depth_from_stationary_frames_or_ambiguous_scale(self):
        for phase,speed,positions in (('station',1.,(0,0,0,0,0)),
                                      ('scout',1.,(0,0,0,0,0)),
                                      ('scout',1.15,(0,20,40,60,80))):
            est=DepthlessScout(CAL)
            for i,s in enumerate(positions):
                out=feed(est,s,i,h=369.,phase=phase,speed=speed)
                self.assertIsNone(out)

    def test_history_is_not_relabelled_as_measured_and_unknown_real_height_vetoes(self):
        est=DepthlessScout(CAL)
        q=feed(est,0,0,real=True)
        self.assertEqual((q.source,q.measured_surface_mm),('measured',235.))
        q=feed(est,10,1)
        self.assertEqual((q.source,q.range_basis,q.measured_at),('track_history','recent_measured_anchor',5.))
        self.assertAlmostEqual(q.sighting.surface,235.)
        self.assertIsNone(q.motion_rate)
        for i,s in enumerate((24,40,60,80),2):
            feed(est,s,i)
        self.assertIsNotNone(est.fit)
        bad=fruit(82,h=415.,real=True)
        self.assertIsNone(bad.mark)
        self.assertIsNone(est.update(7.,dict(phase='station',s_mm=82,yaw_deg=0.,pose_valid=True),[bad]))
        self.assertIsNone(est.fit)
        self.assertEqual(est.reason,'measured_geometry_conflict')

    def test_contradictory_real_depth_is_never_replaced_by_the_locked_estimate(self):
        est=DepthlessScout(CAL)
        for i,s in enumerate((0,20,40,60,80)):
            q=feed(est,s,i)
        original=q.track_id
        contradiction=fruit(82,h=369.,real=True)
        q=est.update(6.4,dict(phase='station',s_mm=82,yaw_deg=0.,pose_valid=True),[contradiction])
        self.assertEqual(q.source,'measured')
        self.assertEqual(q.sighting,contradiction)
        self.assertEqual(q.sighting.mark,2)
        self.assertNotEqual(q.track_id,original)
        self.assertFalse(q.station_confirmed)

    def test_trimmed_archive_windows_with_depth_hidden(self):
        # AY4J53100HG Nov 28 21:54, three consecutive boxes, encoder distances
        # interpolated between available route records. No exposure yaw was archived.
        k=np.array([[359.6047058,0,321.129364],[0,359.6047058,181.5965576],[0,0,1.]])
        d=np.array([-.01572965086,.002843407914,-.0001456506288,-.0004066057154,0,0,0,0])
        est=DepthlessScout(Calibration(k,np.eye(4),d,(640,360)))
        for s,at,box in ((840.48,8.787,(418,161,482,247)),
                         (876.60,9.146,(486,161,555,245)),
                         (911.31,9.491,(526,159,600,246))):
            f=Sighting(box,.9,None,None,None,None,None,'depth_pending')
            q=est.update(at,dict(s_mm=s,yaw_deg=0.,phase='scout',pose_valid=True),[f])
        self.assertEqual((q.source,q.sighting.mark),('height_plane',1))
        self.assertAlmostEqual(q.sighting.surface,248.8,places=1)
        self.assertLessEqual(q.surface_min_mm,244.)  # held-out measured surface
        self.assertGreaterEqual(q.surface_max_mm,244.)
        self.assertIsNone(q.measured_surface_mm)
        self.assertFalse(q.station_confirmed)

    def test_independent_background_intersection_and_static_conflict(self):
        width=[]
        for bg in (False,True):
            est=DepthlessScout(CAL)
            for i,s in enumerate((0,20,40,60,80)):
                q=feed(est,s,i,background=bg)
            width.append(q.surface_max_mm-q.surface_min_mm)
            self.assertEqual(q.range_basis,'background_triangulation' if bg else 'height_tolerance')
            self.assertLessEqual(q.surface_min_mm,235.)
            self.assertGreaterEqual(q.surface_max_mm,235.)
        self.assertLess(width[1],width[0])
        est=DepthlessScout(CAL)
        for i,s in enumerate((0,20,40,60,80)):
            # The measured camera translation is opposite to that implied by this fruit.
            m=np.eye(4); m[0,3]=s; at=5.+i*.25
            q=est.update(at,dict(phase='scout',s_mm=s,yaw_deg=0.,pose_valid=True),
                         [fruit(s)],background={'valid':True,'frame_s':at,'segment':2,'anchor_s':5.,
                                                'anchor_from_camera':m.tolist()})
            self.assertIsNone(q)

    def test_ambiguous_boxes_and_lost_pose_release_identity(self):
        est=DepthlessScout(CAL); pose=dict(s_mm=0.,yaw_deg=0.,phase='scout',pose_valid=True)
        self.assertIsNone(est.update(1.,pose,[fruit(0)])); first=est.track_id
        self.assertIsNone(est.update(1.1,pose,[fruit(0),fruit(1)])); self.assertIsNone(est.track_id)
        est.update(1.2,pose,[fruit(0)]); self.assertNotEqual(first,est.track_id)
        self.assertIsNone(est.update(1.3,{**pose,'pose_valid':False},[fruit(0)]))
        self.assertIsNone(est.track_id)


class DepthlessMultiFruitTests(unittest.TestCase):
    def setUp(self):
        self.tracks=DepthlessTracks(CAL)
        self.pose=dict(s_mm=0.,yaw_deg=0.,phase='scout',pose_valid=True)

    def at(self,t,s,items,**changes):
        return self.tracks.update_many(t,{**self.pose,'s_mm':s,**changes},items)

    def test_station_lock_survives_new_distant_fruit_and_order_change(self):
        for i,s in enumerate((0,20,40,60,80)):
            a,=self.at(1.+i*.2,s,[fruit(s)])
        est,first,_,_=a
        self.assertEqual((est.source,est.track_id),('height_plane',first))
        second,a=self.at(2.1,84,[fruit(84,shift=-145),fruit(84)],phase='station')
        self.assertTrue(a[0].station_confirmed)
        self.assertEqual((a[1],a[0].track_id,a[3]['track_id']),(first,first,first))
        self.assertIsNone(second[0])
        self.assertNotEqual(second[1],first)
        a,new=self.at(2.3,84,[fruit(84),fruit(84,shift=-145)],phase='station')
        self.assertEqual((a[1],new[1]),(first,second[1]))
        self.assertIsNone(new[0])

    def test_two_visible_levels_each_get_their_own_motion_scale(self):
        ids=None
        for i,s in enumerate((0,20,40,60,80)):
            fruits=[fruit(s,shift=-80),fruit(s,h=369.,shift=65)]
            out=self.at(1.+i*.2,s,fruits if i%2==0 else fruits[::-1])
            a,b=out if i%2==0 else out[::-1]
            if ids is None:
                ids=(a[1],b[1])
            self.assertEqual((a[1],b[1]),ids)
            self.assertNotEqual(a[1],b[1])
        self.assertEqual((a[0].sighting.mark,b[0].sighting.mark),(1,2))
        self.assertGreaterEqual(a[0].motion_span_mm,40.)
        self.assertGreaterEqual(b[0].motion_span_mm,40.)

    def test_overlapping_or_ambiguous_pair_cannot_exchange_ids(self):
        def boxes(centres):
            return [replace(fruit(0),box=(x-12,135,x+12,165)) for x in centres]
        old=self.at(1.,0,boxes((130,184,425)))
        # Two clearly separated detections now fall inside both prediction gates.
        uncertain=self.at(1.2,25,boxes((143,171,424)))
        self.assertEqual([(u[1],u[2]) for u in uncertain[:2]],[(None,'ambiguous_identity')]*2)
        self.assertEqual(uncertain[2][1],old[2][1])
        next_ids=[u[1] for u in self.at(1.4,28,boxes((135,183,425)))]
        self.assertTrue(set(next_ids[:2]).isdisjoint(x[1] for x in old))
        touching=self.at(1.6,35,boxes((150,169,425)))
        self.assertEqual([u[1] for u in touching],[None,None,old[2][1]])

    def test_old_frame_rejected_and_visibility_or_pose_loss_retires_all_ids(self):
        a,b=self.at(1.,0,[fruit(0),fruit(0,shift=-140)])
        stale=self.at(1.,0,[fruit(0)])
        self.assertEqual((stale[0][1],stale[0][2]),(None,'old_frame'))
        x,y=self.at(1.2,5,[fruit(5),fruit(5,shift=-140)])
        self.assertEqual((x[1],y[1]),(a[1],b[1]))
        self.assertEqual(self.at(1.3,5,[]),[])
        c,=self.at(1.4,5,[fruit(5)])
        self.assertGreater(c[1],max(a[1],b[1]))
        lost,=self.at(1.5,5,[fruit(5)],pose_valid=False)
        self.assertIsNone(lost[1])
        d,=self.at(1.6,5,[fruit(5)])
        self.assertGreater(d[1],c[1])

    def test_conflicting_measurement_only_retires_the_affected_fruit(self):
        for i,s in enumerate((0,20,40,60,80)):
            a,b=self.at(1.+i*.2,s,[fruit(s),fruit(s,shift=-140)])
        changed=replace(fruit(82),point=(40.,20.,300.),surface=290.,mark=None)
        bad,good=self.at(2.1,82,[changed,fruit(82,shift=-140)],phase='station')
        self.assertEqual((bad[0],bad[1],bad[2]),(None,None,'measured_geometry_conflict'))
        self.assertEqual((good[0].station_confirmed,good[1]),(True,b[1]))
        fresh,good=self.at(2.3,82,[fruit(82),fruit(82,shift=-140)],phase='station')
        self.assertIsNone(fresh[0])
        self.assertNotEqual(a[1],fresh[1])


if __name__=='__main__':
    unittest.main()

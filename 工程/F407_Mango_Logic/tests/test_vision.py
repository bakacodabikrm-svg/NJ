import json
from pathlib import Path
import struct
import sys
import tempfile
import time
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "x5"))
from vision import (Calibration, Frame, JobVision, SharedCamera, Tuning,
                    find_targets, grip_visible, load_shared_calibration,pick_path_clear)
from mango_detector import Detection, height_from_camera
from observe_pc import reference_heights


CAL = Calibration([[400,0,90],[0,400,85],[0,0,1]],
                  [[1,0,0,0],[0,0,1,0],[0,-1,0,150],[0,0,0,1]])
PADS = ((94,100,60),(128,255,255))


def fruit(frame, uv, color=(30,165,55), depth=400):
    cv2.ellipse(frame.bgr,uv,(13,19),0,0,360,color,-1)
    cv2.ellipse(frame.depth_mm,uv,(13,19),0,0,360,depth,-1)


def scene(ts=1., *, down=0, pads=True, support_down=0, dropped=False):
    rgb = np.full((180,190,3),95,np.uint8)
    depth = np.full(rgb.shape[:2],850,np.uint16)
    f = Frame(rgb,depth,ts)
    cv2.line(rgb,(90,48+support_down),(90,65+support_down),(42,52,44),3)
    cv2.line(depth,(90,48+support_down),(90,65+support_down),400,3)
    if not dropped:
        fruit(f,(90,85+down))
    if pads:
        for x in (76,104):
            cv2.circle(rgb,(x,85+down),3,(220,65,35),-1)
            cv2.circle(depth,(x,85+down),3,403,-1)
    return f


class VisionTests(unittest.TestCase):
    def test_joint_approach_checks_other_heights_and_taught_mark(self):
        f = scene(pads=False)
        target, = find_targets(f,CAL,1.)
        claw=(0,285,110)
        def approach(tuning, obstacle=False):
            job=JobVision(CAL,PADS,tuning)
            for ts in (1.,1.04):
                frame=scene(ts,pads=False)
                if obstacle:
                    cv2.circle(frame.depth_mm,(108,151),2,292,-1)
                status,obj=job.inspect('APPROACH',12,target.xyz_mm,frame,ts,claw)
            return status,obj
        tuning=Tuning(fruit_mark_z_mm=(215,150),capture_center_tolerance_mm=(8,8,8))
        status,obj=approach(tuning)
        self.assertEqual((status,obj.fruit_mark,obj.grasp_z_mm),('TARGET',2,150))
        self.assertEqual(approach(tuning,True),('UNKNOWN',None))
        cv2.circle(f.depth_mm,(108,151),2,292,-1)
        self.assertTrue(pick_path_clear(f,CAL,target,(0,285,150),tuning))
        self.assertEqual(approach(Tuning()),('UNKNOWN',None))

    def test_continuous_height_uses_observed_fruit_centre(self):
        tuning=Tuning(continuous_height=True,capture_center_tolerance_mm=(8,8,8))
        job=JobVision(CAL,PADS,tuning)
        point=find_targets(scene(pads=False),CAL,1.)[0].xyz_mm
        claw=(0,285,110)
        for ts in (1.,1.04):
            status, obj=job.inspect('APPROACH',12,point,scene(ts,pads=False),ts,claw)
        self.assertEqual((status,obj.fruit_mark),('TARGET',0))
        self.assertAlmostEqual(obj.grasp_z_mm,point[2])
        for ts in (1.08,1.12):
            status,_=job.inspect('AT_FRUIT',12,point,scene(ts,pads=False),ts,point+[0,0,15])
        self.assertEqual(status,'UNKNOWN')
        for ts in (1.16,1.20):
            status,_=job.inspect('AT_FRUIT',12,point,scene(ts,pads=False),ts,point)
        self.assertEqual(status,'IN_JAW')

    def test_height_demonstration_needs_distinct_depth_frames_and_same_camera(self):
        with tempfile.TemporaryDirectory() as tmp:
            paths = [Path(tmp)/'high.json', Path(tmp)/'low.json']
            def write(path, heights, depth_ids, serial='camera1'):
                frames = [dict(status='observed', depth_frame=i, yolo_boxes=[{}],
                               targets=[dict(yolo_score=.8, estimated_height_mm=z)])
                          for i,z in zip(depth_ids,heights)]
                path.write_text(json.dumps(dict(serial=serial, coordinate_frame='camera_right_down_forward_mm',
                                                frames=frames)), encoding='utf8')
            write(paths[0], [400,401,399], [1,2,3])
            write(paths[1], [300,299,301], [1,2,3])
            self.assertEqual(reference_heights(paths,'camera1',8), [400,300])
            write(paths[0], [400,401,399], [1,1,1])
            with self.assertRaisesRegex(ValueError, 'stationary'):
                reference_heights(paths,'camera1',8)
            write(paths[0], [400,401,399], [1,2,3], 'camera2')
            with self.assertRaisesRegex(ValueError, 'camera mismatch'):
                reference_heights(paths,'camera1',8)

    def test_model_match_requires_unique_same_frame_depth_target(self):
        f = scene(pads=False)
        box = Detection((75,64,105,106), .91)
        for boxes in [(), (Detection((0,0,28,40), .98),), (box, box)]:
            f.mango_boxes = boxes
            self.assertEqual(find_targets(f, CAL, 1., check_clearance=False), [])
        f.mango_boxes = (box,)
        t, = find_targets(f, CAL, 1., check_clearance=False)
        self.assertEqual(t.detector_score, .91)
        f.depth_mm[:] = 0
        self.assertEqual(find_targets(f, CAL, 1., check_clearance=False), [])

    def test_surface_rejects_mixed_depth_and_missing_core(self):
        f = scene(pads=False)
        b = Detection((76,65,104,105), .85)
        def read():
            return b.surface_range(f.bgr, f.depth_mm, CAL, Tuning())
        self.assertEqual(read()['surface_optical_z_mm'], 400)
        f.depth_mm[:,90:] = 800
        self.assertEqual(read()['range_status'], 'mixed_depth')
        f.depth_mm[:] = 0
        self.assertEqual(read()['range_status'], 'insufficient_support')

    def test_marker_uses_height_and_rejects_overlap_and_out_of_range(self):
        xyz = (0, 0, 400)
        h = height_from_camera(xyz)['estimated_height_mm']
        self.assertAlmostEqual(h, 400.6, places=1)
        self.assertIsNone(height_from_camera(xyz)['fruit_mark'])
        self.assertEqual(height_from_camera(xyz, (h, h-100), 10)['fruit_mark'], 1)
        self.assertEqual(height_from_camera(xyz, (h+100, h), 10)['fruit_mark'], 2)
        self.assertEqual(height_from_camera(xyz, (h+5, h-5), 10)['mark_status'], 'ambiguous')
        self.assertEqual(height_from_camera(xyz, (h+100, h+80), 10)['mark_status'], 'outside_marks')

    def test_close_range_separates_a_fruit_only_with_complete_near_depth(self):
        rgb = np.full((180, 190, 3), 95, np.uint8)
        green = (30, 165, 55)
        cv2.line(rgb, (0, 42), (130, 42), green, 21)
        cv2.line(rgb, (90, 42), (90, 92), green, 7)
        cv2.ellipse(rgb, (90, 109), (22, 29), 0, 0, 360, green, -1)
        depth = np.full(rgb.shape[:2], 280, np.uint16)
        f = Frame(rgb, depth, 1.)
        near = Tuning(close_range=True)
        self.assertEqual(find_targets(f, CAL, 1., check_clearance=False), [])
        target, = find_targets(f, CAL, 1., near, check_clearance=False)
        self.assertLess(np.linalg.norm(np.array(target.uv) - (90, 109)), 2.)
        self.assertEqual(target.surface_z_mm, 280.)
        shaded = rgb.copy()
        green_pixels = (rgb == green).all(axis=2)
        shaded[green_pixels] = (7, 30, 11)
        self.assertEqual(find_targets(Frame(shaded, depth, 1.), CAL, 1., near,
                                      check_clearance=False), [])
        shaded[:, :96] = rgb[:, :96]  # One half of the fruit is well lit.
        lit_target, = find_targets(Frame(shaded, depth, 1.), CAL, 1., near, check_clearance=False)
        self.assertLess(np.linalg.norm(np.array(lit_target.uv) - target.uv), 1.)
        for invalid_depth in (0, 800):
            self.assertEqual(find_targets(Frame(rgb, np.full_like(depth, invalid_depth), 1.),
                                          CAL, 1., near, check_clearance=False), [])
        cropped = rgb.copy()
        cropped[126:] = 0  # Native image cropped through fruit; lower black padding remains.
        self.assertEqual(find_targets(Frame(cropped, depth, 1.), CAL, 1., near,
                                      check_clearance=False), [])

    def test_same_green_rear_branch_keeps_the_fruit_centre_and_mask(self):
        base, = find_targets(scene(pads=False), CAL, 1.04)
        for span in (10, 20, 35, 55, 90):  # at 90 the branch exits the image
            with self.subTest(span=span):
                f = scene(pads=False)
                cv2.line(f.bgr, (102,85), (102+span,85), (30,165,55), 7)
                cv2.line(f.depth_mm, (102,85), (102+span,85), 475, 7)
                if span == 55:
                    rng = np.random.default_rng(42)
                    valid = np.isin(f.depth_mm,(400,475))
                    f.depth_mm[valid] = f.depth_mm[valid].astype(int) + rng.integers(-2,3,size=valid.sum())
                    # Interior D2C pinholes; preserve the measured outline.
                    yy,xx = np.indices(f.depth_mm.shape)
                    holes = ((xx-90)**2+(yy-85)**2 < 10**2) & (rng.random(valid.shape) < .04)
                    f.depth_mm[holes] = 0
                obj, = find_targets(f, CAL, 1.04)
                self.assertLess(np.linalg.norm(obj.xyz_mm-base.xyz_mm), 1.)
                self.assertAlmostEqual(obj.short_mm, base.short_mm, delta=1.)
                self.assertLess(cv2.pointPolygonTest(obj.contour,(float(102+span),85.),False), 0)

    def test_touching_targets_and_unresolved_or_foreground_branches_are_not_split(self):
        for depth in (0, 350, 400):
            with self.subTest(depth=depth):
                f=scene(pads=False)
                cv2.line(f.bgr, (102,85), (132,85), (30,165,55), 7)
                cv2.line(f.depth_mm, (102,85), (132,85), depth, 7)
                self.assertEqual(find_targets(f,CAL,1.04), [])
        f = scene(pads=False)
        fruit(f, (114,85), depth=475)
        self.assertEqual(find_targets(f,CAL,1.04), [])
        # A cropped fruit still has no measured complete silhouette.
        cropped = Frame(f.bgr[:,82:102],f.depth_mm[:,82:102],f.captured_s)
        self.assertEqual(find_targets(cropped,CAL,1.04), [])

    def test_visible_fingertip_notch_preserves_observed_fruit(self):
        for at in ((100,80), (99,80), (100,86)):
            with self.subTest(at=at):
                f=scene(pads=False)
                cv2.circle(f.bgr, at, 6, (220,65,35), -1)
                cv2.circle(f.depth_mm, at, 6, 395, -1)
                obj, = find_targets(f,CAL,1.04,check_clearance=False)
                self.assertLess(np.linalg.norm(np.array(obj.uv)-(90,85)), 3.)
                self.assertLess(cv2.pointPolygonTest(obj.contour, at, False), 0)

    def test_green_round_object_filtered_by_metric_size_shape_and_registered_depth(self):
        f = scene(pads=False)
        fruit(f,(150,124),(10,220,244))
        cv2.line(f.bgr,(5,125),(65,119),(30,165,55),5)
        cv2.line(f.depth_mm,(5,125),(65,119),400,5)
        t, = find_targets(f,CAL,1.04)
        self.assertTrue(t.clear)
        np.testing.assert_allclose(t.xyz_mm,[0,411,150],atol=3)
        self.assertGreater(t.confidence,.9)
        self.assertEqual(find_targets(f,CAL,1.3),[])
        f.depth_mm[60:108,72:109] = 0
        self.assertEqual(find_targets(f,CAL,1.05),[])

    def test_nearby_yellow_and_unseen_path_veto(self):
        f = scene(pads=False)
        fruit(f,(113,85),(10,220,244),392)
        t, = find_targets(f,CAL,1.04)
        self.assertFalse(t.clear)
        f = scene(pads=False)
        f.depth_mm[65:104,58:71] = 0
        t, = find_targets(f,CAL,1.04)
        self.assertFalse(t.clear)

    def test_opposing_pads_and_depth(self):
        f = scene()
        t, = find_targets(f,CAL,1.04,check_clearance=False)
        self.assertTrue(grip_visible(f,CAL,t,t.xyz_mm,PADS))
        f.depth_mm[82:89,100:109] = 0
        self.assertFalse(grip_visible(f,CAL,t,t.xyz_mm,PADS))

    def test_entire_pick_sweep_and_loaded_return(self):
        stow=(0,245,150)
        f=scene(pads=False)
        obj,=find_targets(f,CAL,1.)
        self.assertTrue(pick_path_clear(f,CAL,obj,stow,Tuning()))
        for uv,depth in (((124,85),253),((95,137),254),((95,137),0)):
            f=scene(pads=False)
            cv2.circle(f.depth_mm,uv,4,depth,-1)
            obj,=find_targets(f,CAL,1.)
            self.assertTrue(obj.clear)
            self.assertFalse(pick_path_clear(f,CAL,obj,stow,Tuning()))

    def test_recheck_selects_early_or_bottom_return_on_either_side(self):
        # Same fixture seen by opposite-facing cameras. The high obstruction
        # at (60,66) clips the loaded 12 mm return but clears the 18 mm return.
        right = Calibration(CAL.K,np.diag([-1.,-1.,1.,1.]) @ CAL.body_from_camera)
        for cal,stow in ((CAL,(8,245,150)),(right,(-8,-245,150))):
            for obstacle,expected in ((None,'TARGET'),((60,66,231),'TARGET_AT_BOTTOM'),
                                      ((95,137,254),'UNKNOWN')):
                with self.subTest(stow=stow,obstacle=obstacle):
                    job = JobVision(cal,PADS)
                    for ts in (1.,1.04):
                        f = scene(ts,pads=False)
                        if obstacle is not None:
                            u,v,depth = obstacle
                            cv2.circle(f.depth_mm,(u,v),4,depth,-1)
                        target, = find_targets(f,cal,ts)
                        result,matched = job.inspect('RECHECK',1,target.xyz_mm,f,ts,stow)
                    self.assertEqual(result,expected)
                    self.assertEqual(matched is None,expected=='UNKNOWN')

    def test_proven_still_attached_and_three_visible_open_fingers(self):
        def opened(ts,missing=False,joined=True):
            f=scene(ts,pads=False)
            if not joined:
                f.depth_mm[64:67,86:95]=850
            positions=[(65,85),(115,85),(90,116)]
            for uv in (positions[:-1] if missing else positions):
                cv2.circle(f.bgr,uv,3,(220,65,35),-1)
                cv2.circle(f.depth_mm,uv,3,403,-1)
            return f
        for missing,joined,expected in ((False,True,'RELEASED'),(True,True,'UNKNOWN'),
                                       (False,False,'UNKNOWN')):
            job,ref=self.enrol()
            job.stow_y=300
            for ts in (1.08,1.12,1.16):
                status,_=job.inspect('DETACH',1,ref.xyz_mm,scene(ts),ts,ref.xyz_mm+[0,0,-20])
            self.assertEqual(status,'ATTACHED')
            for ts in (1.20,1.24,1.28):
                status,_=job.inspect('RELEASE',1,ref.xyz_mm,opened(ts,missing,joined),ts,ref.xyz_mm)
            self.assertEqual(status,expected)
        job,ref=self.enrol()
        for ts in (1.08,1.12,1.16):
            status,_=job.inspect('DETACH',1,ref.xyz_mm,opened(ts,joined=False),ts,
                                  ref.xyz_mm+[0,0,-20])
        self.assertEqual(status,'UNKNOWN')

    def enrol(self):
        job = JobVision(CAL,PADS)
        ref, = find_targets(scene(),CAL,1.,check_clearance=False)
        for ts in (1.00,1.04):
            status, _ = job.inspect('GRIP',1,ref.xyz_mm,scene(ts),ts,ref.xyz_mm)
        self.assertEqual(status,'GRIPPED')
        return job,ref

    def test_detached_requires_stationary_tree_gap_and_retained_fruit(self):
        job,ref = self.enrol()
        for ts in (1.08,1.12,1.16,1.20):
            status,_ = job.inspect('DETACH',1,ref.xyz_mm,scene(ts,down=20),ts,
                                   ref.xyz_mm+[0,0,-20])
        self.assertEqual(status,'DETACHED')
        for kwargs in (dict(pads=False),dict(dropped=True),dict(support_down=20)):
            job,ref = self.enrol()
            for ts in (1.08,1.12,1.16,1.20):
                status,_ = job.inspect('DETACH',1,ref.xyz_mm,scene(ts,down=20,**kwargs),
                                       ts,ref.xyz_mm+[0,0,-20])
            self.assertEqual(status,'UNKNOWN',kwargs)
        job,ref = self.enrol()
        for ts in (1.08,1.12,1.16):
            status,_ = job.inspect('DETACH',1,ref.xyz_mm,scene(ts),ts,ref.xyz_mm+[0,0,-20])
        self.assertEqual(status,'ATTACHED')

    def test_detach_tracks_fruit_relative_to_descending_claw(self):
        # The two pad marks follow encoder Z independently of the visible fruit.
        for motion,expected in (('together','DETACHED'),('sliding','UNKNOWN'),('occluded','UNKNOWN')):
            with self.subTest(motion=motion):
                job,ref = self.enrol()
                for i,drop in enumerate((11,13,15,17)):
                    ts = 1.08 + .04*i
                    fruit_drop = drop+2*i if motion=='sliding' else drop
                    f = scene(ts,down=fruit_drop,pads=False)
                    if motion!='occluded' or i!=2:
                        for u in (76,104):
                            cv2.circle(f.bgr,(u,85+drop),3,(220,65,35),-1)
                            cv2.circle(f.depth_mm,(u,85+drop),3,403,-1)
                    result,_ = job.inspect('DETACH',1,ref.xyz_mm,f,ts,ref.xyz_mm+[0,0,-drop])
                    self.assertEqual(result,expected if i==3 else 'UNKNOWN')

    def test_new_frame_stability_and_stopped_recheck(self):
        job = JobVision(CAL,PADS)
        f = scene(pads=False)
        self.assertEqual(job.inspect('SCOUT',0,None,f,1.)[0],'UNKNOWN')
        self.assertEqual(job.inspect('SCOUT',0,None,f,1.01)[0],'UNKNOWN')
        status,t = job.inspect('SCOUT',0,None,scene(1.04,pads=False),1.04)
        self.assertEqual(status,'TARGET')
        self.assertEqual(job.inspect('RECHECK',1,t.xyz_mm+100,scene(1.08),1.08)[0],'UNKNOWN')
        for ts in (1.12,1.16):
            status,_ = job.inspect('RECHECK',1,t.xyz_mm,scene(ts,pads=False),ts,(0,300,150))
        self.assertEqual(status,'TARGET')

    def test_scout_tracks_motion_through_poll_gaps_and_rejects_ambiguous_neighbours(self):
        def scout_frame(t, xs):
            f = Frame(np.full((190,225,3),90,np.uint8),np.full((190,225),850,np.uint16),t)
            for x in xs:
                fruit(f,(x,85))
            return f
        for direction,centres in ((1,(133,124,82)),(-1,(65,74,116))):
            job=JobVision(CAL,PADS)
            for expected,t,x in zip(('UNKNOWN','TARGET','TARGET'),(1.,1.033,1.183),centres):
                op,_=job.inspect('SCOUT',0,(direction,0,180),scout_frame(t,[x]),t)
                self.assertEqual(op,expected)
            # After reversing the signed estimate the same instance must earn stability again.
            op,_=job.inspect('SCOUT',0,(-direction,0,180),scout_frame(1.217,[centres[-1]]),1.217)
            self.assertEqual(op,'UNKNOWN')
        job=JobVision(CAL,PADS)
        job.inspect('SCOUT',0,(1,0,200),scout_frame(1.,[135]),1.)
        op,_=job.inspect('SCOUT',0,(1,0,200),scout_frame(1.20,[127,87]),1.20)
        self.assertEqual(op,'UNKNOWN')

    def test_existing_shared_format_and_serial_calibration(self):
        with tempfile.TemporaryDirectory() as td:
            d = Path(td)
            serial='DCW-UNIT-013'
            factory = dict(serial=serial,rgb_intrinsic=dict(fx=310,fy=310,cx=159,cy=119,
                           width=320,height=240),rgb_distortion=[0]*8)
            (d/('calibration_'+serial+'.json')).write_text(json.dumps(factory))
            mount = d/'mounts.json'
            mount.write_text(json.dumps({serial:dict(body_from_camera=CAL.body_from_camera.tolist())}))
            cal = load_shared_calibration(serial,d,mount)
            self.assertEqual(cal.K[0,0],310)
            dims=(320,240)
            (d/'mango_yolo26_rgb5.bin').write_bytes(struct.pack('<QdII',1,1.,*dims)+bytes(320*240*3))
            def depth(ts):
                (d/'mango_yolo26_depth5.bin').write_bytes(struct.pack('<QdIIf',2,ts,*dims,1.)+
                                            np.full((240,320),450,dtype='<u2').tobytes())
            live=d/'rgbd_status.json'
            def publish(depth_serial):
                rows=[dict(type=t,stream_index=5,serial=s,width=320,height=240,live=True)
                      for t,s in (('rgb',serial),('depth',depth_serial))]
                live.write_text(json.dumps(dict(timestamp=time.time(),streams=rows)))
            camera = SharedCamera(5,d,serial=serial,size=cal.image_size,map_path=live)
            publish(serial)
            depth(.87)
            self.assertIsNone(camera.read(1.02))
            depth(.99)
            publish('OTHER-UNIT')
            self.assertIsNone(camera.read(1.02))
            publish(serial)
            pair = camera.read(1.02)
            self.assertEqual((pair.captured_s,pair.depth_mm[1,2]),(.99,450))
            self.assertEqual(pair.rgb_captured_s,1.)
            self.assertIsNone(camera.read(1.02))


if __name__=='__main__':
    unittest.main()

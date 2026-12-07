"""PC camera-to-axis projection and exact F407 console envelope, without hardware."""
from copy import deepcopy
import json
from pathlib import Path
import os
import subprocess
import tempfile
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
import pc_pick as pc
import pick_sight
from arm_geometry import jaw_reach_mm
import wire


def scene(arm):
    sign=1 if arm==3 else -1
    # Camera +Z points along the extension axis and camera +Y points down.
    cfg=dict(serial='test',extend_id=arm,outward_body_y_sign=sign,arm_plane_x_mm=30,
             retracted_jaw_y_mm=sign*100,fruit_mark_z_mm=[450,350],
             capture_center_tolerance_mm=[12,12,10],body_from_camera=[
                 [sign,0,0,30],[0,0,sign,sign*40],[0,-1,0,500],[0,0,0,1]])
    frames=[]
    for i in range(2):
        targets=[dict(estimated_center_camera_mm=[1,50,183.4],surface_optical_z_mm=161,yolo_score=.9),
                 dict(estimated_center_camera_mm=[1,150,201.2],surface_optical_z_mm=177,yolo_score=.95)]
        frames.append(dict(status='observed',rgb_epoch=100+i*.1,depth_frame=i,targets=targets))
    return cfg,dict(serial='test',coordinate_frame='camera_right_down_forward_mm',frames=frames)


class PcPickTest(unittest.TestCase):
    def test_rear_camera_does_not_become_front_target_by_explicit_or_default_id(self):
        cfg,report=scene(3)
        cfg['serial']=report['serial']='AY44C3300NN'
        with self.assertRaisesRegex(ValueError,'AY44C3300NN'):
            pc.analyze(report,cfg)
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'target.json'
            for arm in ({},{'extend_id':3}):
                for key in ('serial','camera_serial','source_serial','source_camera_serial'):
                    path.write_text(json.dumps({key:'AY44C3300NN','fruit_mark':1,'extension_mm':110,**arm}),encoding='utf8')
                    with self.assertRaisesRegex(ValueError,'AY44C3300NN'):
                        pc.read_result(path)
            for src in ({},{'serial':'AY4J53100HG'}):
                path.write_text(json.dumps({'fruit_mark':1,'extension_mm':110,**src}),encoding='utf8')
                self.assertEqual(pc.read_result(path).extend_id,3)

    def test_rear_profile_and_manual_target_never_written_or_remapped(self):
        cfg,r=scene(4)
        for target in [pc.mark_length(4,2,100),*pc.analyze(r,cfg)]:
            port=Mock()
            with self.assertRaisesRegex(ValueError,'ID4'):
                pc.submit(port,target,20,now=lambda:100.2)
            port.write.assert_not_called()

    @unittest.skipUnless(os.environ.get('MANGO_PICK_TEST_EXE'),'run verify.py to build the board parser')
    def test_python_to_f407_console_parser_and_back(self):
        cfg,r=scene(3)
        t=pc.analyze(r,cfg)[0]
        with subprocess.Popen([os.environ['MANGO_PICK_TEST_EXE'],'--console-fixture'],
                              stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=0) as proc:
            try:
                port=Mock(write=Mock(wraps=proc.stdin.write),readline=proc.stdout.readline)
                self.assertEqual(pc.submit(port,t,100,now=lambda:100.2),pc.REPLIES[9])
                self.assertEqual(pc.submit(port,t,100,now=lambda:100.3),pc.REPLIES[9])
                self.assertEqual(pc.submit(port,t,99,now=lambda:100.3),pc.REPLIES[14])
                with tempfile.TemporaryDirectory() as td:
                    path=Path(td)/'target.json'
                    path.write_text(json.dumps(dict(extend_id=4,fruit_mark=2,extension_mm=97.5,
                                                    track_id='green-7',captured_at=100.1)),encoding='utf8')
                    compact=pc.read_result(path)
                    self.assertEqual(compact.extension_dmm,975)
                    with self.assertRaisesRegex(ValueError,'ID4'):
                        pc.submit(port,compact,101,now=lambda:100.3)
                    path.write_text(json.dumps(dict(extend_id=3,fruit_mark=2,extension_mm=97.5,
                                                    track_id='green-7',captured_at=100.1)),encoding='utf8')
                    compact=pc.read_result(path)
                    self.assertEqual(pc.submit(port,compact,101,now=lambda:100.3),pc.REPLIES[9])
                    path.write_text('{"fruit_mark":1,"extension_mm":60.4}',encoding='utf8')
                    manual=pc.read_result(path,default_arm=3)
                    self.assertEqual(pc.submit(port,manual,102),pc.REPLIES[9])
                    packet=wire.Decoder().feed(bytes.fromhex(port.write.call_args.args[0][5:].decode()))[0]
                    self.assertEqual((packet.status,packet.xyz,packet.claw),(15,(0,0,0),(1,604,0)))
                    self.assertEqual(pc.submit(port,pc.mark_length(3,1,200),103),pc.REPLIES[9])
                proc.stdin.write(b'pick '+b'00'*30+b'\n')
                self.assertEqual(proc.stdout.readline().strip(),b'PICK ERROR FRAME')
            finally:
                proc.stdin.close()
    def test_projection_and_height_for_both_arms(self):
        for arm in (3,4):
            cfg,report=scene(arm)
            found=pc.analyze(report,cfg)
            self.assertEqual([(t.extend_id,t.mark,t.extension_dmm) for t in found],
                             [(arm,1,1234),(arm,2,1412)])
            self.assertEqual(pc.reacquire(found[0],found),found[0])

    def test_camera_uses_optical_depth_for_the_current_arm_and_fruit_level(self):
        _,report=scene(3)
        report['serial']=pick_sight.FRONT_CAMERA_SERIAL
        for frame in report['frames']:
            for t,position,depth in zip(frame['targets'],[(164.9,22.6,260.5),(100.1,105.5,303.7)],(256,273)):
                t['estimated_center_camera_mm']=position
                t['surface_optical_z_mm']=depth
        def results(arm=3):
            return [(s.mark,s.length) for s in pick_sight.suggestions(report,arm)[0]]
        self.assertEqual(results(),[(1,180.0),(2,160.0)])
        self.assertEqual(jaw_reach_mm(results()[0][1]),420)
        self.assertEqual(jaw_reach_mm(0),240)
        self.assertEqual(results(4),[(1,None),(2,None)])
        report['frames'][1]['targets'][0]['surface_optical_z_mm']=265
        self.assertEqual(results(),[(1,None),(2,160.0)])
        for frame in report['frames']:
            frame['targets'].pop(0)
        self.assertEqual(results(),[(2,160.0)])
        for frame in report['frames']:
            frame['targets'][0]['surface_optical_z_mm']=321
        self.assertEqual(results(),[(2,200)])
        self.assertIn('预估需 218.6 mm，按 200 mm 行程封顶',pick_sight.suggestions(report,3)[0][0].calibration_note)
        report['frames'][1]['depth_frame']=report['frames'][0]['depth_frame']
        self.assertEqual(results(),[])

    def test_calibration_uses_the_reported_points_and_does_not_extrapolate(self):
        convert=pick_sight.calibrated_stroke
        for mark,depth,stroke in [(1,189,105),(1,256,180),(1,276,200),(2,273,160),
                                  (1,273,197),(1,220,139.7),(2,273.2,160)]:
            self.assertEqual(convert(mark,depth),stroke)
        for mark,depth in [(1,188),(1,277),(2,270),(2,276),(None,273),(1,float('nan'))]:
            self.assertIsNone(convert(mark,depth))

    def test_taught_lower_height_can_use_stable_measured_surface_without_contour(self):
        box=dict(xyxy=(421,267,484,335),range_status='measured',surface_optical_z_mm=294.5,
                 surface_camera_mm=[106.8,97.4,294.5])
        frames=[dict(status='observed',rgb_epoch=100+i*.1,depth_frame=i,targets=[],
                     yolo_boxes=[dict(box)]) for i in range(3)]
        report=dict(serial=pick_sight.FRONT_CAMERA_SERIAL,frames=frames)
        found,=pick_sight.suggestions(report,3)[0]
        self.assertEqual((found.mark,found.surface,found.length),(2,294.5,186.2))
        self.assertTrue(found.surface_only and found.estimated_stroke)
        frames[-1]['depth_frame']=1
        self.assertEqual(pick_sight.suggestions(report,3)[0],[])
        frames[-1]['depth_frame']=2
        frames[-1]['yolo_boxes'][0]['range_status']='insufficient_support'
        self.assertEqual(pick_sight.suggestions(report,3)[0],[])

    def test_one_measured_surface_previews_lower_length_without_a_sendable_target(self):
        box=dict(xyxy=(421,267,484,335),range_status='measured',surface_optical_z_mm=294.0,
                 surface_camera_mm=[106.8,97.4,294.0])
        frame=dict(status='observed',rgb_epoch=100,depth_frame=1,targets=[],yolo_boxes=[box])
        report=dict(serial=pick_sight.FRONT_CAMERA_SERIAL,frames=[frame])
        self.assertEqual(pick_sight.suggestions(report,3)[0],[])
        self.assertEqual(pick_sight.range_preview(report,3,None)[0][:3],(2,294.0,185.6))
        self.assertEqual(pick_sight.stroke_suggestion(2,294)[::2],(185.6,True))
        self.assertEqual(pick_sight.stroke_suggestion(2,316),(200,'预估需 212.5 mm，按 200 mm 行程封顶',True))
        self.assertEqual(pick_sight.stroke_suggestion(1,280)[0],200)
        self.assertIsNone(pick_sight.stroke_suggestion(1,185)[0])
        report['frames'].append(dict(status='unsynchronized',rgb_epoch=100.5,targets=[]))
        self.assertEqual(pick_sight.range_preview(report,3,None),[])

    def test_manual_target_range_is_checked_per_arm(self):
        for arm in (3,4):
            for value in (-1,float('inf'),float('nan'),200.1):
                with self.assertRaises(ValueError):
                    pc.mark_length(arm,1,value)
            self.assertEqual(pc.mark_length(arm,2,200).extension_dmm,2000)

    def test_missing_ambiguous_and_stale_observations(self):
        cfg,r=scene(3)
        r['frames'][0]['targets'].append(deepcopy(r['frames'][0]['targets'][0]))
        self.assertEqual([v.mark for v in pc.analyze(r,cfg)],[2])
        r['frames'][-1]['depth_frame']=0
        self.assertEqual(pc.analyze(r,cfg),[])
        cfg,r=scene(3)
        r['frames'].append(dict(status='empty_depth',rgb_epoch=101))
        self.assertEqual(pc.analyze(r,cfg),[])

    def test_reject_wrong_camera_and_unreachable_targets(self):
        cfg,r=scene(4)
        cfg['serial']='other'
        with self.assertRaises(ValueError): pc.analyze(r,cfg)
        cfg['serial']='test'
        cfg['retracted_jaw_y_mm']=-500
        self.assertEqual(pc.analyze(r,cfg),[])

    def test_uart_echo_crc_and_job_match(self):
        cfg,r=scene(3)
        t=pc.analyze(r,cfg)[0]
        port=Mock()
        port.write.side_effect=len
        def ack(job):
            return b'pick! '+wire.encode(wire.Packet(9,0,9,job,job,t.xyz,(1,1234,450),1)).hex().encode()+b'\r\n'
        port.readline.side_effect=[b'status\r\n',ack(19),ack(20)]
        self.assertEqual(pc.submit(port,t,20,now=lambda:100.2),pc.REPLIES[9])
        line=port.write.call_args.args[0]
        req=wire.Decoder().feed(bytes.fromhex(line[5:].decode()))[0]
        self.assertEqual((req.side,req.op,req.job,req.claw),(0,8,20,(1,1234,450)))
        port.write.reset_mock()
        with self.assertRaises(ValueError): pc.submit(port,t,21,now=lambda:110)
        port.write.assert_not_called()

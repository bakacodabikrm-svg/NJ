from pathlib import Path
import json
import sys
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
import service
import wire
from calibrate_mount import fit_mount
from vision import JobVision, Tuning
from test_vision import CAL, PADS, scene


class FakeCamera:
    def __init__(self):
        self.frame = None

    def read(self):
        frame,self.frame = self.frame,None
        return frame


class Observer:
    def __init__(self, y):
        self.target=SimpleNamespace(xyz_mm=(45.2,y,270.1))
        self.args=[]

    def inspect(self, op, job, xyz, frame, now, claw, rank):
        self.args.append((op,job,xyz,claw))
        if not np.isfinite(rank(self.target)):
            return 'UNKNOWN',None
        return ('GRIPPED' if op=='GRIP' else 'TARGET'), self.target


class ServiceTests(unittest.TestCase):
    def setUp(self):
        self.t=4.0
        self.views=[service.SideView(FakeCamera(), Observer(200*side),0,
                     (95,350) if side==1 else (-350,-95),(180,420)) for side in (1,-1)]
        self.pump=service.Service(self.views,clock=lambda:self.t)

    def req(self,side,seq,op=1,xyz=(1,0,160)):
        return wire.Packet(op,side,0,17,seq,xyz,(45,200,270),0)

    def test_independent_capture_and_fresh_job_sequence(self):
        left,right=self.req(0,6),self.req(1,7,3,xyz=(45,-200,270))
        buf=wire.encode(left)+wire.encode(right)
        self.assertFalse(self.pump.pump(buf[:7]))
        self.views[0].camera.frame=SimpleNamespace(captured_s=3.99)
        self.assertFalse(self.pump.pump(buf[7:]))
        self.t+=.035
        self.views[1].camera.frame=SimpleNamespace(captured_s=4.022)
        r,=wire.Decoder().feed(self.pump.pump())
        self.assertEqual((r.side,r.seq,r.status,r.xyz),(1,7,3,(45,-200,270)))
        self.assertIn(r.age_ms,(13,14))
        self.assertEqual(self.views[1].observer.args[0][:3],('GRIP',17,(45,-200,270)))
        self.t+=.03
        self.views[0].camera.frame=SimpleNamespace(captured_s=4.06)
        l,=wire.Decoder().feed(self.pump.pump())
        self.assertEqual((l.side,l.seq,l.status,l.job),(0,6,2,17))

    def test_curbed_backwards_and_lookahead_and_timeouts(self):
        for seq,xyz in enumerate(((-1,0,100),(1,0,20),(-1,50,100),(1,50,100))):
            self.t+=1
            self.assertFalse(self.pump.pump(wire.encode(self.req(0,seq,xyz=xyz))))
            self.t+=.02
            self.views[0].camera.frame=SimpleNamespace(captured_s=self.t)
            r,=wire.Decoder().feed(self.pump.pump())
            self.assertEqual(r.status, 1 if seq<2 else 2)
        self.pump.pump(wire.encode(self.req(1,50)))
        self.pump.pump(wire.encode(self.req(1,51)))
        self.t+=.2
        r,=wire.Decoder().feed(self.pump.pump())
        self.assertEqual((r.status,r.seq),(1,51))
        self.assertFalse(self.pump.pump())

    def test_two_camera_reply_times_and_return_mode(self):
        for stream in (True,False):
            self.t=0.
            requests=b''.join(wire.encode(self.req(s,10+s,op=2)) for s in (0,1))
            self.pump.pump(requests)
            sent=[]
            def capture(data):
                sent.extend((p,self.t) for p in wire.Decoder().feed(data))
            for side,seconds in enumerate((.005,.103)):
                view=self.views[side]
                view.camera.frame=SimpleNamespace(captured_s=0.)
                def inspect(*args,delay=seconds,target=view.observer.target,**kwargs):
                    self.t+=delay
                    return 'TARGET_AT_BOTTOM',target
                view.observer.inspect=inspect
            if stream:
                self.pump.pump(send=capture)
            else:
                capture(self.pump.pump())
            self.assertEqual([p.status for p,_ in sent],[7,7])
            self.assertAlmostEqual(sent[0][1],.005 if stream else .108)
            self.assertAlmostEqual(sent[1][1],.108)
            for packet,dispatch_time in sent:
                self.assertAlmostEqual(packet.age_ms,dispatch_time*1000,delta=1)

    def test_surveyed_mount_and_collinear_rejection(self):
        optical=np.float64([[3,12,230],[-40,5,350],[19,40,280],[55,-33,345],[10,-8,385]])
        camera_to_body=np.array([[0,0,-1],[1,0,0],[0,-1,0]])
        xyz=optical@camera_to_body.T+[30,70,280]
        out=fit_mount(optical,xyz)
        np.testing.assert_allclose(out[:3,:3],camera_to_body,atol=1e-9)
        np.testing.assert_allclose(out[:3,3],[30,70,280],atol=1e-9)
        with self.assertRaises(ValueError):
            fit_mount([[0,0,1],[0,0,2],[0,0,3]],[[5,0,1],[5,0,2],[5,0,3]])

    def test_scout_only_may_borrow_lateral_shift(self):
        for side, obj in enumerate((SimpleNamespace(xyz_mm=(7,370,250)),
                                    SimpleNamespace(xyz_mm=(7,-370,250)))):
            v=self.views[side]
            self.assertFalse(np.isfinite(v.upcoming(obj,(1,0,100))))
            v.scout_shift_mm=25
            self.assertTrue(np.isfinite(v.upcoming(obj,(1,0,100))))
            self.assertFalse(np.isfinite(v.rank(obj)))

    def test_duplicate_streams_and_device_serials_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            d=Path(folder)
            factory={'serial':'DCW-A','rgb_intrinsic':{'width':320,'height':240,
                     'fx':300,'fy':300,'cx':159,'cy':119},'rgb_distortion':[0]*5}
            (d/'calibration_DCW-A.json').write_text(json.dumps(factory))
            (d/'mount.json').write_text(json.dumps({'DCW-A':{'body_from_camera':np.eye(4).tolist()}}))
            left={'serial':'DCW-A','stream_index':4,'y_range_mm':[100,250],
                  'z_range_mm':[80,320],'arm_plane_x_mm':0}
            for right in (dict(left,serial='DCW-B'), dict(left,stream_index=8)):
                (d/'views.json').write_text(json.dumps(dict(left=left,right=right)))
                with self.assertRaisesRegex(ValueError,'distinct'):
                    service.load_views(d/'views.json',d,d/'mount.json',d)

    def test_gripped_evidence_not_dropped_by_scout_height_gate(self):
        self.views[0].observer.target=SimpleNamespace(xyz_mm=(45.,200.,175.))
        self.pump.pump(wire.encode(self.req(0,25,op=3,xyz=(45,200,180))))
        self.t+=.025
        self.views[0].camera.frame=SimpleNamespace(captured_s=self.t)
        # A live observer checks the job association itself and never calls the scout rank in GRIP.
        self.views[0].observer.inspect=lambda *args,**kw: ('GRIPPED',self.views[0].observer.target)
        r,=wire.Decoder().feed(self.pump.pump())
        self.assertEqual(r.status,3)

    def test_framed_scout_to_verified_pull_using_real_image_algorithms(self):
        tuning=Tuning(fruit_mark_z_mm=(148,100),capture_center_tolerance_mm=(10,10,8))
        self.views[0]=service.SideView(FakeCamera(),JobVision(CAL,PADS,tuning),0,(340,480),(60,220))
        seq=0
        def transaction(op,xyz,claw,down=0,pads=True):
            nonlocal seq
            seq+=1
            self.t+=.020
            self.pump.pump(wire.encode(wire.Packet(op,0,0,0 if op==1 else 25,seq,xyz,claw,0)))
            self.t+=.020
            self.views[0].camera.frame=scene(self.t,down=down,pads=pads)
            reply,=wire.Decoder().feed(self.pump.pump())
            return reply
        for _ in range(2):
            r=transaction(1,(1,0,150),(0,0,0),pads=False)
        self.assertEqual(r.status,2)
        pos=r.xyz
        for _ in range(2):
            r=transaction(6,pos,(0,300,115),pads=False)
        self.assertEqual(r.status,2)
        self.assertEqual(r.claw,(1,0,148))
        for _ in range(2):
            r=transaction(7,pos,(pos[0],pos[1]-19,148),pads=False)
        self.assertEqual(r.status,1)
        self.assertEqual(transaction(7,pos,pos,pads=False).status,1)
        self.assertEqual(transaction(7,pos,pos,pads=False).status,8)
        for _ in range(2):
            r=transaction(3,pos,pos)
        self.assertEqual(r.status,3)
        for _ in range(5):
            r=transaction(4,pos,(pos[0],pos[1],pos[2]-20),down=20)
        self.assertEqual((r.status,r.job),(4,25))


if __name__=='__main__':
    unittest.main()

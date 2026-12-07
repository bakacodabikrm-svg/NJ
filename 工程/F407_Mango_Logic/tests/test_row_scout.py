import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from row_scout import (FRONT_CAMERA_SERIAL, OTHER_CAMERA, Inventory, Journal, Scout,
                       front_geometry, sightings)
from x5_pick_link import RowMotion, RowReceipt
from pick_sight import FRONT_PITCH


class FakeLink:
    def __init__(self):
        self.s=0
        self.commands=[]
    def pose_at(self,at,run):
        return self.s
    def plan(self,run,token,stop,at,*,source_mm):
        self.commands.append(('plan',run,token,stop,at,source_mm))
    def __getattr__(self,cmd):
        if cmd in ('ready','skip','plan','pick','query'):
            return lambda *args:self.commands.append((cmd,*args))
        raise AttributeError(cmd)


def observation(at,x=156.8,y=19,z=233,box=(100,80,160,180)):
    return {'rgb_epoch':at,'status':'observed','yolo_boxes':[{'xyxy':box,'score':.9}],
            'targets':[{'uv':(120,110),'estimated_center_camera_mm':(x,y,z+20),
                        'surface_optical_z_mm':z}]}

def fruit_seen_from(at, route_mm, reference_mm, direction, x=156.8):
    # One fixed upper fruit. At the reference station its recorded test pose is
    # optical surface 233 mm, centre (156.8,19,253) mm in the left camera.
    toward_fruit = direction * (route_mm - reference_mm)
    return observation(at, x, 19 + toward_fruit * math.sin(FRONT_PITCH),
                       233 - toward_fruit * math.cos(FRONT_PITCH))


class RouteTests(unittest.TestCase):
    def test_reach_before_capping_and_secondary_geometry(self):
        mark,q,x,reason=front_geometry((110,85,330),310)
        self.assertEqual(mark,2)
        self.assertGreater(q,200)
        self.assertEqual(reason,'out_of_reach')
        self.assertEqual(front_geometry((150,5,290),280)[1::2],(204,'out_of_reach'))
        self.assertEqual(front_geometry((110,85,330),307)[1::2],(201.5,'out_of_reach'))
        self.assertEqual(front_geometry((144.8,8,296),276)[1::2],(200,'reachable'))
        self.assertEqual(front_geometry((156.8,19,253),233)[-1],'reachable')
        data=observation(0)
        self.assertEqual(sightings(data,False)[0].reason,'secondary_geometry_unknown')
        geom=dict(pitch_deg=0,camera_height_mm=500,stowed_outward_mm=40,jaw_camera_x_mm=60,
                  high_mm=480,low_mm=340)
        f=sightings(data,False,geom)[0]
        self.assertEqual((f.reason,f.mark,f.stroke),('out_of_reach',1,213))
        d={'rgb_epoch':0, 'yolo_boxes':[{'xyxy':(0,1,25,30),'score':.8,
                                          'range_status':'insufficient_support'}], 'targets':[]}
        self.assertEqual(sightings(d,True)[0].reason,'depth_pending')

    def test_mapping_stable_tracks_terminal_dedup_and_ambiguous_boxes(self):
        inv=Inventory('left')
        f=sightings(fruit_seen_from(1,800,840,1),True)[0]
        t=inv.observe(True,1,800,[f],direction=1)[0]
        self.assertEqual(t.side,'left')
        t.status='empty'
        again=sightings(fruit_seen_from(1.3,820,840,1),True)[0]
        self.assertEqual(inv.observe(True,1.3,820,[again],direction=1),[])
        self.assertEqual(len(inv.targets),1)
        opposite=inv.observe(False,1.4,820,sightings(observation(1.4),False),direction=1)[0]
        self.assertEqual((opposite.serial,opposite.side,opposite.side_number,t.side_number),
                         (OTHER_CAMERA,'right',1,1))
        data=observation(2)
        data['yolo_boxes'].append(dict(data['yolo_boxes'][0]))
        self.assertTrue(all(v.reason=='overlapping_targets' for v in sightings(data,True)))

    def test_one_route_two_sides_empty_success_and_final_inventory(self):
        for direction in (1,-1):
            with self.subTest(direction=direction):
                self.run_direction(direction)

    def run_direction(self,direction):
        with tempfile.TemporaryDirectory() as directory:
            link=FakeLink()
            now=[10.]
            s=Scout(link,directory,'left',lambda:now[0])
            def motion(phase,job=0):
                s.event(RowMotion(18,job,int(now[0]*1000),link.s,0,14.,direction,phase,True,now[0]))
            def frame(active,reference,x=156.8):
                now[0]+=.07
                s.frame(active,fruit_seen_from(now[0]-.03,link.s,reference,direction,x),None)
                s.tick()
            motion('wait')
            frame(True,0)
            self.assertFalse(link.commands)
            frame(False,0,40)
            self.assertEqual(link.commands[-1],('ready',18))
            for idx,result in enumerate(('empty','success'),1):
                reference=400*idx
                for offset in (-40,-36,-32):
                    link.s=reference+offset
                    motion('scout')
                    frame(True,reference)
                    if link.commands[-1][0]=='plan':break
                self.assertEqual(link.commands[-1][0],'plan')
                self.assertEqual(link.commands[-1][2],idx)
                self.assertEqual(link.commands[-1][-1],link.s)
                link.s=link.commands[-1][3]
                motion('approach',idx)
                motion('station',idx)
                for _ in range(6):
                    motion('station',idx)
                    frame(True,reference)
                self.assertEqual(link.commands[-1][:4],('pick',18,idx,1))
                motion('picking',idx)
                s.event(RowReceipt(18,idx,'query',result,now[0]))
                motion('scout')
                frame(True,reference)
                self.assertEqual(len([cmd for cmd in link.commands if cmd[0]=='plan']),idx)
            link.s=2200
            motion('done')
            self.assertTrue(s.done)
            saved=json.loads((Path(directory)/'run-18.json').read_text(encoding='utf8'))
            self.assertEqual((saved['last_route_mm'],saved['direction']),(2200,direction))
            self.assertEqual(saved['camera_serials_by_body_side'],{'left':FRONT_CAMERA_SERIAL,'right':OTHER_CAMERA})
            self.assertIn(43,saved['camera_coverage']['right']['unsampled_50mm_bins'])
            self.assertEqual(saved['counts'].get('success'),1)
            self.assertEqual(saved['counts'].get('empty'),1)
            self.assertTrue(any(t['serial']==OTHER_CAMERA and t['status']=='pending'
                                for t in saved['targets']))
            self.assertTrue(all(t['serial']==FRONT_CAMERA_SERIAL for t in saved['targets']
                                if t['status'] in ('success','empty')))

    def test_parked_recheck_rejects_known_miss_and_recovery_keeps_token(self):
        with tempfile.TemporaryDirectory() as directory:
            j=Journal(directory,22,'left')
            miss=sightings(observation(2,160.6,19,236),True)
            self.assertFalse(j.inventory.observe(True,2,1000,miss,direction=1)[0].aligned)
            good=sightings(observation(3),True)
            t=j.inventory.observe(True,3,1300,good,direction=1)[0]
            j.begin(t)
            j=Journal(directory,22,'left')
            self.assertEqual(j.pending['id'],t.id)
            self.assertEqual(j.pending['mark'],1)
            self.assertEqual(j.seq,1)
            self.assertEqual(j.inventory.targets[0].streak,0)
            with self.assertRaises(ValueError):Journal(directory,22,'right')

    def test_idle_start_after_old_done_waits_for_new_run_and_fresh_depth(self):
        with tempfile.TemporaryDirectory() as folder:
            link=FakeLink()
            s=Scout(link,folder,'left',lambda:10.)
            def motion(run,phase,at):
                s.event(RowMotion(run,0,int(1000*at),0,0,0,1,phase,True,at))
            motion(47,'done',9.1)
            self.assertFalse(s.done)
            self.assertIsNone(s.journal)
            self.assertFalse((Path(folder)/'run-47.json').exists())
            motion(48,'wait',9.7)
            s.frame(False,observation(9.85),None)
            s.frame(True,dict(observation(9.9),status='empty_depth'),None)
            s.tick()
            self.assertFalse(link.commands)
            motion(48,'wait',9.95)
            s.frame(False,observation(9.96),None)
            s.frame(True,observation(9.98),None)
            s.tick()
            self.assertEqual(link.commands,[('ready',48)])

    def test_consistently_overtravel_target_is_recorded_without_parking(self):
        with tempfile.TemporaryDirectory() as folder:
            link,now=FakeLink(),[10.]
            scout=Scout(link,folder,'left',lambda:now[0])
            for i in range(5):
                now[0]+=.1
                scout.event(RowMotion(5,0,i*100,0,0,0,-1,'scout',True,now[0]))
                scout.frame(True,observation(now[0],145,5,280),None)
                scout.tick()
            t,=scout.journal.inventory.targets
            self.assertEqual((t.stroke,t.status),(204,'unreachable'))
            self.assertFalse(link.commands)

    def test_restarted_previous_run_recovers_receipt_without_new_pick_then_waits(self):
        with tempfile.TemporaryDirectory() as folder:
            j=Journal(folder,12,'left')
            t,=j.inventory.observe(True,10,730,sightings(observation(10),True),direction=1)
            j.begin(t)
            j.pending.update(action='pick',stroke=t.stroke)
            j.save(True)
            link=FakeLink()
            s=Scout(link,folder,'left',lambda:30.)
            s.event(RowMotion(12,0,30000,2200,0,0,1,'done',True,30.))
            s.tick()
            self.assertEqual(link.commands,[('query',12,1)])
            s.event(RowReceipt(12,1,'query','empty',30.))
            self.assertIsNone(s.journal)
            self.assertFalse(s.done)
            self.assertEqual(json.loads(j.file.read_text(encoding='utf8'))['targets'][0]['status'],'empty')
            s.event(RowMotion(13,0,31000,0,0,0,1,'wait',True,31.))
            self.assertEqual(s.journal.run,13)

    def test_old_image_axis_journal_does_not_resume_a_pick_on_the_new_axis(self):
        with tempfile.TemporaryDirectory() as folder:
            old_file=Path(folder)/'run-15.json'
            original=json.dumps({'active_side':'right','targets':[],
                                 'pending_command':{'action':'plan','stop':420}})
            old_file.write_text(original,encoding='utf8')
            link=FakeLink()
            scout=Scout(link,folder,clock=lambda:4.)
            for phase in ('station','done'):
                scout.event(RowMotion(15,3,3000,420,0,0,-1,phase,True,3.))
                scout.tick()
            self.assertIsNone(scout.journal)
            self.assertEqual(link.commands,[])
            self.assertEqual(old_file.read_text(encoding='utf8'),original)
            scout.event(RowMotion(21,0,4000,0,0,0,-1,'wait',True,4.))
            self.assertEqual(scout.journal.inventory.side(True),'left')


if __name__=='__main__':
    unittest.main()


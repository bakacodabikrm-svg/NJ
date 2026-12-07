import errno
import json
from collections import deque
from dataclasses import replace
from io import StringIO
from pathlib import Path
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch


sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
from right_arm_scout import RightInventory, RightScout, log_observation, run, wait_for_trigger
from row_scout import Sighting, estimated_reach, front_geometry, observed_stop
from rdk_pick import FrontSight
from x5_pick_link import RowBrake, RowMotion, RowReceipt
from test_depthless_scout import CAL, fruit
from test_row_scout import FakeLink as RowTestLink, fruit_seen_from


class FakeLink(RowTestLink):
    def observe_right(self, run, captured_at):
        self.commands.append(('observe',run,captured_at))
        return True


def report(stamp, point, surface):
    return {'rgb_epoch':stamp, 'status':'observed',
            'yolo_boxes':[{'xyxy':[70,80,120,140],'score':.89}],
            'targets':[{'uv':[95,108],'estimated_center_camera_mm':list(point),
                        'surface_optical_z_mm':surface}]}


def motion(run, phase, stamp, s=0, token=0):
    return RowMotion(run,token,round(1000*stamp),s,0,0,-1,phase,True,stamp)



class RightCameraTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        factory=Path(__file__).resolve().parents[3]/'rdk_x5_dev/yolo26'
        cls.cal=FrontSight(factory,'/dev/shm',None,Mock()).cal

    def test_estimated_range_can_change_stoppable_station_and_never_becomes_measured(self):
        point=(105.,104.,306.)
        f=Sighting((403,270,458,329),.9,point,284.,*front_geometry(point,284.),
                   depth_source='height_plane',depth_track_id=1,motion_rate=(0.,0.,-1.,-1.),
                   motion_span_mm=65.,surface_min_mm=258.,surface_max_mm=316.)
        self.assertFalse(estimated_reach(f,284.))
        self.assertTrue(estimated_reach(f,273.))
        nominal=observed_stop(f,600.,600.,f.motion_rate,65.,require_interval=False)
        actual=observed_stop(f,600.,600.,f.motion_rate,65.)
        self.assertEqual(nominal,600)
        # A better future station may exist, or the remaining window can be unreachable.
        self.assertTrue(actual is None or actual>nominal)
        inv=RightInventory()
        target,=inv.observe(True,1.,600.,[f],direction=-1)
        self.assertEqual(inv.measured,{})
        self.assertFalse(target.aligned)
        parked=replace(f,station_confirmed=True,surface_min_mm=278.,surface_max_mm=293.)
        target,=inv.observe(True,1.1,600.,[parked],direction=-1)
        self.assertTrue(target.aligned)
        self.assertEqual(inv.measured,{})

    def test_ridge_and_open_stopping_use_board_command_and_exposure_age(self):
        link=FakeLink()
        with tempfile.TemporaryDirectory() as path:
            scout=RightScout(link,path)
            m=RowMotion(7,0,500,500,80,0,-1,'scout',True,5.)
            # On legacy firmware, use ridge a=350 even at a lower observation speed.
            self.assertAlmostEqual(scout.minimum_stop_mm(m,5.1),500+8+.34*80+80**2/700)
            link.braking_at=Mock(return_value=RowBrake(7,500,220,350,144,5.))
            self.assertAlmostEqual(scout.minimum_stop_mm(m,5.1),500+22+144)
            link.braking_at=Mock(return_value=RowBrake(7,500,155,650,104,5.))
            self.assertAlmostEqual(scout.minimum_stop_mm(m,5.1),500+15.5+104)
            slower=replace(m,v_mm_s=75,board_ms=700,received_at=5.2)
            link.braking_at=Mock(return_value=RowBrake(7,700,70,350,34,5.2))
            self.assertEqual(scout.minimum_stop_mm(slower,5.2),534)

    def test_zero_filled_depth_allows_right_camera_observation(self):
        link=FakeLink()
        now=[10.1]
        link.frame_state_at=Mock(return_value={'s_mm':10.,'yaw_deg':0.,'phase':'scout','pose_valid':True})
        with tempfile.TemporaryDirectory() as path:
            scout=RightScout(link,path,clock=lambda:now[0],calibration=self.cal)
            scout.event(motion(2,'scout',10.,10))
            row={'rgb_epoch':10.06,'status':'empty_depth','targets':[],'yolo_boxes':[
                {'xyxy':[250,121,310,183],'score':.9,'range_status':'insufficient_support'}]}
            self.assertTrue(scout.frame(True,row,None))
            self.assertEqual(row['observe_hint'],'sent')
            self.assertEqual(scout.seen[True],row['rgb_epoch'])
            self.assertIsNone(scout.journal.pending)

    def test_new_fruit_at_station_preserves_original_depthless_pick(self):
        link=FakeLink()
        now=[10.]
        state={}
        link.frame_state_at=lambda at,run:state
        with tempfile.TemporaryDirectory() as path:
            scout=RightScout(link,path,clock=lambda:now[0],calibration=CAL)
            def advance(phase,s,token=0):
                now[0]+=.20
                link.s=s
                state.update(phase=phase,s_mm=s,yaw_deg=0.,pose_valid=True)
                scout.event(motion(42,phase,now[0],s,token))
                boxes=[fruit(s,z=248.)]
                if phase=='station':
                    # A second low fruit enters the left side of the image.
                    boxes.insert(0,fruit(s,h=369.,z=309.,shift=-176.))
                frame={'rgb_epoch':now[0]-.01,'status':'empty_depth','targets':[],
                       'yolo_boxes':[{'xyxy':f.box,'score':f.score} for f in boxes]}
                scout.frame(True,frame,None)
                scout.tick()
            for s in range(0,101,10):
                advance('scout',s)
                if scout.journal.pending:
                    break
            self.assertIsNotNone(scout.journal.pending)
            stop=scout.journal.pending['stop']
            token=scout.journal.pending['token']
            for s in range(s+10,stop,10):
                advance('approach',s,token)
            for _ in range(4):
                advance('station',stop,token)
            picks=[c for c in link.commands if c[0]=='pick']
            self.assertEqual(len(picks),1)
            self.assertEqual(picks[0][1:4],(42,token,1))
            self.assertAlmostEqual(picks[0][4],154.3,places=1)

    def test_crossing_identity_with_stereo_cannot_nominate_station(self):
        link=FakeLink()
        link.frame_state_at=Mock(return_value={'phase':'scout','s_mm':100.,'yaw_deg':0.,'pose_valid':True})
        with tempfile.TemporaryDirectory() as path:
            scout=RightScout(link,path,clock=lambda:10.,calibration=CAL)
            scout.event(motion(8,'scout',10.,100))
            seen=fruit(0,real=True)
            scout.depthless.update_many=Mock(return_value=[(None,None,'ambiguous_identity',{})])
            f,=scout.range_sightings({'rgb_epoch':10.,'status':'observed'},[seen])
            self.assertEqual(f.reason,'overlapping_targets')
            self.assertEqual(f.surface,seen.surface)
            target,=scout.journal.inventory.observe(True,10.,100.,[f],direction=-1)
            self.assertIsNone(target.stop)
            self.assertFalse(target.aligned)

    def test_empty_and_depthless_frames_log_source_and_hint_independently(self):
        now=[10.1]
        link=FakeLink()
        link.frame_state_at=Mock(return_value={'s_mm':100.,'phase':'scout','pose_valid':True})
        with tempfile.TemporaryDirectory() as path:
            scout=RightScout(link,path,clock=lambda:now[0])
            scout.event(motion(5,'wait',9.8,100))
            scout.event(motion(5,'scout',now[0],100))
            out=StringIO()
            empty={'rgb_epoch':10.,'status':'observed','yolo_boxes':[],'targets':[]}
            scout.frame(True,empty,None)
            log_observation(out,empty,scout,now[0])
            now[0]+=.3
            scout.event(motion(5,'scout',now[0],120))
            row={'rgb_epoch':10.3,'status':'observed','targets':[],'yolo_boxes':[
                {'xyxy':[15,30,80,100],'score':.9,'range_status':'insufficient_support'}]}
            scout.frame(True,row,None)
            log_observation(out,row,scout,now[0])
            a,b=map(json.loads,out.getvalue().splitlines())
            self.assertEqual(a['targets'],[])
            self.assertEqual(a['capture_motion']['s_mm'],100.)
            self.assertEqual(a['observation_speed_hint'],'not_requested')
            self.assertEqual(b['observation_speed_hint'],'sent')
            self.assertEqual(b['targets'][0]['range_status'],'insufficient_support')
            self.assertIsNone(b['targets'][0]['optical_surface_mm'])
            self.assertEqual(b['capture_to_result_ms'],100.)

    def test_reject_late_plan_then_reconsider_only_after_fresh_stoppable_frames(self):
        with tempfile.TemporaryDirectory() as path:
            now=[10.]
            link=FakeLink()
            scout=RightScout(link,path,clock=lambda:now[0])

            def advance(pos, speed):
                link.s=pos
                now[0]+=.08
                m=RowMotion(19,0,round(now[0]*1000),pos,speed,0,-1,'scout',True,now[0])
                scout.event(m)
                scout.frame(True,fruit_seen_from(now[0]-.01,pos,1000,-1),None)
                scout.tick()

            def plans():
                return [c for c in link.commands if c[0]=='plan']

            for pos in range(800,849,8):
                advance(pos,500)
            self.assertGreater(scout.minimum_stop_mm(scout.motion,now[0]+.1),1259)
            self.assertFalse(plans())
            for pos in (856,864,872,880):
                advance(pos,90)
                if plans():
                    break
            self.assertEqual(len(plans()),1)
            token=plans()[0][2]
            receipt=RowReceipt(19,token,'plan','not_ready',now[0])
            scout.event(receipt)
            scout.event(receipt)
            for _ in range(3):
                scout.frame(True,fruit_seen_from(now[0]-.002,pos,1000,-1),None)
                scout.tick()
            self.assertEqual(len(plans()),1)
            self.assertIsNone(scout.journal.pending)
            for further in (pos+8,pos+16):
                advance(further,460)
            self.assertEqual(len(plans()),1)
            for further in (pos+24,pos+32,pos+40):
                advance(further,70)
                if len(plans())==2:
                    break
            self.assertEqual(len(plans()),2)
            self.assertGreater(plans()[1][2],token)
            self.assertEqual(plans()[1][3],1000)
            self.assertEqual(len(scout.journal.inventory.targets),1)
            scout.event(RowReceipt(19,plans()[1][2],'plan','not_ready',now[0]))
            for more in (further+8,further+16):
                advance(more,50)
            self.assertEqual(len(plans()),2)
            self.assertEqual(scout.journal.inventory.targets[0].reason,'replanned_station_rejected')

    def test_scout_speed_hints_only_for_fresh_positive_green_frames(self):
        now=[10.]
        link=FakeLink()
        with tempfile.TemporaryDirectory() as path:
            scout=RightScout(link,path,clock=lambda:now[0])
            def frame(phase, score, valid=True, age=.02):
                now[0]+=.32
                ev=RowMotion(7,0,1000,100,500,0,-1,phase,valid,now[0])
                scout.event(ev)
                row={'rgb_epoch':now[0]-age,'status':'observed','targets':[],'yolo_boxes':[]}
                if score:
                    row['yolo_boxes'].append({'xyxy':[50,60,100,120],'score':score})
                scout.frame(True,row,None)
                return row
            frame('wait',.9)
            frame('scout',0)
            frame('scout',.5)
            frame('scout',.9,valid=False)
            frame('scout',.9,age=.55)
            frame('station',.9)
            self.assertEqual(link.commands,[])
            positive=frame('scout',.66)
            scout.frame(True,positive,None)
            frame('scout',0)
            frame('scout',0)
            frame('scout',0)
            self.assertEqual(link.commands,[('observe',7,positive['rgb_epoch'])])
            self.assertIsNone(scout.journal.pending)
            self.assertGreater(now[0]-positive['rgb_epoch'],.9)

    def test_fast_cruise_then_observation_and_station_recheck_at_camera_cadence(self):
        link=FakeLink()
        now=[10.]
        with tempfile.TemporaryDirectory() as path:
            scout=RightScout(link,path,clock=lambda:now[0])
            def advance(phase,position,boxes=True,depth=True,token=0,speed=100):
                now[0]+=.315
                link.s=position
                scout.event(RowMotion(9,token,round(now[0]*1000),position,speed,0,-1,phase,True,now[0]))
                row=fruit_seen_from(now[0]-.02,position,1200,-1)
                if not boxes:
                    row['yolo_boxes']=[]
                if not depth:
                    row['targets']=[]
                scout.frame(True,row,None)
                scout.tick()
            advance('wait',0,False,False,speed=0)
            for s in (150,308,465):
                advance('scout',s,False,False,speed=500)
            self.assertFalse(any(c[0]=='observe' for c in link.commands))
            advance('scout',623,True,False,speed=500)
            self.assertEqual(link.commands[-1][0],'observe')
            self.assertIsNone(scout.journal.pending)
            for s,v in ((760,365),(855,240),(907,100)):
                advance('scout',s,True,False,speed=v)
            for s in range(939,1200,32):
                advance('scout',s)
                if any(c[0]=='plan' for c in link.commands):
                    break
            plan, = [c for c in link.commands if c[0]=='plan']
            self.assertEqual(plan[3],1200)
            self.assertFalse(any(c[0]=='pick' for c in link.commands))
            advance('approach',1180,token=1,speed=60)
            for _ in range(6):
                advance('station',1200,token=1,speed=0)
            self.assertEqual(len([c for c in link.commands if c[0]=='pick']),1)
            scout.event(RowReceipt(9,1,'query','empty',now[0]))
            hint_count=sum(c[0]=='observe' for c in link.commands)
            for s in (1232,1300,1420,1578):
                advance('scout',s,False,False,speed=500)
            self.assertEqual(sum(c[0]=='observe' for c in link.commands),hint_count)
            self.assertIsNone(scout.journal.pending)

    def test_only_physical_wait_starts_detection(self):
        link = Mock()
        link.poll.side_effect = [OSError(errno.EHOSTUNREACH, 'booting'),
                                [motion(17, 'done', 1.), motion(18, 'scout', 2.)],
                                [motion(19, 'wait', 3.)]]
        with tempfile.TemporaryDirectory() as path:
            self.assertEqual(wait_for_trigger(link, deque(), set(), Path(path)).run_id, 19)
        self.assertEqual(link.poll.call_count, 3)

    def test_two_key_runs_share_camera_and_ignore_finished_waits(self):
        # An X5 relaunch can see an old WAIT, and one UDP poll can contain
        # the previous terminal packet and the next real key press together.
        link = Mock()
        link.poll.side_effect = [
            [motion(21,'wait',1.), motion(22,'wait',2.), motion(22,'wait',2.1)],
            [motion(22,'fault',2.3), motion(22,'wait',2.4), motion(23,'wait',3.)],
            [motion(22,'wait',3.1), motion(23,'done',3.2), motion(23,'wait',3.3)],
            KeyboardInterrupt(),
        ]
        with tempfile.TemporaryDirectory() as path, patch('right_arm_scout.FrontSight') as camera, patch('right_arm_scout.MangoDetector') as detector, patch('right_arm_scout.RightScout', wraps=RightScout) as scouts:
            camera.return_value.cal=self.cal
            folder = Path(path)
            old = folder/'run-21.json'
            old.write_text('{"phase":"done"}', encoding='utf8')
            args = SimpleNamespace(output=folder, factory=folder, shm=path, stream_map=None, model=None, once=False)
            with self.assertRaises(KeyboardInterrupt):
                run(link,args)
            camera.assert_called_once()
            detector.assert_called_once()
            self.assertEqual(scouts.call_count,2)
            self.assertEqual(old.read_text(encoding='utf8'),'{"phase":"done"}')
            for number,phase in ((22,'fault'),(23,'done')):
                saved=json.loads((folder/f'run-{number}.json').read_text(encoding='utf8'))
                self.assertEqual(saved['phase'],phase)
            self.assertFalse((folder/'right-21.jsonl').exists())
            link.plan.assert_not_called()
            link.pick.assert_not_called()

    def test_new_wait_after_lost_terminal_starts_new_run(self):
        link = Mock()
        link.poll.side_effect = [[motion(31,'wait',1.)], [
            motion(32,'wait',2.), motion(32,'done',2.1)
        ], KeyboardInterrupt()]
        with tempfile.TemporaryDirectory() as path, patch('right_arm_scout.FrontSight') as camera, patch('right_arm_scout.MangoDetector'):
            camera.return_value.cal=self.cal
            folder = Path(path)
            args = SimpleNamespace(output=folder, factory=folder, shm=path, stream_map=None, model=None, once=False)
            with self.assertRaises(KeyboardInterrupt):
                run(link,args)
            self.assertEqual(json.loads((folder/'run-31.json').read_text(encoding='utf8'))['phase'], 'interrupted')
            self.assertEqual(json.loads((folder/'run-32.json').read_text(encoding='utf8'))['phase'], 'done')

    def test_field_camera_binding_and_pre_trigger_frames(self):
        camera = FrontSight(Path(__file__).resolve().parents[3]/'rdk_x5_dev/yolo26',
                            '/dev/shm', 'rgbd_status.json', Mock())
        self.assertEqual((camera.camera.serial, camera.camera.index), ('AY4J53100HG', 1))
        camera.camera.read = Mock(return_value=SimpleNamespace(captured_s=7.))
        self.assertIsNone(camera.read_report(captured_after=7.))
        camera.detector.detect.assert_not_called()

    def test_k1_starts_single_camera_then_ready_and_records_actual_serial(self):
        link = Mock()
        camera = Mock()
        camera.cal=self.cal
        trigger = [None]
        polls = [0]
        def poll(_):
            polls[0] += 1
            time.sleep(.003)
            stamp = time.monotonic()
            if polls[0] < 3:
                camera.read_report.assert_not_called()
                return [motion(8, 'scout', stamp)]
            if polls[0] == 3:
                trigger[0] = stamp
            return [motion(65, 'done' if polls[0] > 20 else 'wait', stamp)]
        def read(captured_after):
            self.assertEqual(captured_after, trigger[0])
            return report(time.monotonic(), (156.8,19,253), 233), None
        link.poll.side_effect = poll
        link.pose_at.return_value = 0.
        link.frame_state_at.return_value = {'s_mm':0.,'v_mm_s':0.,'yaw_deg':12.,'phase':'wait','pose_valid':True}
        camera.read_report.side_effect = read
        with tempfile.TemporaryDirectory() as path, patch('right_arm_scout.FrontSight', return_value=camera) as open_camera, patch('right_arm_scout.MangoDetector'):
            args = SimpleNamespace(output=Path(path), factory=Path(path), shm=path, stream_map=None, model=None, once=True)
            self.assertEqual(run(link, args), 0)
            open_camera.assert_called_once()
            link.ready.assert_called_with(65)
            link.plan.assert_not_called()
            link.pick.assert_not_called()
            raw = json.loads((Path(path)/'right-65.jsonl').read_text(encoding='utf8').splitlines()[0])
            saved = json.loads((Path(path)/'run-65.json').read_text(encoding='utf8'))
            self.assertEqual(raw['serial'], 'AY4J53100HG')
            self.assertEqual(raw['capture_motion']['s_mm'],0.)
            self.assertEqual(raw['latest_motion']['phase'],'wait')
            self.assertIn('range_status',raw['targets'][0])
            self.assertEqual(raw['observation_speed_hint'],'not_requested')
            self.assertEqual(saved['camera_serials_by_body_side'], {'right':'AY4J53100HG'})
            self.assertEqual((saved['arm_side'], saved['arm_ids']), ('left', [1,3,5]))
            self.assertGreater(saved['camera_coverage']['right']['valid_frames'], 0)

    def test_right_camera_plans_then_picks_at_reobserved_station(self):
        for offset, goal in ((0, 2200), (70000, 75000)):
            with self.subTest(goal=goal), tempfile.TemporaryDirectory() as path:
                link = FakeLink()
                now = [10.]
                scout = RightScout(link, path, clock=lambda: now[0])

                def advance(phase, distance, token=0):
                    link.s = distance
                    now[0] += .08
                    event = motion(31, phase, now[0], distance, token)
                    scout.event(replace(event, goal_mm=goal, auto_pick_jog=bool(offset)))
                    scout.frame(True, fruit_seen_from(now[0]-.01, distance, offset+400, -1), None)
                    scout.tick()

                advance('wait', offset+338)
                for distance in (346, 354, 362, 370, 378, 386):
                    advance('scout', offset+distance)
                    if any(c[0] == 'plan' for c in link.commands):
                        break
                plan, = [c for c in link.commands if c[0] == 'plan']
                self.assertEqual(plan[3], offset+400)
                advance('approach', offset+395, 1)
                for _ in range(8):
                    advance('station', offset+400, 1)
                pick, = [c for c in link.commands if c[0] == 'pick']
                self.assertEqual(pick[1:4], (31,1,1))
                self.assertAlmostEqual(pick[4], 154.3, places=1)
                scout.event(RowReceipt(31,1,'query','empty',now[0]))
                advance('scout', offset+400)
                advance('done', goal)
                record = json.loads((Path(path)/'run-31.json').read_text(encoding='utf8'))
                self.assertEqual(record['counts']['empty'], 1)
                self.assertEqual(record['last_route_mm'], goal)

if __name__ == '__main__':
    unittest.main()

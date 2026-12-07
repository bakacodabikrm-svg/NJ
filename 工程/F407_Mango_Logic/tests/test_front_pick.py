"""One-button front station tests using settled encoder feedback, with no USB I/O."""
from contextlib import ExitStack, nullcontext
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
import front_pick as pick


class FrontPickTests(unittest.TestCase):
    def test_early_handoff_allows_next_stage_and_stop_still_reaches_lift(self):
        bus=SimpleNamespace(node=1)
        cycle=pick.PickCycle(bus,threading.Event(),lambda *a,**kw:None)
        cycle.scale[1]=10
        args=cycle.args(1,'fruit-height',fruit=2,bottom='preset-only')
        before=pick.motor.State(0,0,0,3,0)
        near=pick.motor.State(11003.1,39.5,67,1,11000)
        def motion(*a,**kw):
            yield None
            yield near
            self.fail('已经进入作业范围，又等待停稳')
        with patch.object(pick.motor,'ready',return_value=before), \
                patch.object(pick.motor,'number',return_value=0),patch.object(pick.motor,'heartbeat'), \
                patch.object(pick.motor,'rail_steps',motion),patch.object(pick.motor,'state') as reread, \
                patch.object(pick.motor,'stop',return_value=before) as stop:
            self.assertIs(cycle.position(1,args,11000),near)
            reread.assert_not_called()
            self.assertFalse(cycle.abort())
            stop.assert_called_once_with(bus,fault=True)

    def exercise(self,mark,*,jaw_open=False,fail_retract=False,cancel_after_extend=False,
                 empty_grip=False,length=160.,parallel=False,fail_parallel=False,
                 retry=False,retry_misses=False,cancel_retry_at=None,live=False,
                 lift_start=0.,jaw_start=None,fail_open=False,lose_opening=False,edge_hold=False):
        cancel=threading.Event()
        initial_jaw=(-3500. if jaw_open else 0.) if jaw_start is None else jaw_start
        q={1:lift_start,3:0.,5:initial_jaw}
        bus=SimpleNamespace(node=3)
        records=[]
        closes=0

        def read(b):
            holding=b.node==5 and q[5] in (-700.,-530.)
            return pick.motor.State(q[b.node],0,1500 if holding else 15,3,q[b.node])

        def position(b,args,log,initial,scale,point,*,watch,bounded_pull):
            self.assertEqual((args.rpm,args.accel,args.decel,args.current),
                             {1:(1800,3500,2500,3000),3:(2100,4500,4000,1000)}[b.node])
            watch()
            records.append((b.node,args.action,point))
            if fail_retract and args.action=='retract':
                return False
            q[b.node]=point
            if edge_hold and args.action=='pull':
                q[5]=-530.
            if cancel_after_extend and args.action=='extend':
                cancel.set()
            return True

        def jaw(b,args,log,initial,scale,*,hold=False,check_empty=False):
            nonlocal closes
            records.append((b.node,args.action,hold))
            if hold:
                self.assertTrue(check_empty)
                closes+=1
                if empty_grip and (closes==1 or retry_misses):
                    q[b.node]=29.
                    raise pick.motor.SuspectedEmptyGrip('ID5 疑似抓空')
            q[b.node]=-700. if hold else initial.q-args.open_deg
            return read(b)

        def parallel_steps(b,args,log,initial,scale,point,*,watch,bounded_pull,observe_arrival,approach_handoff):
            node=b.node
            self.assertTrue(observe_arrival)
            paired=(parallel and length>40 and len(records)<2 and initial_jaw<-200
                    and abs(lift_start-pick.motor.LIFT_FRUIT_MARKS[mark].cw_deg_from_top)>1)
            self.assertEqual(approach_handoff,node==1 or (not paired and args.action=='extend'))
            if paired:
                records.append((node,'parallel_start',point))
                yield
                self.assertEqual(b.node,node)
                records.append((node,'parallel_poll',point))
                if fail_parallel and node==1:
                    raise RuntimeError('模拟升降故障')
                q[node]=point
            else:
                yield
                if not position(b,args,log,initial,scale,point,watch=watch,bounded_pull=bounded_pull):
                    return False
            while True:
                yield read(b)

        def opening(b,args,log,initial,scale):
            self.assertEqual(b.node,5)
            records.append((5,'open_start',args.open_deg))
            yield None
            self.assertEqual(b.node,5)
            if fail_open:
                raise RuntimeError('模拟张爪故障')
            yield read(b)
            self.assertEqual(b.node,5)
            q[5]=initial.q-args.open_deg
            records.append((5,'open_complete',q[5]))
            final=read(b)
            if lose_opening:
                q[5]+=20.
            return final

        def stop(b,**kwargs):
            records.append((b.node,'stop',kwargs.get('fault',False)))
            return read(b)

        def wait_retry(stage,target):
            records.append((3,stage,q[3]))
            if stage==cancel_retry_at:
                cancel.set()

        with tempfile.TemporaryDirectory() as path,ExitStack() as stack:
            patches=dict(connection=lambda _:nullcontext(bus),log_directory=lambda:Path(path),
                         ready=read,state=read,number=lambda b,op:4 if op==0x1A else 0,
                         check_home_idle=lambda b:None,read_home_settings=lambda b:b'\x02\x00\x01',
                         rail_reference=lambda b,s:0,heartbeat=lambda b,ms:None,
                         check_gripper_supply=lambda b,log:None,rail=position,gripper=jaw,stop=stop,
                         rail_steps=parallel_steps,open_steps=opening,
                         command=lambda b,op,data:records.append((b.node,'stop_request',op)))
            for attr,replacement in patches.items():
                stack.enter_context(patch.object(pick.motor,attr,replacement))
            target=pick.pick_sight.Suggestion((76.,97.,334.),301.,mark,length,time.time())
            measure=stack.enter_context(patch.object(pick,'measure_target',return_value=target))
            boundaries=[]
            def live_wait(serial,evaluate,*,after,cancel,timeout):
                boundaries.append(after)
                with patch.object(pick.pick_sight,'suggestions',return_value=([target],None)):
                    return evaluate({'serial':serial,'frames':[]})
            def run():
                return pick.run(mark,pick.pick_sight.FRONT_CAMERA_SERIAL,'preset-only',None,5000,cancel,
                                lambda _:None,parallel=parallel,wait_retry=wait_retry if retry else None,
                                live_sight=SimpleNamespace(wait=live_wait) if live else None)
            if fail_retract or cancel_after_extend or (empty_grip and not retry) or fail_parallel or fail_open or lose_opening or retry_misses or cancel_retry_at:
                reason=('停止' if cancel_retry_at else '抓空' if empty_grip else '下限提前触发' if fail_retract
                        else '模拟升降故障' if fail_parallel else '模拟张爪故障' if fail_open
                        else '未保持张开' if lose_opening else '停止')
                with self.assertRaisesRegex((RuntimeError,InterruptedError),reason):
                    run()
            else:
                result=run()
                self.assertIn('动作完成',result)
                [logfile]=Path(path).glob('*.jsonl')
                if edge_hold:
                    stages=[json.loads(line)['stage'] for line in logfile.read_text(encoding='utf8').splitlines()]
                    self.assertEqual(stages.count('grip_reseated'),1)
                [pose]=[entry for entry in map(json.loads,logfile.read_text(encoding='utf8').splitlines())
                        if entry['stage']=='grasp_pose']
                self.assertEqual((pose['fruit_mark'],pose['stroke_target_mm'],pose['slide']['q'],pose['jaw']['q']),
                                 (mark,length,length*61,-700.))
            if live:
                self.assertIsNone(boundaries[0])
                if retry and not cancel_retry_at:
                    self.assertGreaterEqual(boundaries[1],target.captured)
                measure.assert_not_called()
            else:
                self.assertEqual(measure.call_count,2 if retry and not cancel_retry_at else 1)
        return records

    def test_edge_contact_reseats_and_returns_to_basket_before_release(self):
        actions=self.exercise(2,edge_hold=True)
        self.assertEqual(actions[-4:],[(1,'pull',16000),(3,'retract',0),(5,'stop',False),(5,'open',False)])

    def test_both_workflows_keep_grip_through_pull_and_retract(self):
        for mark,height in [(1,1000),(2,11000)]:
            records=self.exercise(mark)
            self.assertEqual(records,[(1,'fruit-height',height),(5,'open',False),
                (3,'extend',9760.),(5,'close',True),(1,'pull',height+5000),
                (3,'retract',0),(5,'stop',False),(5,'open',False)])
        self.assertEqual(self.exercise(2,jaw_open=True)[1],(3,'extend',9760.))

    def test_capped_stroke_uses_the_absolute_12200_degree_limit(self):
        length,_,_=pick.pick_sight.stroke_suggestion(2,316)
        self.assertIn((3,'extend',12200),self.exercise(2,length=length))

    def test_parallel_move_starts_both_axes_then_finishes_the_approach(self):
        records=self.exercise(2,parallel=True,jaw_start=-1200.)
        self.assertEqual(records[:6],[(1,'parallel_start',11000),(3,'parallel_start',6100.),
            (1,'parallel_poll',11000),(3,'parallel_poll',6100.),(5,'open',False),(3,'extend',9760.)])
        near=self.exercise(1,parallel=True,length=60.,jaw_open=True)
        self.assertIn((3,'parallel_start',1220.),near)
        self.assertNotIn('parallel_start',[action for _,action,_ in self.exercise(1,parallel=True,length=35.)])

    def test_parallel_fault_requests_both_stops_before_waiting(self):
        records=self.exercise(1,parallel=True,fail_parallel=True,jaw_open=True)
        self.assertEqual(records[-4:],[(1,'stop_request',0xFE),(3,'stop_request',0xFE),
                                      (1,'stop',True),(3,'stop',True)])

    def test_parallel_closed_start_opens_at_inner_then_extends_once(self):
        for mark,length in [(1,148.7),(2,35.)]:
            records=self.exercise(mark,parallel=True,length=length)
            self.assertEqual([action for _,action,_ in records[:4]],
                             ['open_start','fruit-height','open_complete','extend'])
            self.assertEqual(records[3],(3,'extend',length*61))

    def test_already_at_height_skips_intermediate_slide_move(self):
        for jaw_open in (False,True):
            records=self.exercise(1,parallel=True,jaw_open=jaw_open,lift_start=1000.)
            self.assertNotIn('parallel_start',[action for _,action,_ in records])
            self.assertEqual([r for r in records if r[1]=='extend'],[(3,'extend',9760.)])

    def test_open_fault_stops_jaw_and_lift_before_extension(self):
        for fault in ('fail_open','lose_opening'):
            records=self.exercise(1,parallel=True,**{fault:True})
            self.assertEqual(records[-4:],[(1,'stop_request',0xFE),(5,'stop_request',0xFE),
                                          (1,'stop',True),(5,'stop',True)])
            self.assertFalse(any(node==3 for node,_,_ in records))

    def test_stop_before_close_and_no_drop_after_failed_retract(self):
        stopped=self.exercise(1,cancel_after_extend=True)
        self.assertFalse(any(action=='close' for _,action,_ in stopped))
        failed=self.exercise(2,fail_retract=True)
        self.assertEqual(failed[-2:],[(3,'stop',True),(5,'stop',True)])
        self.assertEqual(sum(action=='open' for _,action,_ in failed),1)

    def test_suspected_empty_grasp_stops_torque_before_pull_or_retract(self):
        records=self.exercise(2,empty_grip=True)
        self.assertEqual(records[-2:],[(5,'close',True),(5,'stop',True)])
        self.assertFalse(any(action in ('pull','retract') for _,action,_ in records))

    def test_missed_grasp_opens_half_retracts_and_waits_before_one_retry(self):
        records=self.exercise(2,empty_grip=True,retry=True)
        self.assertEqual(records[4:13],[(5,'stop',False),(5,'open',False),
            (3,'retract',4880.),(3,'half_retracted',4880.),(3,'retract',0),(3,'repositioned',0),
            (1,'fruit-height',11000),(3,'extend',9760.),(5,'close',True)])
        self.assertEqual(records[13],(1,'pull',16000))

    def test_live_pick_uses_preview_and_remeasures_after_reposition(self):
        self.exercise(1,parallel=True,live=True)
        self.exercise(2,empty_grip=True,retry=True,live=True)

    def test_second_miss_leaves_slide_half_extended_and_never_pulls(self):
        records=self.exercise(1,empty_grip=True,retry=True,retry_misses=True)
        self.assertEqual(records[-1],(3,'retract',4880.))
        self.assertFalse(any(action=='pull' for _,action,_ in records))

    def test_retry_cancel_does_not_reextend(self):
        for stage in ('half_retracted','repositioned'):
            records=self.exercise(2,empty_grip=True,retry=True,cancel_retry_at=stage)
            self.assertEqual(records[-1][1],stage)
            self.assertEqual(sum(action=='extend' for _,action,_ in records),1)

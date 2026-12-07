"""Low-fruit detach decisions against synthetic CAN/preview streams. No device I/O."""
from contextlib import ExitStack
from dataclasses import asdict
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
import front_pick as pick


class HandoffTests(unittest.TestCase):
    def test_close_ack_marks_the_same_current_attempt_before_contact(self):
        events=[]
        before=pick.motor.State(-3500,0,25,3,-3500)
        contact=pick.motor.State(-880,0,1500,1,-3500)
        bus=SimpleNamespace(node=5)
        cycle=pick.PickCycle(bus,threading.Event(),lambda *a,**kw:None)
        cycle.scale[5]=10
        sight=SimpleNamespace(begin_close=lambda token,t:events.append(('C5',token,t)))
        obs=pick.PullObservation(sight,17,cycle.log,False)
        def close(b,args,log,initial,scale,*,hold,check_empty):
            self.assertTrue(hold and check_empty)
            self.assertFalse(events)
            log('close_accepted',ack='02')
            self.assertEqual(events,[('C5',17,23.)])
            log('close',motor=asdict(contact))
            return contact
        with patch.object(cycle,'read',return_value=before),patch.object(cycle,'arm'), \
                patch.object(pick.motor,'gripper',side_effect=close),patch.object(pick.time,'time',return_value=23.):
            cycle.close_jaw(check_empty=True,observation=obs)
        self.assertIsNone(obs.started)
        self.assertEqual(cycle.grip,contact)

    def exercise(self, *, enable=True, validated=True, kind='valid', hold=True, fault=False):
        bus=SimpleNamespace(node=1)
        cancel=threading.Event()
        order=[]
        rows=[]
        def log(stage,**data):
            rows.append((stage,data))
        cycle=pick.PickCycle(bus,cancel,log)
        cycle.grip=pick.motor.State(-500,0,1500,3,-500)
        cycle.scale={1:10,3:10,5:10}
        clock=[150.]
        token=21
        captures=[]
        ended=[]
        def begin(tok,t):
            self.assertEqual(tok,token)
            order.append('pull_ack')
        def event(tok):
            self.assertEqual(tok,token)
            if kind=='vision_error':
                raise ValueError('camera disconnected')
            if kind=='unknown':
                return None
            first=not captures
            if first:
                captures.append(clock[0])
            captured=captures[0]
            if kind=='stale':
                captured-=1.
            if kind=='future':
                captured+=2.
            if kind=='reconnected' and not first:
                return None
            return dict(token=tok+(kind=='other_attempt'),status='DETACHED',captured=captured)
        sight=SimpleNamespace(begin_pull=begin,detach_event=event,
                              end_detachment=lambda tok:ended.append(tok) or {'frames':4},
                              detachment_motion_validated=validated)
        obs=pick.PullObservation(sight,token,log,enable)
        lift0=pick.motor.State(11000,0,10,3,11000)
        slide0=pick.motor.State(6800,0,10,3,6800)
        def steps(b,args,report,initial,scale,point,*,watch,bounded_pull,observe_arrival,approach_handoff):
            axis=b.node
            if axis==3:
                self.assertEqual((args.action,point,approach_handoff),('retract',0,False))
                watch()
                order.append('slide_command')
                yield
                self.assertEqual(b.node,3)
                if fault:
                    raise RuntimeError('slide drive fault')
                while True:
                    yield pick.motor.State(0,0,10,3,0)
            self.assertEqual((args.action,point,bounded_pull),('pull',16000,True))
            report('position_accepted',node=1,target=point)
            yield
            self.assertEqual(b.node,1)
            s=pick.motor.State(11180,200,100,1,point)
            clock[0]+=.08
            order.append('lift_moving')
            report('moving',node=1,motor=asdict(s))
            yield
            slow=pick.motor.State(point-4,35,50,1,point)
            order.append('lift_near')
            report('approach_handoff',node=1,motor=asdict(slow))
            report('moving',node=1,motor=asdict(slow))
            yield slow
            order.append('lift_rest')
            while True:
                yield pick.motor.State(point,0,10,3,point)
        def read(b):
            return {1:lift0,3:slide0,5:cycle.grip}[b.node]

        with ExitStack() as mocks:
            for name,fn in dict(ready=read,state=read,check_gripper_supply=lambda *a:None,
                        number=lambda *a:0,heartbeat=lambda *a:None,rail_steps=steps,
                        stop=lambda b,**kw:read(b),
                        command=lambda b,*args:order.append(('stop',b.node))).items():
                mocks.enter_context(patch.object(pick.motor,name,fn))
            mocks.enter_context(patch.object(pick.time,'time',side_effect=lambda:clock[0]))
            mocks.enter_context(patch.object(cycle,'verify_hold',return_value=hold,create=True))
            args=cycle.args(1,'pull',fruit=2,bottom='preset-only',degrees=5000)
            cycle.timeouts[5]=0
            if fault:
                with self.assertRaisesRegex(RuntimeError,'slide drive fault'):
                    cycle.position_together(((1,args,16000),),bounded_pull=True,pull_observation=obs)
                self.assertFalse(cycle.abort())
                self.assertEqual(order[-3:],[('stop',1),('stop',3),('stop',5)])
                return
            settled=cycle.position_together(((1,args,16000),),bounded_pull=True,pull_observation=obs)
            obs.close()
            obs.close()
            self.assertEqual(ended,[token])
            self.assertEqual(cycle.timeouts,{5:0})
            self.assertIn('detach_vision_summary',[s for s,_ in rows])
            return order,settled,[s for s,_ in rows]

    def test_confirmed_new_event_starts_once_during_descent_and_waits_for_both(self):
        order,settled,stages=self.exercise()
        self.assertEqual(order,['pull_ack','lift_moving','slide_command','lift_near','lift_rest'])
        self.assertEqual((settled[1].q,settled[3].q),(16000,0))
        self.assertEqual(stages.count('detach_retract_started'),1)

    def test_shadow_unvalidated_or_borderline_hold_observe_without_moving_slide(self):
        for params in ({'enable':False},{'validated':False},{'hold':False}):
            order,settled,stages=self.exercise(**params)
            self.assertIn('detach_observed',stages)
            self.assertNotIn('slide_command',order)
            self.assertEqual(set(settled),{1})

    def test_missing_wrong_attempt_reconnected_or_old_frames_fall_back(self):
        for reason in ('stale','other_attempt','reconnected','unknown','future','vision_error'):
            order,settled,_=self.exercise(kind=reason)
            self.assertNotIn('slide_command',order)
            self.assertEqual(set(settled),{1})

    def test_concurrent_fault_stops_both_axes_and_torque_hold(self):
        self.exercise(fault=True)

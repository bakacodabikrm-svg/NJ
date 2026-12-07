"""Protocol and stop-path regressions. No USB device is opened."""
import importlib.util
import struct
import sys
import tempfile
import unittest
from collections import deque
from contextlib import ExitStack, contextmanager, nullcontext
from itertools import count
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'x5'))
import arm_usbcan as a

def noop(*args, **kwargs):
    pass

def sample(q=0, flags=3, mA=10, rpm=0, target=None):
    return a.State(q, rpm, mA, flags, q if target is None else target)


class UpperArm(unittest.TestCase):
    def test_axis_routing_and_modes(self):
        self.assertEqual(a.AXES[1], ('相机侧','升降',57))
        for n,act in [(3,'out'),(4,'in'),(1,'down'),(2,'up'),(5,'cycle'),(6,'open')]:
            a.validate(a.parameters([act,'--id',str(n)]))
        with self.assertRaises(ValueError):
            a.validate(a.parameters(['down','--id','5']))

    def test_position_packet_and_limit_stop(self):
        b=SimpleNamespace(node=1)
        args=a.parameters(['down','--id','1','--degrees','5000','--bottom','left-high'])
        with patch.object(a,'rail_reference',return_value=0),patch.object(a,'command',return_value='02') as tx, \
                patch.object(a,'state',return_value=sample(50,flags=17,target=5000)),patch.object(a,'stop',return_value=sample(50)) as stop:
            a.rail(b,args,noop,sample(),10)
            self.assertEqual(tx.call_args.args,(b,0xcd,struct.pack('>BHHHIBBH',0,120,180,600,50000,2,0,500)))
            stop.assert_called_once_with(b)

    def test_travel_limit_before_send(self):
        b=SimpleNamespace(node=3);args=a.parameters(['out','--id','3','--degrees','12200.1'])
        with patch.object(a,'rail_reference',return_value=0),patch.object(a,'command') as tx:
            with self.assertRaises(ValueError):
                a.rail(b,args,noop,sample(12100),10)
            tx.assert_not_called()

    def test_observation_handoff_window_requires_an_interior_pick_target_and_low_speed(self):
        # Axis, action, start, goal, measured position and rpm, opt-in, expected handoff.
        cases = [
            (1, 'fruit-height', 0, 11000, 11010, 60, True, True),
            (1, 'pull', 11000, 16000, 15990, 60, True, True),
            (1, 'pull', 11000, 16000, 15989.9, 60, True, False),
            (1, 'fruit-height', 0, 11000, 11002, 60.1, True, False),
            (1, 'fruit-height', 0, 11000, 11002, 30, False, False),
            (3, 'extend', 0, 6100, 6093.9, 60, True, True),
            (3, 'extend', 0, 6100, 6103.2, 50, True, True),
            (3, 'extend', 0, 6100, 6093.8, 60, True, False),
            (3, 'extend', 0, 12200, 12198, 30, True, False),
            (1, 'pull', 18000, 20200, 20198, 30, True, False),
            (2, 'fruit-height', 0, 11000, 10999, 30, True, False),
            (3, 'retract', 9000, 200, 202, 30, True, False),
        ]
        for node, action, start, goal, q, rpm, opt_in, expected in cases:
            with self.subTest(node=node, action=action, goal=goal, q=q, rpm=rpm, opt_in=opt_in):
                args = a.parameters([action, '--id', str(node), '--fruit', '2', '--bottom', 'left-high'])
                motor = sample(q, flags=129, rpm=rpm, target=goal)
                records = []
                with patch.object(a, 'rail_reference', return_value=0), patch.object(a, 'command', return_value='02'), \
                        patch.object(a, 'number', return_value=15500), patch.object(a, 'state', return_value=motor):
                    steps = a.rail_steps(SimpleNamespace(node=node), args, lambda s, **kw: records.append(s),
                                         sample(start, flags=131), 10, goal, observe_arrival=True, approach_handoff=opt_in)
                    self.assertIsNone(next(steps))  # Command acknowledged.
                    self.assertEqual(next(steps), motor if expected else None)
                    self.assertEqual('approach_handoff' in records, expected)
                    steps.close()

    def test_observe_idle_axis_keeps_checking_without_a_move_and_times_out_if_it_stays_unsettled(self):
        bus = SimpleNamespace(node=1)
        args = a.parameters(['fruit-height', '--id', '1', '--fruit', '2', '--bottom', 'preset-only'])
        parked = sample(11000, flags=131)
        with patch.object(a, 'rail_reference', return_value=0), patch.object(a, 'command') as send, \
                patch.object(a, 'number', return_value=15500) as supply, patch.object(a, 'state', return_value=parked) as read, \
                patch.object(a.time, 'monotonic', return_value=0.) as clock:
            steps = a.rail_steps(bus, args, noop, parked, 10, 11000, observe_arrival=True)
            for second in range(12):
                clock.return_value = second
                self.assertEqual(next(steps), parked)
            read.return_value = sample(10996, flags=129, target=11000)
            self.assertIsNone(next(steps))
            clock.return_value = 11.6
            self.assertIsNone(next(steps))
            clock.return_value = 20.
            with self.assertRaisesRegex(RuntimeError, '运行超时'):
                next(steps)
            send.assert_not_called()
            self.assertEqual(supply.call_count, 14)

    def test_all_rails_wait_for_correction_after_crossing_an_interior_target(self):
        for node in (1, 2, 3, 4):
            bus = SimpleNamespace(node=node)
            action = 'fruit-height' if node <= 2 else 'extend'
            args = a.parameters([action, '--id', str(node), '--fruit', '2', '--bottom', 'left-high'])
            goal = 11000 if node <= 2 else 6100
            samples = [sample(goal + 3.2, flags=129, rpm=40, target=goal), sample(goal + .3, flags=131, target=goal)]
            with self.subTest(node=node), patch.object(a, 'rail_reference', return_value=0), \
                    patch.object(a, 'command', return_value='02') as send, patch.object(a, 'number', return_value=15500), \
                    patch.object(a, 'state', side_effect=samples) as read, patch.object(a.time, 'sleep'):
                self.assertTrue(a.rail(bus, args, noop, sample(flags=131), 10, goal))
                self.assertEqual(read.call_count, 2)
                self.assertEqual(send.call_count, 1)

    def test_handoff_preserves_driver_target_and_physical_travel_guards(self):
        for node, goal, motor, error in [
            (1, 11000, sample(11000, flags=129, target=11004), '滑台目标'),
            (1, 20200, sample(20203.1, flags=129, target=20200), '行程'),
            (3, 12200, sample(12203.2, flags=129, target=12200), '行程'),
        ]:
            with self.subTest(node=node, goal=goal, error=error), patch.object(a, 'rail_reference', return_value=0), \
                    patch.object(a, 'command', return_value='02'), patch.object(a, 'number', return_value=15500), \
                    patch.object(a, 'state', return_value=motor):
                action = 'pull' if node == 1 else 'extend'
                args = a.parameters([action, '--id', str(node), '--bottom', 'left-high'])
                steps = a.rail_steps(SimpleNamespace(node=node), args, noop, sample(flags=131), 10, goal,
                                     observe_arrival=True, approach_handoff=True)
                next(steps)
                with self.assertRaisesRegex(RuntimeError, error):
                    next(steps)

    def test_clear_stall_services_only_the_active_claw(self):
        for node in (5,6):
            args = a.parameters(['clear-stall','--id',str(node)])
            bus = SimpleNamespace(node=node)
            fault = sample(11897,flags=5,target=12200)
            stopped = sample(11897,flags=5)
            disabled = sample(11897,flags=4)
            cleared = sample(11897,flags=2)
            nums = {0x1A:4,0x1F:1,0x3B:3}
            records = []
            def log(stage, **data):
                records.append(stage)
            with tempfile.TemporaryDirectory() as tmp, patch.object(a.tempfile,'gettempdir',return_value=tmp), \
                    patch.object(a,'connection',return_value=nullcontext(bus)) as connect, \
                    patch.object(a,'ready',return_value=fault),patch.object(a,'number',side_effect=lambda _,op:nums[op]), \
                    patch.object(a,'signed',return_value=11897), \
                    patch.object(a,'state',side_effect=[stopped,disabled,cleared]),patch.object(a.time,'sleep'), \
                    patch.object(a,'command',return_value='02') as tx:
                if node==6:
                    with self.assertRaisesRegex(ValueError,'ID6'):
                        a.execute(args,log)
                    connect.assert_not_called()
                    tx.assert_not_called()
                    continue
                a.execute(args,log)
                connect.assert_called_once_with(node)
                self.assertEqual([call.args[1:] for call in tx.call_args_list],
                                 [(0xFE,b'\x98\x00'),(0xF3,b'\xab\x00\x00'),(0x0E,b'\x52')])
            self.assertEqual(records[-2:],['stall_clear_ack','stall_cleared'])

    def test_latched_claw_skips_stop_when_drive_rejects_stop_in_protection(self):
        bus = SimpleNamespace(node=5)
        args = a.parameters(['clear-stall','--id','5'])
        protected = sample(flags=15,mA=5)
        released = sample(flags=3,mA=48)
        disabled = sample(flags=2,mA=5)
        with patch.object(a,'number',return_value=3),patch.object(a,'signed',return_value=0), \
                patch.object(a,'state',side_effect=[released,disabled]),patch.object(a.time,'sleep'), \
                patch.object(a,'stop') as stop,patch.object(a,'command',return_value='02') as tx:
            a.clear_jaw_stall(bus,args,noop,protected)
        stop.assert_not_called()
        self.assertEqual([call.args[1:] for call in tx.call_args_list],
                         [(0x0E,b'\x52'),(0xF3,b'\xab\x00\x00')])

    def test_clear_stall_skips_a_healthy_claw_and_blocks_stale_targets(self):
        bus = SimpleNamespace(node=5)
        args = a.parameters(['clear-stall','--id','5'])
        with patch.object(a,'command') as tx,patch.object(a,'number',return_value=3), \
                patch.object(a,'signed',return_value=500),patch.object(a,'stop',return_value=sample(120,flags=12)):
            a.clear_jaw_stall(bus,args,noop,sample(120))
            with self.assertRaisesRegex(RuntimeError,'旧运动目标'):
                a.clear_jaw_stall(bus,args,noop,sample(120,flags=12,target=500))
            tx.assert_not_called()

    def test_release_stall_relieves_only_the_claw(self):
        claw=SimpleNamespace(node=5); q=-37967.7
        with patch.object(a,'command',return_value='02') as tx, \
                patch.object(a,'state',side_effect=[sample(q,mA=1474),sample(q,mA=7,flags=2)]), \
                patch.object(a.time,'sleep'):
            s=a.stop(claw,fault=True)
            self.assertEqual(s.mA,7)
            self.assertEqual([x.args[1] for x in tx.call_args_list],[0xfe,0xf3])
        rail=SimpleNamespace(node=1)
        with patch.object(a,'command',return_value='02') as tx,patch.object(a,'state',return_value=sample(mA=1474)),patch.object(a.time,'sleep'):
            a.stop(rail,fault=True)
            self.assertEqual([x.args[1] for x in tx.call_args_list],[0xfe])

    def test_actual_relative_open_and_stall(self):
        args=a.parameters(['open','--id','5','--open-deg','4500']);b=SimpleNamespace(node=5)
        with patch.object(a,'command',return_value='02') as tx,patch.object(a,'number',return_value=16100),patch.object(a,'state',return_value=sample(-37963.6,flags=5,mA=2967,rpm=-.7,target=-42422.6)):
            with self.assertRaisesRegex(RuntimeError,'堵转'):
                a.gripper(b,args,noop,sample(-37922.6),10)
            self.assertEqual(tx.call_args.args,(b,0xcb,bytes.fromhex('0175300000afc8020007d0')))

    def test_open_steps_yields_on_ack_each_feedback_and_through_unloading(self):
        bus = SimpleNamespace(node=5)
        args = a.parameters(['open','--id','5'])
        moving = sample(-1600,rpm=-600,flags=1,target=-3500)
        arrived = sample(-3500,mA=750)
        loaded = sample(-3500,mA=600)
        final = sample(-3499.9,mA=10,target=-3500)
        now = [0.]
        logs = []
        with patch.object(a,'number',return_value=16000), patch.object(a,'command',return_value='02') as tx, \
                patch.object(a,'state',side_effect=[moving,arrived,loaded,final]) as read, \
                patch.object(a.time,'monotonic',side_effect=lambda:now[0]), \
                patch.object(a.time,'sleep',side_effect=AssertionError('cooperative wait must yield')):
            steps = a.open_steps(bus,args,lambda stage,**fields:logs.append(stage),sample(),10)
            self.assertIsNone(next(steps))
            read.assert_not_called()
            self.assertEqual(next(steps),moving)
            self.assertEqual(next(steps),arrived)
            self.assertEqual([call.args[1] for call in tx.call_args_list],[0xcb])
            self.assertIsNone(next(steps))  # FE has been sent; wait without blocking the shared bus.
            self.assertEqual([call.args[1] for call in tx.call_args_list],[0xcb,0xfe])
            now[0] += .010
            self.assertIsNone(next(steps))
            now[0] += .013
            self.assertEqual(next(steps),loaded)
            self.assertIsNone(next(steps))
            now[0] += .023
            self.assertEqual(next(steps),final)
            with self.assertRaises(StopIteration) as done:
                next(steps)
            self.assertIs(done.exception.value,final)
            self.assertEqual(logs,['release_accepted','release','release','complete'])

    def test_open_steps_never_polls_the_rail_or_repeats_the_position_command(self):
        for condition in ('wrong_node','expired','fe_timeout'):
            bus = SimpleNamespace(node=5)
            args = a.parameters(['open','--id','5'])
            now = [0.]
            arrived = sample(-3500)
            with self.subTest(condition=condition), patch.object(a,'number',return_value=16000), \
                    patch.object(a,'command',side_effect=['02',TimeoutError('lost FE'),'02']) as tx, \
                    patch.object(a,'state',return_value=arrived) as read, \
                    patch.object(a.time,'monotonic',side_effect=lambda:now[0]):
                steps = a.open_steps(bus,args,noop,sample(),10)
                self.assertIsNone(next(steps))
                if condition == 'wrong_node':
                    bus.node = 3
                    with self.assertRaisesRegex(ValueError,'原夹爪节点'):
                        next(steps)
                    read.assert_not_called()
                elif condition == 'expired':
                    now[0] += args.open_seconds
                    with self.assertRaisesRegex(RuntimeError,'时限'):
                        next(steps)
                    read.assert_not_called()
                else:
                    self.assertEqual(next(steps),arrived)
                    self.assertIsNone(next(steps))
                    now[0] += .046
                    self.assertIsNone(next(steps))
                    now[0] += .023
                    self.assertEqual(next(steps),arrived)
                    with self.assertRaises(StopIteration):
                        next(steps)
                    self.assertEqual([call.args[1] for call in tx.call_args_list],[0xcb,0xfe,0xfe])

    def test_one_button_close_preserves_torque_after_contact(self):
        args=a.parameters(['close','--id','5'])
        bus=SimpleNamespace(node=5)
        held=sample(35.6,flags=1,mA=1498,target=-3500)
        with patch.object(a,'number',return_value=16085),patch.object(a,'state',return_value=held), \
                patch.object(a,'command',return_value='02') as send,patch.object(a,'stop') as stop, \
                patch.object(a.time,'monotonic',side_effect=lambda:next(ticks)),patch.object(a.time,'sleep'):
            ticks=count(0,.035)
            self.assertEqual(a.gripper(bus,args,noop,sample(-3500),10,hold=True,check_empty=True),held)
        self.assertEqual(send.call_args.args[1],0xC5)
        self.assertEqual(send.call_count,1)
        stop.assert_not_called()

    def test_id5_early_contact_near_closed_end_does_not_start_torque_hold(self):
        args=a.parameters(['close','--id','5'])
        bus=SimpleNamespace(node=5)
        empty=sample(42.8,flags=1,mA=1258,target=-3500)
        records=[]
        ticks=count(0,.035)
        with patch.object(a,'number',return_value=15180),patch.object(a,'state',return_value=empty), \
                patch.object(a,'command',return_value='02'),patch.object(a.time,'sleep'), \
                patch.object(a.time,'monotonic',side_effect=lambda:next(ticks)):
            with self.assertRaisesRegex(RuntimeError,'疑似抓空'):
                a.gripper(bus,args,lambda stage,**fields:records.append(stage),sample(-3500),10,
                          hold=True,check_empty=True)
        self.assertEqual(records[-1],'grip_suspected_empty')
        self.assertNotIn('grip_contact',records)

    def test_id5_cycle_uses_field_profile_and_measured_contact(self):
        args = a.parameters(['cycle', '--id', '5'])
        bus = SimpleNamespace(node=5)
        origin, closed, released = -24825.2, -20314.1, -23814.1
        sent = []
        def send(_bus, op, data):
            sent.append((op, data.hex()))
            return '02'
        def read(_bus):
            if sent[-1][0] == 0xc5:
                return sample(closed, flags=1, mA=1498, target=origin)
            return sample(released)
        ticks = count(0, .035)
        with patch.object(a,'command',side_effect=send), patch.object(a,'number',return_value=16085), \
                patch.object(a,'state',side_effect=read), patch.object(a,'stop',side_effect=read), \
                patch.object(a.time,'monotonic',side_effect=lambda: next(ticks)), patch.object(a.time,'sleep'):
            a.gripper(bus,args,noop,sample(origin),10)
        self.assertEqual(sent, [(0xc5,'0005dc05dc007530'),(0xcb,'017530000088b8020007d0')])
        self.assertEqual(a.parameters(['cycle','--id','6']).open_deg,3000)
        self.assertEqual(a.parameters(['cycle','--id','6']).slope,6000)
        self.assertEqual(a.parameters(['seek-top','--id','1']).slope,6000)
        override = a.parameters(['open','--id','5','--slope','500','--open-ma','250'])
        self.assertEqual((override.slope,override.open_ma),(500,250))

    def test_standalone_open_after_torque_uses_measured_position(self):
        args = a.parameters(['open','--id','5'])
        bus = SimpleNamespace(node=5)
        held = sample(-18141.4,flags=1,target=-22650.5)
        released = sample(-21641.4)
        nums = {0x1a:4,0x1f:1,0x16:0,0x24:16100}
        with tempfile.TemporaryDirectory() as tmp,patch.object(a.tempfile,'gettempdir',return_value=tmp), \
                patch.object(a,'connection',return_value=nullcontext(bus)),patch.object(a,'ready',return_value=held), \
                patch.object(a,'number',side_effect=lambda b,op:nums[op]),patch.object(a,'heartbeat'), \
                patch.object(a,'stop',side_effect=[held,released]),patch.object(a,'state',side_effect=[held,released,released]), \
                patch.object(a,'command',return_value='02') as tx:
            a.execute(args,noop)
            tx.assert_called_once_with(bus,0xcb,bytes.fromhex('017530000088b8020007d0'))

    @contextmanager
    def jaw_reset_fixture(self, node, initial, contact=None, *, home=None, opts=4, home_flags=3,
                          mv=16000, preflight=None, sync_result=None):
        bus = SimpleNamespace(node=node)
        args = a.parameters(['close', '--id', str(node)])
        settings = struct.pack('>BBHIHHHB', 2, 0, 90, 20000, 8, 500, 80, 1)
        if home is not None:
            settings = home
        current = preflight or initial
        packets, stops = [], []

        def send(_bus, op, data):
            nonlocal current
            packets.append((op, data))
            if op == 0xc5:
                current = sample(contact, flags=1, mA=1250, target=initial.target)
            elif op == 0xcb:
                degrees = struct.unpack('>BHIBBH', data)[2]
                current = sample(0) if degrees else sync_result or sample(current.q)
            else:
                self.fail(f'Unexpected jaw reset command {op:#x}')
            return '02'

        def stop(_bus, *, fault=False):
            nonlocal current
            stops.append(fault)
            current = sample(current.q, flags=current.flags, target=current.target)
            return current

        ticks = count(0, .035)
        numbers = {0x1A:opts, 0x24:mv, 0x3B:home_flags}
        with ExitStack() as mocks:
            mocks.enter_context(patch.object(a, 'state', side_effect=lambda b:current))
            mocks.enter_context(patch.object(a, 'number', side_effect=lambda b,op:numbers[op]))
            mocks.enter_context(patch.object(a, 'read_home_settings', return_value=settings))
            mocks.enter_context(patch.object(a, 'command', side_effect=send))
            mocks.enter_context(patch.object(a, 'stop', side_effect=stop))
            mocks.enter_context(patch.object(a.time, 'sleep'))
            mocks.enter_context(patch.object(a.time, 'monotonic', side_effect=lambda:next(ticks)))
            yield bus, args, packets, stops

    def test_jaw_reset_uses_field_torque_and_opens_only_the_measured_positive_angle(self):
        for node, opened in ((5,-3500),(6,-3000)):
            initial = sample(opened)
            with self.subTest(node=node), self.jaw_reset_fixture(node, initial, contact=14.9) as fixture:
                bus,args,packets,stops = fixture
                final = a.reset_jaw_pose(bus, args, noop, initial, 10)
                self.assertEqual(final.q, 0)
                self.assertEqual(packets, [
                    (0xc5, struct.pack('>BHHBH', 0,1500,1500,0,30000)),
                    (0xcb, struct.pack('>BHIBBH', 1,900,149,2,0,2000)),
                ])
                self.assertEqual(stops, [False,False])

    def test_positive_manual_close_with_stale_target_skips_reclosing(self):
        initial = sample(35.9, flags=1, mA=349, target=-3499.6)
        with self.jaw_reset_fixture(5,initial) as (bus,args,packets,stops):
            self.assertTrue(a.jaw_at_reset_pose(a.reset_jaw_pose(bus,args,noop,initial,10)))
            self.assertEqual([op for op,_ in packets],[0xcb])
            self.assertEqual(struct.unpack('>BHIBBH',packets[0][1])[2],359)
            self.assertEqual(stops,[False])

    def test_zero_after_torque_synchronizes_only_a_stale_target_without_travel(self):
        for node,target,needs_sync in [(5,-3499.7,True),(6,3.5,True),(5,1.5,False)]:
            initial = sample(1.6, flags=1, mA=349, target=target)
            with self.subTest(node=node,target=target), self.jaw_reset_fixture(node,initial) as fixture:
                bus,args,packets,stops = fixture
                final = a.reset_jaw_pose(bus,args,noop,initial,10)
                self.assertTrue(a.jaw_at_reset_pose(final))
                self.assertEqual(final.q,initial.q)
                self.assertEqual(packets, [(0xcb,struct.pack('>BHIBBH',1,100,0,2,0,500))] if needs_sync else [])
                self.assertFalse(stops)

    def test_zero_sync_requires_readback_and_stationary_actual_angle(self):
        initial = sample(.1,flags=1,target=-3499.7)
        for feedback,reason in [(initial,'零位目标未同步'),(sample(3.1),'位置、转速或电流异常')]:
            with self.subTest(reason=reason), self.jaw_reset_fixture(5,initial,sync_result=feedback) as fixture:
                bus,args,packets,stops = fixture
                with self.assertRaisesRegex(RuntimeError,reason):
                    a.reset_jaw_pose(bus,args,noop,initial,10)
                self.assertEqual(len(packets),1)
                self.assertFalse(stops)  # upper_reset owns the protective stop

    def test_close_contact_inside_zero_tolerance_releases_then_synchronizes(self):
        initial = sample(-3500)
        with self.jaw_reset_fixture(5,initial,contact=.4) as (bus,args,packets,stops):
            final = a.reset_jaw_pose(bus,args,noop,initial,10)
            self.assertTrue(a.jaw_at_reset_pose(final))
            self.assertEqual([op for op,_ in packets],[0xc5,0xcb])
            self.assertEqual(struct.unpack('>BHIBBH',packets[-1][1])[2:4],(0,2))
            self.assertEqual(stops,[False])

    def test_jaw_reset_stops_on_contact_without_progress_or_while_short_of_zero(self):
        for contact in (-3500,-445):
            initial = sample(-3500)
            with self.subTest(contact=contact), self.jaw_reset_fixture(5,initial,contact) as fixture:
                bus,args,packets,stops = fixture
                with self.assertRaisesRegex(RuntimeError,'零点前接触'):
                    a.reset_jaw_pose(bus,args,noop,initial,10)
                self.assertEqual([op for op,_ in packets],[0xc5])
                self.assertIn(False,stops)

    def test_jaw_reset_preflight_refuses_unverified_coordinate_or_active_output(self):
        for initial, options in [
                (sample(-3500), {'home':a.ID1_AUTO_HOME}), (sample(-3500), {'opts':20}),
                (sample(-3500), {'home_flags':7}), (sample(-3500), {'mv':45000}),
                (sample(-3900), {}), (sample(102), {}), (sample(0,flags=2), {}),
                (sample(0,flags=15), {}), (sample(0, mA=501), {}), (sample(0,rpm=3), {}),
                (sample(0), {'preflight':sample(3)})]:
            with self.subTest(initial=initial,options=options), self.jaw_reset_fixture(5,initial,**options) as fixture:
                bus,args,packets,stops = fixture
                with self.assertRaises(RuntimeError):
                    a.check_reset_jaw(bus,args,noop,initial,10)
                self.assertFalse(packets)
                self.assertFalse(stops)

    def test_both_claws_open_ccw_even_with_a_nonzero_origin(self):
        for node, degrees in [(5, 3500), (6, 3000)]:
            args=a.parameters(['open','--id',str(node)])
            bus=SimpleNamespace(node=node)
            origin=sample(-3871.9)
            end=sample(origin.q-degrees)
            with patch.object(a,'number',return_value=15938), patch.object(a,'command',return_value='02') as send, \
                    patch.object(a,'state',return_value=end), patch.object(a,'stop',return_value=end):
                a.gripper(bus,args,noop,origin,10)
            send.assert_called_once_with(bus,0xcb,struct.pack('>BHIBBH',1,30000,degrees*10,2,0,args.open_ma))

    def test_enable_checks_active_claw_setpoint_and_does_not_contact_inactive_claw(self):
        for node in (5,6):
            args=a.parameters(['enable','--id',str(node)])
            bus=SimpleNamespace(node=node)
            idle=sample(-840.8,flags=2)
            with patch.object(a,'connection',return_value=nullcontext(bus)) as connect, patch.object(a,'ready',return_value=idle), \
                    patch.object(a,'number',side_effect=lambda b,op:4 if op==0x1a else 1), \
                    patch.object(a,'state',return_value=idle), patch.object(a,'signed',return_value=-6126.4) as read, \
                    patch.object(a,'command') as tx:
                if node==6:
                    with self.assertRaisesRegex(ValueError,'ID6'):
                        a.execute(args,noop)
                    connect.assert_not_called()
                    tx.assert_not_called()
                    continue
                with self.assertRaisesRegex(RuntimeError,'实时设定'):
                    a.execute(args,noop)
                read.assert_called_once_with(bus,0x34)
                tx.assert_not_called()

    def test_open_under_load_without_progress_exits_before_drive_stall_flag(self):
        args=a.parameters(['open','--id','5'])
        bus=SimpleNamespace(node=5)
        ticks=count(0,.05)
        jammed=sample(-100,mA=1900,flags=1,target=-3600)
        with patch.object(a,'number',return_value=15900), patch.object(a,'command',return_value='02') as tx, \
                patch.object(a,'state',return_value=jammed),patch.object(a.time,'sleep'), \
                patch.object(a.time,'monotonic',side_effect=lambda:next(ticks)):
            with self.assertRaisesRegex(RuntimeError,'无进展'):
                a.gripper(bus,args,noop,sample(-100),10)
            self.assertEqual(tx.call_count,1)

    def test_voltage_fault_disables_id5_after_heartbeat_restore(self):
        args = a.parameters(['close','--id','5'])
        bus = SimpleNamespace(node=5)
        nums = {0x1a:4,0x1f:1,0x16:0,0x24:32839}
        actions = []
        with tempfile.TemporaryDirectory() as tmp,patch.object(a.tempfile,'gettempdir',return_value=tmp), \
                patch.object(a,'connection',return_value=nullcontext(bus)),patch.object(a,'ready',return_value=sample()), \
                patch.object(a,'number',side_effect=lambda b,op:nums[op]),patch.object(a,'stop',return_value=sample()), \
                patch.object(a,'state',return_value=sample(flags=2)),patch.object(a.time,'sleep'), \
                patch.object(a,'heartbeat',side_effect=lambda b,v:actions.append(('heartbeat',v))), \
                patch.object(a,'command',side_effect=lambda b,op,d:actions.append((op,d))):
            with self.assertRaisesRegex(RuntimeError,'32839'):
                a.execute(args,noop)
        self.assertEqual(actions,[('heartbeat',300),('heartbeat',0),(0xf3,b'\xab\x00\x00')])

    def test_wrong_address_and_echo_do_not_count_as_feedback(self):
        ident=a.CAN_EFF_FLAG | 0x100
        sent=[]
        packets=deque([(ident,0,b'\x3a\x6b'),(a.CAN_EFF_FLAG|0x200,0xffffffff,b'\x3a\x03\x6b'),
                       (0x20000004,0xffffffff,bytes(8)),(0x20000004,0xffffffff,bytes.fromhex('0030000000000000')),
                       (ident,0xffffffff,b'\x3a\x01\x6b')])
        def read(frame,ms):
            frame.can_id,frame.echo_id,data=packets.popleft()
            frame.can_dlc=len(data);frame.data=list(data);return True
        b=SimpleNamespace(node=1,read=read,gs_usb=SimpleNamespace(write=lambda ep,buf,timeout:sent.append(buf)))
        self.assertEqual(a.number(b,0x3a),1)
        self.assertEqual(struct.unpack_from('<I',sent[0],4)[0],ident)

    def test_can_ack_error_and_controller_overflow_still_abort(self):
        for ident, data in [(0x20000024, bytes(8)), (0x20000004, bytes.fromhex('0001000000000000'))]:
            def read(frame,ms):
                frame.can_id,frame.can_dlc,frame.data=ident,len(data),list(data)
                return True
            bus=SimpleNamespace(node=1,read=read,gs_usb=SimpleNamespace(write=noop))
            with self.assertRaisesRegex(RuntimeError,'CAN controller error'):
                a.number(bus,0x3a)

    def test_power_loss_invalidates_manual_reference_without_auto_home(self):
        with tempfile.TemporaryDirectory() as temp,patch.object(a,'log_directory',return_value=Path(temp)), \
                patch.object(a,'read_home_settings',return_value=a.ID1_AUTO_HOME[:-1]+bytes(1)), \
                patch.object(a,'number',return_value=3):
            a.reference_path(1).write_text('{"zero":0,"node":1,"firmware":1}')
            with self.assertRaisesRegex(RuntimeError,'上电'):
                a.rail_reference(SimpleNamespace(node=1),sample(flags=3))

    def test_automatic_rail_zero_without_pc_marker(self):
        for node in (1,2,3,4):
            bus=SimpleNamespace(node=node)
            args=a.parameters(['out' if node>=3 else 'down','--id',str(node),'--bottom','left-high'])
            initial=sample(700)
            with patch.object(a,'read_home_settings',return_value=a.ID1_AUTO_HOME), \
                    patch.object(a,'number',side_effect=lambda b,op: 3 if op==0x3b else 15500), \
                    patch.object(a,'reference_path',side_effect=AssertionError('manual reference accessed')), \
                    patch.object(a,'command',return_value='02') as cmd,patch.object(a,'state',return_value=sample(1000)):
                self.assertTrue(a.rail(bus,args,noop,initial,10,point=1000))
                self.assertEqual(struct.unpack('>BHHHIBBH',cmd.call_args.args[2])[4],3000)
        for flags in (0,7,11):
            with patch.object(a,'number',return_value=flags),patch.object(a,'command') as cmd:
                with self.assertRaisesRegex(RuntimeError,'回零'):
                    a.rail_reference(bus,initial)
                cmd.assert_not_called()

    def test_shuttle_targets_use_one_top_reference_each_cycle(self):
        args=a.parameters(['shuttle','--id','1','--repeats','2','--bottom','left-high'])
        bus=SimpleNamespace(node=1)
        zero=21.7
        current=sample(zero+200,flags=131)
        requests=[]
        def move(_bus, op, data):
            nonlocal current
            direction, _, _, _, ticks, _, _, _=struct.unpack('>BHHHIBBH',data)
            origin=current.q
            target=round(origin+(-1 if direction else 1)*ticks/10,1)
            requests.append(target)
            current=sample(target+.3, flags=131, target=target)
            return '02'
        with patch.object(a,'id1_shuttle_reference',return_value=current), \
                patch.object(a,'rail_reference',return_value=zero), \
                patch.object(a,'number',side_effect=lambda b,op:3 if op==0x3b else 15500), \
                patch.object(a,'state',side_effect=lambda b:current),patch.object(a,'command',side_effect=move):
            a.id1_shuttle(bus,args,noop,current,10)
        self.assertEqual(requests,[zero,zero+10000,zero,zero+10000,zero])

    def test_continuous_shuttle_ends_on_lower_limit_without_reversing(self):
        args=a.parameters(['shuttle','--id','1','--repeats','0','--bottom','left-high'])
        bus=SimpleNamespace(node=1)
        at_top=sample(flags=131)
        with patch.object(a,'id1_shuttle_reference',return_value=at_top), \
                patch.object(a,'rail_reference',return_value=0),patch.object(a,'number',return_value=3), \
                patch.object(a,'command',return_value='02') as tx,patch.object(a,'stop',return_value=sample()) as stop, \
                patch.object(a,'state',side_effect=[at_top,sample(400,flags=145,target=10000)]):
            a.id1_shuttle(bus,args,noop,at_top,10)
        self.assertEqual(tx.call_count,1)
        stop.assert_called_once_with(bus)

    def test_unassigned_lower_input_prevents_shuttle_homing_or_motion(self):
        with patch.object(a,'command') as tx, self.assertRaisesRegex(RuntimeError,'下限'):
            a.id1_shuttle(SimpleNamespace(node=1),a.parameters(['shuttle','--id','1']),noop,sample(),10)
        tx.assert_not_called()

    def test_new_boot_references_witnessed_homing_after_backoff(self):
        bus=SimpleNamespace(node=1)
        args=a.parameters(['shuttle','--id','1'])
        states=[sample(1200,rpm=-80),sample(13,flags=2,rpm=35),sample(),sample(),sample(),sample(flags=131)]
        statuses=iter([7,3,3,3,3])
        ticks=count(0,.15)
        with patch.object(a,'read_home_settings',return_value=a.ID1_AUTO_HOME), \
                patch.object(a,'number',side_effect=lambda b,op:next(statuses) if op==0x3b else 15500), \
                patch.object(a,'state',side_effect=states),patch.object(a,'command',return_value='02') as tx, \
                patch.object(a,'set_reference') as mark,patch.object(a.time,'sleep'), \
                patch.object(a.time,'monotonic',side_effect=lambda:next(ticks)):
            final=a.lift_native_home(bus,args,noop,sample(2000))
        tx.assert_called_once_with(bus,0x9a,b'\x02\x00')
        mark.assert_called_once_with(bus,states[2])
        self.assertEqual(final.flags,131)

    def test_read_fragmented_home_configuration(self):
        raw=a.ID1_AUTO_HOME+b'\x6b'
        ident=a.CAN_EFF_FLAG|0x100
        packets=deque((ident|i//7,b'\x22'+raw[i:i+7]) for i in range(0,len(raw),7))
        def read(frame,ms):
            frame.can_id,data=packets.popleft()
            frame.echo_id,frame.can_dlc,frame.data=0xffffffff,len(data),list(data)
            return True
        bus=SimpleNamespace(node=1,read=read,gs_usb=SimpleNamespace(write=noop))
        self.assertEqual(a.read_home_settings(bus),a.ID1_AUTO_HOME)

if __name__=='__main__':
    unittest.main()

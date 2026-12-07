"""Picking console routing and motion envelopes; no adapter is opened."""
from pathlib import Path
import runpy
from itertools import count
import struct
import sys
import tempfile
import unittest
from unittest.mock import ANY, Mock, patch
from types import SimpleNamespace

X5 = Path(__file__).resolve().parents[1] / 'x5'
sys.path.insert(0, str(X5))
import arm_usbcan as motor
import front_pick

console = runpy.run_path(str(X5 / '采摘控制台.pyw'))
action_args = console['action_args']


class PickConsoleTests(unittest.TestCase):
    def test_rear_profile_and_target_import_do_not_select_or_fill_active_arm(self):
        view=Mock()
        view.pick_arm.get.return_value='3'
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/'rear.json'
            with patch.object(console['filedialog'],'askopenfilename',return_value=str(path)):
                path.write_text('{"extend_id":4,"serial":"other"}',encoding='utf8')
                console['Console'].choose_pc_profile(view)
                view.preview.change_camera.assert_not_called()
                path.write_text('{"extend_id":4,"fruit_mark":2,"extension_mm":125}',encoding='utf8')
                console['Console'].choose_pc_result(view)
                view.pick_mm.set.assert_not_called()
                view.pick_mark.set.assert_not_called()
                view.set_pc_targets.assert_called_once_with([])
                self.assertIn('ID4',view.line.call_args.args[0])

    def test_active_pick_axes_and_inactive_usb_commands(self):
        self.assertEqual(console['AXES'],{'升降':1,'伸缩':3,'夹爪':5})
        with patch.object(motor,'connection') as connect:
            for node in (2,4,6):
                for action in set(motor.ACTIONS)-{'status','stop'}:
                    with self.subTest(node=node,action=action), self.assertRaisesRegex(ValueError,f'ID{node}'):
                        motor.execute(motor.parameters([action,'--id',str(node)]),Mock())
            connect.assert_not_called()

    def test_inactive_axis_offline_status_never_sends_stop_or_enable(self):
        with patch.object(motor,'connection') as connect, patch.object(motor,'command') as command, \
                patch.object(motor,'ready',side_effect=TimeoutError):
            for node in (2,4,6):
                with self.assertRaises(TimeoutError):
                    motor.execute(motor.parameters(['status','--id',str(node)]),Mock())
                self.assertEqual(connect.call_args.args,(node,))
            command.assert_not_called()

    def test_explicit_stop_is_available_on_inactive_side(self):
        with tempfile.TemporaryDirectory() as td, patch.object(motor.tempfile,'gettempdir',return_value=td), \
                patch.object(motor,'connection') as connect, \
                patch.object(motor,'stop',return_value=motor.State(0,0,0,0,0)) as stop:
            motor.execute(motor.parameters(['stop','--id','6']),Mock())
            connect.assert_called_once_with(6)
            stop.assert_called_once_with(connect.return_value.__enter__.return_value,fault=True)

    def test_low_fruit_overlap_choice_requires_validated_profile_and_operator_selection(self):
        for valid,selected,mark,expected in ((False,True,2,False),(True,False,2,False),
                                            (True,True,1,False),(True,True,2,True)):
            with self.subTest(valid=valid,selected=selected,mark=mark):
                view=object.__new__(console['Console'])
                view.preview=SimpleNamespace(serial='AY4J53100HG',sight=object())
                view.active=view.pc_busy=view.closing=False
                view.detach_option,view.detach_note=Mock(),Mock()
                view.detach_once=Mock()
                view.detach_once.get.return_value=selected
                view.detach_once.set.side_effect=lambda value:setattr(view.detach_once.get,'return_value',value)
                view.summary,view.line,view.events=Mock(),Mock(),Mock()
                view.limits={1:Mock()}; view.limits[1].get.return_value=console['PRESET_LIMIT']
                view.files={}; view.grasp_calibration=None; view.pc_cancel=Mock()
                view.pull_step=Mock(); view.pull_step.get.return_value='5000'
                view.parallel_preextend=Mock(); view.parallel_preextend.get.return_value=True
                view.pc_worker=lambda task,**kw:task()
                with patch.object(console['live_pick_sight'],'detachment_profile_validated',return_value=valid), \
                        patch.object(front_pick,'run',return_value='完成') as run:
                    view.start_front_pick(mark)
                self.assertIs(run.call_args.kwargs['overlap_detached'],expected)
                if valid:
                    view.detach_option.grid.assert_called_once()
                    view.detach_note.grid_remove.assert_called_once()
                else:
                    view.detach_option.grid_remove.assert_called_once()
                    view.detach_note.grid.assert_called_once()

    def test_reset_button_always_dispatches_camera_side_axes(self):
        # Exercise the button's callback synchronously without constructing Tk or opening CAN.
        view = SimpleNamespace(active=False, pc_busy=False, closing=False, pc_cancel=object(),
                               summary=Mock(), events=Mock(), pc_worker=lambda task, **kw: task())
        for old_scope in ('全部六轴', '另一侧 2/4/6', '相机侧 1/3/5'):
            with self.subTest(old_scope=old_scope), patch.object(console['upper_reset'], 'run') as run:
                view.reset_scope = Mock()
                view.reset_scope.get.return_value = old_scope
                console['Console'].start_upper_reset(view)
                run.assert_called_once_with((1, 3, 5), view.pc_cancel, ANY)

    def test_lifts_move_to_referenced_height_in_either_direction(self):
        for node in (1, 2):
            bus = SimpleNamespace(node=node)
            for fruit, offset, direction in [(1, 1000, 1), (2, 11000, 0)]:
                # Already part-way down, with a non-zero raw top reading.
                args = action_args(node, 'fruit-height', fruit=fruit, bottom='left-high')
                initial = motor.State(6050, 0, 15, 131, 6050)
                arrived = motor.State(offset+50, 0, 15, 131, offset+50)
                with patch.object(motor, 'rail_reference', return_value=50), \
                        patch.object(motor, 'command', return_value='02') as tx, \
                        patch.object(motor, 'number', return_value=15500), \
                        patch.object(motor, 'state', return_value=arrived):
                    records=[]
                    self.assertTrue(motor.rail(bus, args, lambda stage,**fields:records.append((stage,fields)), initial, 10,
                                               point=motor.LIFT_FRUIT_MARKS[fruit].cw_deg_from_top))
                    self.assertEqual(tx.call_args.args, (bus, 0xcd, struct.pack('>BHHHIBBH',
                                     direction, 3500, 2500, 18000, 50000, 2, 0, 3000)))
                    stage,detail=records[-1]
                    self.assertEqual((stage,detail['bus_min_mv'],detail['bus_max_mv']),('arrived',15500,15500))
                    self.assertGreaterEqual(detail['elapsed_s'],0)

    def test_one_button_id1_settles_after_crossing_the_low_mark_in_either_direction(self):
        bus = SimpleNamespace(node=1)
        records = []
        cycle = front_pick.PickCycle(bus, None, lambda stage, **fields: records.append((stage, fields)))
        for start, direction in [(0, 0), (16000, 1)]:
            with self.subTest(start=start):
                args = cycle.args(1, 'fruit-height', fruit=2, bottom='preset-only')
                initial = motor.State(start, 0, 10, 131, start)
                over = 11012.1 if direction == 0 else 10987.9
                passing = motor.State(over, 25, 67, 129, 11000)
                parked = motor.State(11000.2, 0, 60, 131, 11000)
                with patch.object(motor, 'rail_reference', return_value=0), patch.object(motor, 'checkpoint'), \
                        patch.object(motor, 'command', return_value='02') as tx, \
                        patch.object(motor, 'number', return_value=15500), \
                        patch.object(motor, 'state', side_effect=[passing, parked, passing, parked]):
                    steps = motor.rail_steps(bus, args, cycle.log, initial, 10, point=11000, observe_arrival=True)
                    next(steps)
                    self.assertEqual(tx.call_args.args, (bus, 0xcd, struct.pack('>BHHHIBBH', direction,
                                     3500, 2500, 18000, abs(11000 - start) * 10, 2, 0, 3000)))
                    stage, fields = records[-1]
                    self.assertEqual((stage, fields['rpm'], fields['accel'], fields['decel']),
                                     ('position_accepted', 1800, 3500, 2500))
                    self.assertIsNone(next(steps))
                    self.assertEqual(next(steps), parked)
                    self.assertIsNone(next(steps))
                    self.assertEqual(next(steps), parked)
                    steps.close()

    def test_downward_movement_without_lower_input_is_blocked(self):
        args = action_args(2, 'fruit-height', fruit=2)
        with patch.object(motor, 'rail_reference', return_value=0), patch.object(motor, 'command') as tx:
            with self.assertRaisesRegex(RuntimeError, '下限'):
                motor.rail(SimpleNamespace(node=2), args, lambda *a, **k: None,
                           motor.State(0,0,0,131,0), 10, point=11000)
            tx.assert_not_called()

    def test_short_id1_corrections_use_the_measured_ramp_and_wait_for_settling(self):
        args=action_args(1,'fruit-height',fruit=2,bottom='preset-only')
        bus=SimpleNamespace(node=1)
        for start,end,direction in [(10552.9,11000.1,0),(11006.,10999.9,1)]:
            with self.subTest(start=start), patch.object(motor,'rail_reference',return_value=0), \
                    patch.object(motor,'command',return_value='02') as tx, \
                    patch.object(motor,'number',return_value=15500), \
                    patch.object(motor,'state',return_value=motor.State(end,0,80,131,11000)) as read:
                records=[]
                log=lambda stage,**fields:records.append((stage,fields))
                initial=motor.State(start,0,15,131,start)
                self.assertTrue(motor.rail(bus,args,log,initial,10,point=11000))
                tx.assert_called_once_with(bus,0xCD,struct.pack('>BHHHIBBH',direction,500,500,3000,
                                                                 round(abs(11000-start)*10),2,0,3000))
                read.side_effect=[motor.State(10996 if direction else 11006.4,105,68,129,11000), read.return_value]
                self.assertTrue(motor.rail(bus,args,log,initial,10,point=11000))

    def test_motion_reports_the_exact_bus_voltage_or_lost_reference(self):
        args=action_args(1,'fruit-height',fruit=2)
        bus=SimpleNamespace(node=1)
        initial=motor.State(12000,0,15,131,12000)
        for mv,flags,kind,message in [(11499,129,'bus_undervoltage','过低 11.499 V'),
                                       (23001,129,'bus_overvoltage','过高 23.001 V'),
                                       (15500,1,'reference_lost','机械基准标记丢失')]:
            with self.subTest(kind=kind), patch.object(motor,'rail_reference',return_value=0), \
                    patch.object(motor,'command',return_value='02'), \
                    patch.object(motor,'number',return_value=mv) as read, \
                    patch.object(motor,'state',return_value=motor.State(11101,-112,80,flags,11000)):
                records=[]
                with self.assertRaisesRegex(RuntimeError,message):
                    motor.rail(bus,args,lambda stage,**fields:records.append((stage,fields)),initial,10,point=11000)
                stage,detail=records[-1]
                self.assertEqual((stage,detail['node'],detail['kind'],detail['motor']['q']),('rail_fault',1,kind,11101))
                if kind=='reference_lost':
                    read.assert_not_called()
                else:
                    self.assertEqual(detail['bus_mv'],mv)
                    read.assert_called_once_with(bus,0x24)

    def test_software_limit_allows_only_the_selected_fixed_fruit_height(self):
        for node in (1,2):
            bus = SimpleNamespace(node=node)
            initial = motor.State(50,0,0,131,50)
            for fruit, point in [(1,1000),(2,11000)]:
                args = action_args(node,'fruit-height',fruit=fruit,bottom='preset-only')
                end = motor.State(50+point,0,0,131,50+point)
                with patch.object(motor,'rail_reference',return_value=50), \
                        patch.object(motor,'number',return_value=15500), patch.object(motor,'state',return_value=end), \
                        patch.object(motor,'command',return_value='02') as send:
                    self.assertTrue(motor.rail(bus,args,lambda *a,**k:None,initial,10,point=point))
                    self.assertEqual(send.call_args.args[1],0xCD)
                    send.reset_mock()
                    with self.assertRaisesRegex(RuntimeError,'只允许'):
                        motor.rail(bus,args,lambda *a,**k:None,initial,10,point=point+1)
                    with self.assertRaisesRegex(RuntimeError,'需要下限'):
                        motor.rail(bus,action_args(node,'pull',bottom='preset-only'),lambda *a,**k:None,initial,10)
                    send.assert_not_called()

    def test_one_button_pull_within_the_taught_lift_envelope(self):
        args=action_args(1,'pull',fruit=2,degrees=5000,bottom='preset-only')
        bus=SimpleNamespace(node=1)
        start=motor.State(11000.3,0,10,131,11000.3)
        arrived=motor.State(16000,0,10,131,16000)
        with patch.object(motor,'rail_reference',return_value=0),patch.object(motor,'number',return_value=15500), \
                patch.object(motor,'command',return_value='02') as send,patch.object(motor,'state',return_value=arrived):
            self.assertTrue(motor.rail(bus,args,lambda *a,**k:None,start,10,point=16000,bounded_pull=True))
            payload=struct.unpack('>BHHHIBBH',send.call_args.args[2])
            self.assertEqual(payload[1:4],(3500,2500,18000))
            self.assertEqual(payload[-1],3000)
            send.reset_mock()
            with self.assertRaisesRegex(RuntimeError,'需要下限'):
                motor.rail(bus,args,lambda *a,**k:None,start,10,point=16100,bounded_pull=True)
            send.assert_not_called()

    def test_extension_and_claw_routes(self):
        for node in (3,4):
            for action in ('out','in','extend','retract'):
                args = action_args(node, action)
                self.assertEqual((args.rpm,args.accel,args.decel,args.current), (2100,4500,4000,1000))
            with self.assertRaises(ValueError):
                action_args(node,'close')
        for node, degrees in [(5,3500), (6,3000)]:
            for action in ('open','close'):
                args = action_args(node,action)
                self.assertEqual((args.slope,args.grip_ma,args.grip_rpm,args.open_deg,args.open_ma),
                                 (1500,1500,3000,degrees,2000))
            with self.assertRaises(ValueError):
                action_args(node,'out')
        for node in (1, 2):
            self.assertEqual(action_args(node,'home-top').id, node)

    def test_id2_native_homing_uses_ram_and_accepts_moving_sample_over_110_rpm(self):
        bus = SimpleNamespace(node=2)
        raw_default = bytes.fromhex('0000001e00002710012c0320003c00')
        trial = motor.ID1_AUTO_HOME[:-1] + b'\x00'
        before = motor.State(-294.1, 0, 50, 3, -294.1)
        # Last moving sample from the failed torque run; this is not a collision.
        moving = motor.State(-332.7, -110.4, 277, 1, 0)
        backoff = motor.State(130.1, 404.4, 1004, 2, 0)
        settled = motor.State(0, 0, 22, 3, 0)
        marked = motor.State(0, 0, 22, 131, 0)
        flags = iter([7, 3, 3, 3, 3, 3])
        ticks = count(0, .15)
        with patch.object(motor,'read_home_settings',side_effect=[raw_default,trial,raw_default]), \
                patch.object(motor,'state',side_effect=[moving,backoff,settled,settled,settled,marked]), \
                patch.object(motor,'ready',return_value=settled), \
                patch.object(motor,'number',side_effect=lambda _,op: next(flags) if op==0x3b else 15422), \
                patch.object(motor,'command',return_value='02') as send, \
                patch.object(motor,'set_reference') as reference, \
                patch.object(motor.time,'monotonic',side_effect=lambda:next(ticks)),patch.object(motor.time,'sleep'):
            result = motor.lift_native_home(bus,action_args(2,'home-top'),lambda *a,**k:None,before)
        self.assertEqual(result, marked)
        self.assertEqual([c.args[1:] for c in send.call_args_list],
                         [(0x4c,b'\xae\x00'+trial),(0x9a,b'\x02\x00'),(0x4c,b'\xae\x00'+raw_default)])
        reference.assert_called_once_with(bus,settled)

    def test_id2_homing_failure_aborts_and_does_not_record_a(self):
        bus = SimpleNamespace(node=2)
        trial = motor.ID1_AUTO_HOME[:-1] + b'\x00'
        sample = motor.State(-300, 0, 50, 3, -300)
        with patch.object(motor,'read_home_settings',return_value=trial), \
                patch.object(motor,'command',return_value='02'),patch.object(motor,'state',return_value=sample), \
                patch.object(motor,'number',side_effect=lambda _,op: 11 if op==0x3b else 15500), \
                patch.object(motor,'exchange') as abort,patch.object(motor,'set_reference') as reference:
            with self.assertRaisesRegex(RuntimeError,'回零或驱动故障'):
                motor.lift_native_home(bus,action_args(2,'home-top'),lambda *a,**k:None,sample)
        abort.assert_called_once_with(bus,0x9c,b'\x48')
        reference.assert_not_called()

    def test_id1_can_rehome_explicitly_with_a_changed_startup_profile(self):
        bus = SimpleNamespace(node=1)
        before = motor.State(-253.9,0,11,3,-253.9)
        settled = motor.State(0,0,20,3,0)
        marked = motor.State(0,0,20,131,0)
        original = struct.pack('>BBHIHHHB',2,1,2000,48000,8,100,100,1)
        trial = motor.ID1_AUTO_HOME[:-1] + b'\x00'
        with patch.object(motor,'read_home_settings',return_value=original), \
                patch.object(motor,'write_ram_home_settings') as write_ram, \
                patch.object(motor,'native_home_cycle',return_value=settled), \
                patch.object(motor,'await_idle'),patch.object(motor,'ready',return_value=settled), \
                patch.object(motor,'number',return_value=3),patch.object(motor,'set_reference'), \
                patch.object(motor,'state',return_value=marked):
            result = motor.lift_native_home(bus,action_args(1,'home-top'),lambda *a,**k:None,before)
        self.assertEqual([call.args[1] for call in write_ram.call_args_list],[trial,original])
        self.assertEqual(result,marked)

    def test_known_top_approach_stops_before_switching_to_sensorless_both_lifts(self):
        for node in (1, 2):
            bus = SimpleNamespace(node=node)
            initial = motor.State(11000, 0, 10, 131, 11000)
            at_buffer = motor.State(2000, 0, 20, 131, 2000)
            args = action_args(node, 'home-top')
            with patch.object(motor,'number',side_effect=[3,3]),patch.object(motor,'reference_path') as path, \
                    patch.object(motor,'rail_reference',return_value=0),patch.object(motor,'rail',return_value=True) as move, \
                    patch.object(motor,'command') as command,patch.object(motor,'state',return_value=at_buffer), \
                    patch.object(motor,'lift_native_home') as fine:
                path.return_value.is_file.return_value = True
                motor.home_lift(bus,args,lambda *a,**k:None,initial,10)
            profile = move.call_args.args[1]
            self.assertEqual((profile.rpm,profile.accel,profile.decel,profile.current),(3000,65535,50000,5000))
            self.assertEqual(move.call_args.kwargs['point'],2000)
            command.assert_called_once_with(bus,0x50,b'\x00')
            self.assertEqual(fine.call_args.args[-1],at_buffer)

    def test_no_fast_approach_without_this_boot_reference_or_near_top(self):
        for state in [motor.State(14000,0,20,3,14000), motor.State(1000,0,10,131,1000)]:
            bus = SimpleNamespace(node=2)
            with patch.object(motor,'number',return_value=3),patch.object(motor,'command'), \
                    patch.object(motor,'reference_path'),patch.object(motor,'rail_reference',return_value=0), \
                    patch.object(motor,'rail') as move,patch.object(motor,'lift_native_home') as fine:
                motor.home_lift(bus,action_args(2,'home-top'),lambda *a,**k:None,state,10)
            move.assert_not_called()
            fine.assert_called_once()

    def test_manual_extension_accepts_12200_degrees_from_the_inner_end(self):
        report = lambda *a, **k: None
        for node in (3,4):
            bus = SimpleNamespace(node=node)
            origin = -74.
            start = motor.State(origin,0,15,131,origin)
            end = motor.State(origin+12200,0,15,131,origin+12200)
            self.assertEqual(motor.extension_deg_per_mm(node), 61)
            with patch.object(motor,'rail_reference',return_value=origin), \
                    patch.object(motor,'command',return_value='02') as tx, \
                    patch.object(motor,'number',return_value=15500), patch.object(motor,'state',return_value=end):
                self.assertTrue(motor.rail(bus,action_args(node,'out',degrees=12200),report,start,10))
                tx.assert_called_once_with(bus,0xCD,struct.pack('>BHHHIBBH',0,4500,4000,21000,122000,2,0,1000))
                tx.reset_mock()
                with self.assertRaisesRegex(ValueError,'12200'):
                    motor.rail(bus,action_args(node,'out',degrees=12200.1),report,start,10)
                tx.assert_not_called()

    def test_extension_steps_are_shortened_at_either_end(self):
        for action, start, end, direction, ticks in [('out',11592.7,12200,0,6073), ('in',2.7,0,1,27)]:
            bus = SimpleNamespace(node=3)
            args = action_args(3,action,degrees=610)
            initial = motor.State(start,0,15,131,start)
            arrived = motor.State(end,0,15,131,end)
            with patch.object(motor,'rail_reference',return_value=0), \
                    patch.object(motor,'number',return_value=15500),patch.object(motor,'state',return_value=arrived), \
                    patch.object(motor,'command',return_value='02') as send:
                self.assertTrue(motor.rail(bus,args,lambda *a,**k:None,initial,10))
                send.assert_called_once_with(bus,0xCD,struct.pack('>BHHHIBBH',direction,4500,4000,21000,ticks,2,0,1000))


if __name__ == '__main__':
    unittest.main()

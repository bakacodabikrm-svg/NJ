"""Unit tests for YOLO26n scene + motor(+200mm) reference and DynamicJogPicker."""
import math
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "x5"))
from dynamic_jog_pick import DynamicJogPicker
from field_workbench import OperatorControls
from vision import Calibration
from yolo26_vision import analyze_yolo26_frame, measure_motor_reference


CAL = Calibration(np.array([[359.6, 0, 321.13], [0, 359.6, 181.6], [0, 0, 1]]),
                  np.eye(4), image_size=(640, 360))


class FakeReceipt:
    def __init__(self, msg='OK'):
        self.msg = msg

    def result(self):
        return self.msg


class SimChassis:
    def __init__(self):
        self.epoch = 1
        self.run_id = 10
        self.actions = []
        self.route_state = 'READY'
        self.direction = 'RIGHT'
        self.s_mm = 0.0
        self.goal_mm = 0
        self.vy_fb = 0.0
        self.wheels_rpm = [0, 0, 0, 0]

    def snapshot(self):
        return {
            'connection_epoch': self.epoch,
            'last_action': self.actions[-1] if self.actions else '',
            'route': {
                'fresh': True, 'kind': 'jog', 'state': self.route_state,
                'direction': self.direction, 's_mm': int(round(self.s_mm)),
                'goal_mm': self.goal_mm, 'jog_run_id': self.run_id,
            },
            'drive': {'fresh': True, 'feedback_mm_s': [0, int(round(self.vy_fb))]},
            'wheel_status': {'fresh': True, 'rpm': list(self.wheels_rpm)},
        }

    def jog(self, direction, mm, guide='auto', rear_mm=None, *, speed_mm_s=None):
        self.run_id += 1
        self.route_state = 'RUN'
        self.direction = direction.upper()
        self.s_mm = 0.0
        self.goal_mm = mm
        self.vy_fb = -(speed_mm_s or 100) if direction == 'right' else (speed_mm_s or 100)
        self.wheels_rpm = [-30, 30, 30, -30]
        self.actions.append(('jog', direction, mm, guide, rear_mm, speed_mm_s))
        return FakeReceipt(f'jog {direction} {mm}')

    def stop(self):
        self.route_state = 'STOPPED'
        self.vy_fb = 0.0
        self.wheels_rpm = [0, 0, 0, 0]
        self.actions.append(('stop',))
        return FakeReceipt('stop')

    def advance(self, ds_mm):
        self.s_mm += ds_mm
        if self.s_mm >= self.goal_mm:
            self.s_mm = float(self.goal_mm)
            self.route_state = 'DONE'
            self.vy_fb = 0.0
            self.wheels_rpm = [0, 0, 0, 0]


class Yolo26VisionTests(unittest.TestCase):
    def test_motor_reference_and_yolo26_frame_analysis(self):
        bgr = np.full((360, 640, 3), 100, np.uint8)
        depth = np.zeros((360, 640), np.uint16)
        # Synthesize left stepper motor at u=75..112, v=80..220, z=128 mm -> X ≈ -79.4 mm
        depth[80:220, 75:113] = 128
        mref = measure_motor_reference(depth, 359.6, 321.13, offset_mm=200.0)
        self.assertTrue(mref['motor_measured'])
        self.assertAlmostEqual(mref['motor_x_mm'], -80.4, delta=2.0)
        self.assertAlmostEqual(mref['jaw_x_mm'], 119.6, delta=2.0)

        # Fallback when depth has no motor pixels
        fb = measure_motor_reference(np.zeros((360, 640), np.uint16), 359.6, 321.13, offset_mm=200.0)
        self.assertFalse(fb['motor_measured'])
        self.assertEqual(fb['jaw_x_mm'], 120.6)

        # Place high green fruit near X=+105 mm, z=250 mm (v around 105)
        u_f = int(round(321.13 + 105.0 * 359.6 / 268.0))
        v_f = 105
        cv2.ellipse(bgr, (u_f, v_f), (20, 26), 0, 0, 360, (30, 165, 55), -1)
        cv2.ellipse(depth, (u_f, v_f), (20, 26), 0, 0, 360, 250, -1)
        dets = [
            {'name': 'green_tree', 'score': 0.90, 'box': [150, 0, 580, 360]},
            {'name': 'yellow_mango', 'score': 0.42, 'box': [170, 80, 220, 150]},
            {'name': 'green_mango', 'score': 0.16, 'box': [u_f - 22, v_f - 28, u_f + 22, v_f + 28]},
        ]
        res = analyze_yolo26_frame(bgr, depth, dets, CAL, captured_s=12.34)
        self.assertEqual(res['state'], 'detected')
        self.assertEqual(len(res['targets']), 1)
        t = res['targets'][0]
        self.assertEqual(t['mark'], 1)
        self.assertEqual(t['depth_mm'], 250.0)
        self.assertIsNotNone(t['stroke_mm'])
        self.assertAlmostEqual(t['dx_jaw_mm'], 0.0, delta=6.0)
        self.assertEqual(t['fruit_side'], 'right')


class DynamicJogPickerTests(unittest.TestCase):
    def _make_vision(self, clock, *, x_fruit, depth_mm=250.0, mark=1, stroke_mm=173.0, motor_x=-79.4):
        u_f = round(321.13 + x_fruit * 359.6 / max(150.0, (depth_mm or 250.0) + 18.0), 1)
        return {
            'capture_monotonic_s': clock[0],
            'motor_ref': {'motor_x_mm': motor_x, 'motor_u_px': 97.0, 'jaw_offset_mm': 184.4},
            'targets': [{
                'mark': mark if depth_mm is not None else None,
                'depth_mm': depth_mm,
                'stroke_mm': stroke_mm if depth_mm is not None else None,
                'u_center_px': u_f,
                'du_jaw_px': round(468.0 - u_f, 1),
                'dx_jaw_mm': round((motor_x + 184.4) - x_fruit, 1) if depth_mm is not None else None,
                'camera_center_mm': [x_fruit, -55.0, depth_mm + 18.0] if depth_mm is not None else None,
                'reason': 'reachable' if depth_mm is not None else 'insufficient_support',
            }],
        }

    def test_cruise_slowdown_brake_align_pick_and_resume(self):
        now = [100.0]
        hw = SimChassis()
        fruit_world_s = 500.0  # fruit crosses claw X_jaw at total_s = 500 mm
        picks = []

        def get_vision():
            curr_s = picker._current_total_s_locked(hw.snapshot())
            x_fruit = 105.0 - (fruit_world_s - curr_s) * 0.68
            return self._make_vision(now, x_fruit=x_fruit, depth_mm=250.0, mark=1, stroke_mm=173.0)

        def pick_exec(mark, stroke, cap_at):
            picks.append((mark, stroke))
            return {'ok': True, 'status': 'done', 'message': '已摘下'}

        picker = DynamicJogPicker(hw, get_vision, pick_exec, clock=lambda: now[0])
        picker.start(direction='right', total_mm=1200, guide='auto', rear_mm=10, speed_mm_s=300, mode='pick')
        self.assertEqual(picker.snapshot()['phase'], 'SCANNING')

        # Approach until fruit is ~163 mm ahead -> 2 confirmed frames trigger slowdown
        for step_ds in (220.0, 40.0, 40.0):
            now[0] += 0.25
            hw.advance(step_ds)
            picker.step()
        # At total_s = 300, ahead = (500-300)*0.68 = 136.0 mm (> lead_mm+25) -> SLOWDOWN_STOP!
        self.assertEqual(picker.snapshot()['phase'], 'SLOWDOWN_STOP')
        now[0] += 0.1
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SLOW_APPROACH')

        # Creep at 100 mm/s until lead distance reached (~100 mm from 390 -> 490)
        for _ in range(15):
            now[0] += 0.15
            hw.advance(15.0)
            ph = picker.step()
            if ph == 'BRAKING':
                break
        self.assertEqual(picker.snapshot()['phase'], 'BRAKING')

        # Stopped -> SETTLING -> if outside 15mm, performs ALIGN_MICRO_JOG -> SETTLING -> PICK -> RESUMING
        now[0] += 0.15
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SETTLING')
        for _ in range(10):
            now[0] += 0.15
            ph = picker.step()
            if ph == 'ALIGN_MICRO_JOG':
                # Complete the alignment micro-jog
                hw.advance(float(hw.goal_mm))
                now[0] += 0.15
                picker.step()
            if ph == 'RESUMING':
                break
        self.assertEqual(picks, [(1, 173.0)])
        self.assertEqual(picker.snapshot()['picked_count'], 1)
        self.assertEqual(picker.snapshot()['phase'], 'RESUMING')

        now[0] += 0.1
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SCANNING')
        # Should NOT re-trigger on already-picked fruit at s=500; finish to DONE
        hw.advance(800.0)
        now[0] += 0.5
        self.assertEqual(picker.step(), 'DONE')
        self.assertEqual(len(picks), 1)

    def test_overtravel_skip_and_blind_escort_and_align_mode_and_abort(self):
        now = [200.0]
        hw = SimChassis()
        picks = []

        # Fruit 1 at s=300 is far over-travel (stroke=295mm > 280mm), Fruit 2 at s=700 is depth-blind in left zone then recovers
        state = {'cur_fruit': 1}

        def get_vision():
            curr_s = picker._current_total_s_locked(hw.snapshot())
            if state['cur_fruit'] == 1:
                x_fruit = 105.0 - (300.0 - curr_s) * 0.68
                return self._make_vision(now, x_fruit=x_fruit, depth_mm=390.0, mark=2, stroke_mm=295.0)
            x_fruit = 105.0 - (700.0 - curr_s) * 0.68
            u_f = 321.13 + x_fruit * 359.6 / 268.0
            # Simulate blind zone when u < 395
            d = None if u_f < 395.0 else 245.0
            return self._make_vision(now, x_fruit=x_fruit, depth_mm=d, mark=1, stroke_mm=168.0)

        picker = DynamicJogPicker(hw, get_vision, lambda m, st, ts: picks.append((m, st)) or {'status': 'done'}, clock=lambda: now[0])
        picker.scan_overtravel_grace_mm = 80.0
        picker.start(direction='right', total_mm=1000, guide='auto', rear_mm=10, speed_mm_s=300, mode='align')

        # 2 frames seeing over-travel fruit at s=240..270 -> skipped without stopping!
        for _ in range(2):
            now[0] += 0.2
            hw.advance(20.0)
            # advance to near s=240 first on first loop
        hw.s_mm = 230.0
        for _ in range(2):
            now[0] += 0.15
            hw.advance(15.0)
            picker.step()
        self.assertEqual(picker.snapshot()['skipped_count'], 1)
        self.assertEqual(picker.snapshot()['phase'], 'SCANNING')

        # Switch to blind-zone fruit at s=700 (requires 2 consecutive frames to debounce)
        state['cur_fruit'] = 2
        hw.s_mm = 420.0  # x_fruit ≈ -70 -> u < 395 (blind!)
        now[0] += 0.2
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SCANNING')
        now[0] += 0.2
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SLOWDOWN_STOP')
        now[0] += 0.1
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SLOW_APPROACH')

        # Test align dry-run mode + abort safety
        picker.abort('测试急停')
        self.assertEqual(picker.snapshot()['phase'], 'ABORTED')
        actions_before = len(hw.actions)
        picker.step()
        self.assertEqual(len(hw.actions), actions_before)

    def test_operator_controls_stop_aborts_dynamic_pick(self):
        hw = SimChassis()
        picker = DynamicJogPicker(hw, lambda: None, lambda *a: {'status': 'done'})
        controls = OperatorControls(hw, lambda: True, on_stop=picker.abort, dynamic_picker=picker)
        ticket = controls.snapshot()['ticket']
        res = controls.submit('jog', {
            'ticket': ticket, 'direction': 'right', 'mm': 500, 'guide': 'auto',
            'auto_pick': True, 'auto_pick_mode': 'align', 'jaw_offset_mm': 200,
        })
        self.assertIn('启动动态', res['message'])
        self.assertTrue(picker.is_active())
        controls.submit('stop', {})
        self.assertFalse(picker.is_active())
        self.assertEqual(picker.snapshot()['phase'], 'ABORTED')
        self.assertEqual(hw.actions[-1], ('stop',))

    def test_single_frame_debounce_and_slow_approach_auto_resume_and_scale_slip(self):
        now = [300.0]
        hw = SimChassis()
        # Simulate calibrated F407 scale_milli=773 -> effective slip_scale ~ 1.0
        snap_orig = hw.snapshot

        def snap_with_scale():
            d = snap_orig()
            d['scale'] = {'left_milli': 773, 'right_milli': 773}
            return d

        hw.snapshot = snap_with_scale

        # Provide only 1 blind-zone frame, then empty targets -> must NOT drop to 100 mm/s!
        frames = [self._make_vision(now, x_fruit=-60.0, depth_mm=None)]
        picker = DynamicJogPicker(hw, lambda: frames[0] if frames else {'capture_monotonic_s': now[0], 'targets': []},
                                  lambda *a: {'status': 'done'}, clock=lambda: now[0])
        picker.start(direction='right', total_mm=2200, guide='auto', rear_mm=10, speed_mm_s=450, mode='pick')
        self.assertAlmostEqual(picker._effective_slip_scale(hw.snapshot()), min(1.0, 0.77 * 1000.0 / 773.0), places=3)

        now[0] += 0.1
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SCANNING')
        frames.clear()
        now[0] += 0.1
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SCANNING')

        # Now send 2 consecutive approach frames to enter SLOW_APPROACH, then drop targets -> auto-resume cruise
        for _ in range(2):
            now[0] += 0.1
            v = self._make_vision(now, x_fruit=-60.0, depth_mm=None)
            frames.append(v)
            picker.step()
            frames.clear()
        self.assertEqual(picker.snapshot()['phase'], 'SLOWDOWN_STOP')
        now[0] += 0.1
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SLOW_APPROACH')

        # Advance past slow_no_target_timeout_s (1.5s) -> transitions to RESUME_STOP -> RESUMING -> SCANNING at 450mm/s
        now[0] += 1.6
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'RESUME_STOP')
        now[0] += 0.1
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'RESUMING')
        now[0] += 0.1
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SCANNING')
        self.assertEqual(hw.actions[-1][0], 'jog')
        self.assertEqual(hw.actions[-1][-1], 450)

    def test_settle_soft_cap_and_field_stream_outward_and_scout_fallback(self):
        import json
        import tempfile
        import time
        import field_stream

        # 1. Verify field_stream stroke_from_mark with outward_offsets
        st_reach = field_stream.stroke_from_mark(2, 307.0, math.radians(40.2),
                                                 outward=237.9, outward_offsets={1: 42.0, 2: 42.0})
        self.assertEqual(st_reach, 195.9)
        st_far = field_stream.stroke_from_mark(1, 345.0, math.radians(40.2),
                                               outward=368.8, outward_offsets={1: 42.0, 2: 42.0})
        self.assertEqual(st_far, 326.8)

        # 2. Verify load_scout_green_fallback freshness + score filter
        with tempfile.TemporaryDirectory() as td:
            pdir = Path(td)
            now_ep = time.time()
            (pdir / 'latest.json').write_text(json.dumps({
                'captured_at': now_ep,
                'targets': [
                    {'class_name': 'green_mango', 'confidence': 0.91, 'bbox': [414, 172, 468, 236]},
                    {'class_name': 'green_mango', 'confidence': 0.12, 'bbox': [10, 10, 40, 40]},
                ]
            }), encoding='utf8')
            outs = field_stream.load_scout_green_fallback(pdir, now_epoch=now_ep)
            self.assertEqual(len(outs), 1)
            self.assertEqual(outs[0]['box'], [414, 172, 468, 236])
            self.assertEqual(outs[0]['source'], 'scout_onnx')
            # Stale json (> 0.95 s) is ignored
            self.assertEqual(field_stream.load_scout_green_fallback(pdir, now_epoch=now_ep + 2.0), [])

        # 3. Verify DynamicJogPicker soft-caps 200 < stroke <= 208 mm to 200.0 mm in SETTLING
        now = [400.0]
        hw = SimChassis()
        picks = []
        picker = DynamicJogPicker(
            hw,
            lambda: self._make_vision(now, x_fruit=105.0, depth_mm=315.0, mark=2, stroke_mm=205.5),
            lambda m, st, ts: picks.append((m, st)) or {'status': 'done', 'message': '已摘下'},
            clock=lambda: now[0],
        )
        picker.start(direction='right', total_mm=1000, guide='auto', speed_mm_s=200, mode='pick')
        now[0] += 0.1
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'BRAKING')
        now[0] += 0.15
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SETTLING')
        for _ in range(4):
            now[0] += 0.15
            picker.step()
        self.assertEqual(picks, [(2, 200.0)])

    def test_waits_for_can_jog_after_slowdown_stop_and_post_stop_frame_ts(self):
        import struct
        import tempfile
        import field_pick_x5

        # 1. Verify field_pick_x5._wait_post_stop_frame_ts never places captured_at in the future
        with tempfile.TemporaryDirectory() as td:
            shm = Path(td) / 'rgb.bin'
            t_clk = [50.0]

            def adv_sleep(dt):
                t_clk[0] += dt
                # Write a real post-stop RGB frame header on second poll
                if t_clk[0] >= 50.015:
                    shm.write_bytes(field_pick_x5.RGB_HEADER.pack(10, t_clk[0] - 0.002, 640, 480))

            ts = field_pick_x5._wait_post_stop_frame_ts(
                50.0, timeout=0.2, shm_path=shm, clock=lambda: t_clk[0], sleep=adv_sleep
            )
            self.assertGreater(ts, 50.0)
            self.assertLessEqual(ts, t_clk[0])

            # Fallback path when shm is absent
            t_clk2 = [60.0]
            ts2 = field_pick_x5._wait_post_stop_frame_ts(
                60.0, timeout=0.0, shm_path=Path(td) / 'missing.bin',
                clock=lambda: t_clk2[0], sleep=lambda dt: t_clk2.__setitem__(0, t_clk2[0] + dt),
            )
            self.assertGreater(ts2, 60.0)
            self.assertLessEqual(ts2, t_clk2[0])

        # 2. Simulate real F407 behavior: STOPPED arrives while can_jog=False for 1.2 s
        now = [500.0]
        hw = SimChassis()
        can_jog_flag = [True]
        orig_snap = hw.snapshot

        def snap_with_delay():
            d = orig_snap()
            d['can_jog'] = can_jog_flag[0]
            return d

        hw.snapshot = snap_with_delay
        picks = []

        def gv():
            cs = picker._current_total_s_locked(hw.snapshot())
            xf = 105.0 - (500.0 - cs) * 0.77
            return self._make_vision(now, x_fruit=xf, depth_mm=290.0, mark=2, stroke_mm=175.0)

        picker = DynamicJogPicker(
            hw, gv, lambda m, st, ts: picks.append((m, st)) or {'status': 'done', 'message': '已摘下'},
            clock=lambda: now[0],
        )
        picker.start(direction='right', total_mm=1200, guide='auto', rear_mm=10, speed_mm_s=300, mode='pick')

        # Trigger 2 consecutive approach frames -> SLOWDOWN_STOP
        for ds in (250.0, 40.0, 40.0):
            now[0] += 0.25
            hw.advance(ds)
            picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SLOWDOWN_STOP')

        # Immediately after stop, can_jog becomes False for 1.2s (waiting for CAN1 [0, 0] & IDLE)
        can_jog_flag[0] = False
        for _ in range(6):
            now[0] += 0.2
            ph = picker.step()
            self.assertEqual(ph, 'SLOWDOWN_STOP')
        # traveled_mm must only accumulate leg_s_mm ONCE (330.0)
        self.assertAlmostEqual(picker.snapshot()['traveled_mm'], 330.0, places=1)

        # Now can_jog becomes True -> smoothly enters SLOW_APPROACH -> BRAKING -> SETTLING -> PICK -> DONE
        can_jog_flag[0] = True
        now[0] += 0.1
        self.assertEqual(picker.step(), 'SLOW_APPROACH')

        for _ in range(20):
            now[0] += 0.15
            hw.advance(15.0)
            if picker.step() == 'BRAKING':
                break
        self.assertEqual(picker.snapshot()['phase'], 'BRAKING')
        now[0] += 0.15
        self.assertEqual(picker.step(), 'SETTLING')
        for _ in range(12):
            now[0] += 0.15
            ph = picker.step()
            if ph == 'ALIGN_MICRO_JOG':
                hw.advance(float(hw.goal_mm))
                now[0] += 0.15
                picker.step()
            if ph == 'RESUMING':
                break
        self.assertEqual(picks, [(2, 175.0)])
        self.assertEqual(picker.snapshot()['phase'], 'RESUMING')
        now[0] += 0.1
        self.assertEqual(picker.step(), 'SCANNING')
        hw.advance(900.0)
        now[0] += 0.3
        self.assertEqual(picker.step(), 'DONE')

    def test_ridge_integration_arm_gate_and_direct_brake_within_25mm(self):
        from dynamic_jog_pick import _safe_rear_mm
        self.assertEqual(_safe_rear_mm('left', 100, 'ridge', 100, 10), 10)
        self.assertIsNone(_safe_rear_mm('left', 100, 'auto', 100, 10))

        now = [600.0]
        hw = SimChassis()
        arm_phase = ['IDLE']
        orig_snap = hw.snapshot

        def snap_ridge():
            d = orig_snap()
            d['ridge_jog_supported'] = True
            d['arm'] = {'fresh': True, 'phase': arm_phase[0]}
            d['laser'] = {'fresh': True, 'distance_mm': [68, 76, None, 600]}
            d['can_jog'] = True
            return d

        hw.snapshot = snap_ridge
        picks = []
        # Fruit at s=260 mm; test jumping within lead_mm+25mm -> direct BRAKING (skipping SLOWDOWN_STOP)
        def gv():
            cs = picker._current_total_s_locked(hw.snapshot())
            xf = 105.0 - (260.0 - cs) * 0.77
            return self._make_vision(now, x_fruit=xf, depth_mm=290.0, mark=2, stroke_mm=175.0)

        picker = DynamicJogPicker(
            hw, gv, lambda m, st, ts: picks.append((m, st)) or {'status': 'done', 'message': '已摘下'},
            clock=lambda: now[0],
        )
        picker.start(direction='right', total_mm=1000, guide='ridge', rear_mm=10, speed_mm_s=300, mode='pick')
        snap0 = picker.snapshot()
        self.assertEqual(snap0['ridge_status']['front_mm'], 68)
        self.assertEqual(snap0['ridge_status']['skew_mm'], 8)

        # Step 1 registers run (cs seen=0 -> ahead=200.2, streak=1); Step 2 advances into direct_brake (ahead=107.8 <= 99.7+25)
        now[0] += 0.2
        hw.advance(120.0)
        picker.step()
        self.assertEqual(picker.snapshot()['phase'], 'SCANNING')
        now[0] += 0.2
        hw.advance(0.0)
        self.assertEqual(picker.step(), 'BRAKING')

        # Settle -> requires alignment micro-jog, verify ridge + rearover 10 are preserved
        now[0] += 0.15
        self.assertEqual(picker.step(), 'SETTLING')
        for _ in range(4):
            now[0] += 0.15
            ph = picker.step()
            if ph == 'ALIGN_MICRO_JOG':
                break
        self.assertEqual(picker.snapshot()['phase'], 'ALIGN_MICRO_JOG')
        last_jog = [a for a in hw.actions if a[0] == 'jog'][-1]
        self.assertEqual(last_jog[3], 'ridge')
        self.assertEqual(last_jog[4], 10)

        # Complete alignment jog -> settle cleanly -> pick -> arm still retracting ('PICKING') blocks RESUMING!
        hw.advance(float(hw.goal_mm))
        now[0] += 0.15
        self.assertEqual(picker.step(), 'SETTLING')

        # Move simulated fruit right onto claw center so next settle executes pick
        def gv_aligned():
            return self._make_vision(now, x_fruit=105.0, depth_mm=290.0, mark=2, stroke_mm=175.0)
        picker.get_vision = gv_aligned

        def exec_with_busy_arm(m, st, ts):
            arm_phase[0] = 'PICKING'
            picks.append((m, st))
            return {'status': 'done', 'message': '已摘下'}
        picker.pick_executor = exec_with_busy_arm

        for _ in range(4):
            now[0] += 0.15
            ph = picker.step()
            if ph == 'RESUMING':
                break
        self.assertEqual(picks, [(2, 175.0)])
        self.assertEqual(picker.snapshot()['phase'], 'RESUMING')

        # While arm_phase == 'PICKING', RESUMING must wait rather than moving wheels!
        jogs_before = sum(1 for a in hw.actions if a[0] == 'jog')
        now[0] += 0.2
        self.assertEqual(picker.step(), 'RESUMING')
        self.assertEqual(sum(1 for a in hw.actions if a[0] == 'jog'), jogs_before)

        # Once arm finishes retracting (IDLE), RESUMING dispatches cruise jog!
        arm_phase[0] = 'IDLE'
        now[0] += 0.2
        self.assertEqual(picker.step(), 'SCANNING')
        self.assertEqual(sum(1 for a in hw.actions if a[0] == 'jog'), jogs_before + 1)

    def test_settling_handles_x5_vs_pc_monotonic_clock_offset(self):
        pc_now = [111400.0]
        x5_now = [17735.0]
        pc_cap = [111400.0]
        hw = SimChassis()
        picks = []

        def gv():
            v = self._make_vision(x5_now, x_fruit=105.0, depth_mm=290.0, mark=2, stroke_mm=175.0)
            v['pc_capture_monotonic_s'] = pc_cap[0]
            return v

        picker = DynamicJogPicker(
            hw, gv, lambda m, st, ts: picks.append((m, st)) or {'status': 'done', 'message': '已摘下'},
            clock=lambda: pc_now[0],
        )
        picker.start(direction='right', total_mm=1000, guide='auto', rear_mm=10, speed_mm_s=300, mode='pick')
        pc_now[0] += 0.15
        x5_now[0] += 0.15
        pc_cap[0] = pc_now[0]
        hw.advance(100.0)
        self.assertEqual(picker.step(), 'BRAKING')

        pc_now[0] += 0.15
        self.assertEqual(picker.step(), 'SETTLING')
        stopped_at = pc_now[0]

        # Pre-stop frame on PC monotonic clock must still be rejected even with newer X5 frame ts
        pc_now[0] += 0.15
        x5_now[0] += 0.15
        pc_cap[0] = stopped_at + 0.02
        self.assertEqual(picker.step(), 'SETTLING')
        self.assertEqual(picks, [])

        # Three post-stop frames on PC clock (while x5 capture_monotonic_s stays ~93665s smaller) trigger pick!
        for _ in range(3):
            pc_now[0] += 0.15
            x5_now[0] += 0.15
            pc_cap[0] = pc_now[0] - 0.01
            ph = picker.step()
        self.assertEqual(ph, 'RESUMING')
        self.assertEqual(picks, [(2, 175.0)])
        self.assertEqual(picker.snapshot()['picked_count'], 1)

    def test_default_overreach_executes_full_clamped_pick_and_row_scout_timing_fields(self):
        import row_scout
        # (a) Default DynamicJogPicker executes full clamped pick even when calculated stroke > 280 mm
        now = [500.0]
        hw = SimChassis()
        picks = []
        picker = DynamicJogPicker(
            hw,
            lambda: self._make_vision(now, x_fruit=105.0, depth_mm=410.0, mark=2, stroke_mm=310.0),
            lambda m, st, ts: picks.append((m, st)) or {'status': 'done', 'message': 'ok'},
            clock=lambda: now[0],
        )
        picker.start(direction='right', total_mm=1000, guide='auto', speed_mm_s=200, mode='pick')
        now[0] += 0.1
        self.assertEqual(picker.step(), 'BRAKING')
        now[0] += 0.15
        self.assertEqual(picker.step(), 'SETTLING')
        for _ in range(4):
            now[0] += 0.15
            picker.step()
        self.assertEqual(picks, [(2, 200.0)])

        # (b) row_scout grasp_error accepts +/-20 mm and overreach stroke > 200 mm is kept for planning
        import math
        jx = row_scout.jaw_x_for_depth(1, 260.0)
        self.assertTrue(math.isfinite(row_scout.grasp_error(1, 260.0, jx + 20.0)))
        sight = row_scout.Sighting((400, 100, 440, 150), 0.9, (jx, -10.0, 260.0), 250.0,
                                   None, None, None, 'unknown_height', math.radians(40.2))
        cont = row_scout.continuous_sighting(sight)
        self.assertNotEqual(cont.reason, 'out_of_reach')

    def test_row_scout_early_plan_horizon_and_station_depth_fallback(self):
        import math
        import tempfile
        import row_scout
        from x5_pick_link import RowMotion

        # (a) observed_stop finds a stop > 200 mm ahead on a single-frame prior (span=40)
        pt = (310.0, -22.0, 383.0)
        f = row_scout.Sighting((580, 140, 620, 200), 0.70, pt, 362.0, 2, 265.0, 105.0,
                               'unverified_grasp_window', math.radians(40.2))
        stop = row_scout.observed_stop(f, 1776.8, 1776.8, (-0.70, 0.0, 0.0, 0.0), 40.0, goal_mm=2500.0)
        self.assertIsNotNone(stop)
        self.assertGreater(stop - 1776.8, 200.0)

        # (b) Scout at station triggers link.pick after 2 consecutive BPU frames even with insufficient_support
        class FakeRowLink:
            def __init__(self, s_val):
                self.s_val = s_val
                self.picks = []

            def pose_at(self, at, run_id):
                return self.s_val

            def pick(self, run, token, mark, stroke, at, lift_deg=None):
                self.picks.append((run, token, mark, stroke))

        with tempfile.TemporaryDirectory() as td:
            clk = [100.0]
            link = FakeRowLink(549.0)
            scout = row_scout.Scout(link, Path(td), clock=lambda: clk[0], allow_prior=True)
            scout.event(RowMotion(1533, 0, 1000, 411, 120, 0.0, 1, 'scout', True, 99.8, goal_mm=2500))
            t = row_scout.Target(id=1, side='left', serial=row_scout.FRONT_CAMERA_SERIAL,
                                 first_s=411.0, mark=1, status='candidate', reason='reachable_on_route_prior',
                                 last_at=99.8, last_s=411.0, stop=550.0,
                                 camera_point_mm=(206.0, -47.8, 276.6), camera_x=206.0,
                                 surface=253.0, stroke=205.0, depth_source='measured')
            scout.journal.inventory.targets.append(t)
            scout.journal.begin(t)
            clk[0] = 101.0
            scout.event(RowMotion(1533, 1, 2000, 549, 0, 0.0, 1, 'station', True, 101.0, goal_mm=2500))

            for dt in (0.1, 0.2):
                clk[0] = 101.0 + dt
                report = {
                    'rgb_epoch': clk[0],
                    'status': 'observed',
                    'yolo_boxes': [{'xyxy': [432, 76, 503, 176], 'score': 0.90, 'range_status': 'insufficient_support'}],
                    'targets': [],
                }
                self.assertTrue(scout.frame(True, report, None))
            self.assertEqual(len(link.picks), 1)
            self.assertEqual(link.picks[0], (1533, 1, 1, 200.0))
            self.assertEqual(scout.journal.pending['pick_observation']['mode'], 'station_plan_fallback')


if __name__ == '__main__':
    unittest.main()

"""Unit tests for AdaptivePickController (impedance RL + GP-BO) and row_scout integration."""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "x5"))
from adaptive_pick_controller import AdaptivePickController, PARAM_SPECS
import row_scout
from row_scout import jaw_x_for_depth, set_adaptive_controller


class AdaptivePickControllerTests(unittest.TestCase):
    def tearDown(self):
        set_adaptive_controller(None)

    def test_4_regime_sigmoid_prior_and_launch_speed_bounds(self):
        ctrl = AdaptivePickController()
        # direction=+1 launch (< 350 mm) is slower than cruise
        vr_launch = abs(ctrl.prior_view_rate(1, 50.0))
        vr_cruise = abs(ctrl.prior_view_rate(1, 900.0))
        self.assertLess(vr_launch, 0.50)
        self.assertGreater(vr_cruise, 0.72)
        self.assertLess(ctrl.prior_view_rate(1, 100.0), 0.0)
        self.assertGreater(ctrl.prior_view_rate(-1, 100.0), 0.0)
        # Smooth transition at midpoint
        vr_mid = abs(ctrl.prior_view_rate(1, 380.0))
        self.assertAlmostEqual(vr_mid, 0.5 * (ctrl.params['vr_launch_pos'] + ctrl.params['vr_cruise_pos']), places=3)

        self.assertEqual(ctrl.speed_bounds(1, 100.0)[0], 0.20)
        self.assertEqual(ctrl.speed_bounds(-1, 200.0)[0], 0.40)
        self.assertEqual(ctrl.speed_bounds(-1, 900.0)[0], 0.50)

    def test_yaw_compensation_sign_and_clamping(self):
        ctrl = AdaptivePickController()
        # Positive dyaw shifts fruit to +x; compensation subtracts +shift
        cx = ctrl.compensate_yaw_x(100.0, 300.0, 20.0, 18.0)
        self.assertLess(cx, 100.0)
        expected_shift = 0.60 * 300.0 * math.radians(2.0)
        self.assertAlmostEqual(cx, 100.0 - expected_shift, places=3)

        # Extreme yaw outlier is clamped to +-30 mm shift
        cx_extreme = ctrl.compensate_yaw_x(100.0, 600.0, 50.0, 10.0)
        self.assertAlmostEqual(cx_extreme, 70.0, places=3)
        self.assertEqual(ctrl.compensate_yaw_x(100.0, 300.0, None, 18.0), 100.0)

    def test_overdamped_impedance_caps_step_and_converges_smoothly(self):
        with tempfile.TemporaryDirectory() as tmp:
            state_path = Path(tmp) / "adaptive_state.json"
            ctrl = AdaptivePickController(state_path)
            initial_vr = ctrl.params['vr_launch_pos']

            # Feed a run showing strong launch slip on Fruit #1 (eff_vr = 0.28)
            run_data = {
                'run_id': 1001,
                'direction': 1,
                'attempts': [{
                    'id': 1,
                    'mark': 2,
                    'action': 'pick',
                    'result': 'empty',
                    'result_reason': 'empty_grip_and_arm_returned',
                    'required_stroke_mm': 235.0,  # Overreach: must not falsely penalize jaw_x/stroke
                    'plan_observation': {'station_mm': 50.0, 'camera_point_mm': [260.0, 0.0, 350.0]},
                    'pick_observation': {'station_mm': 250.0, 'camera_x_mm': 204.0, 'jaw_x_mm': 155.0, 'dx_jaw_mm': -49.0},
                }],
            }
            for i in range(6):
                run_data['run_id'] = 1001 + i
                out = ctrl.update_from_run(run_data)
                self.assertIsNotNone(out)
                # Single-step delta must obey impedance max_step bound
                self.assertLessEqual(abs(out['deltas']['vr_launch_pos']), PARAM_SPECS['vr_launch_pos']['max_step'] + 1e-6)
                # Overreach empty pick must not drive jaw_x_bias_m2 or stroke_bias_mm away from 0
                self.assertAlmostEqual(ctrl.params['jaw_x_bias_m2'], 0.0, places=5)

            self.assertLess(ctrl.params['vr_launch_pos'], initial_vr)
            self.assertIsNotNone(ctrl.bo_last)
            self.assertGreaterEqual(ctrl.bo_last['samples'], 4)

            # Reload from persisted JSON verifies clean persistence
            reloaded = AdaptivePickController(state_path)
            self.assertAlmostEqual(reloaded.params['vr_launch_pos'], ctrl.params['vr_launch_pos'], places=4)
            self.assertEqual(reloaded.stats['runs'], 6)

    def test_jaw_x_bias_integration_and_dropout_safeguard_compatibility(self):
        ctrl = AdaptivePickController()
        base_x = jaw_x_for_depth(1, 270.0)
        ctrl.params['jaw_x_bias_m1'] = 6.5
        set_adaptive_controller(ctrl)
        biased_x = jaw_x_for_depth(1, 270.0)
        self.assertAlmostEqual(biased_x, base_x + 6.5, places=3)

        # Verify AdaptivePickController state round-trip preserves bounds
        ctrl.params['jaw_x_bias_m1'] = 999.0
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "s.json"
            p.write_text(json.dumps({'params': {'jaw_x_bias_m1': 999.0}}), encoding='utf-8')
            loaded = AdaptivePickController(p)
            self.assertEqual(loaded.params['jaw_x_bias_m1'], PARAM_SPECS['jaw_x_bias_m1']['bounds'][1])

    def test_per_direction_stop_offset_sign_and_impedance_cap(self):
        ctrl = AdaptivePickController()
        self.assertEqual(ctrl.stop_offset_mm(1), PARAM_SPECS['stop_offset_pos_mm']['prior'])
        self.assertEqual(ctrl.stop_offset_mm(-1), PARAM_SPECS['stop_offset_neg_mm']['prior'])
        self.assertEqual(ctrl.stop_offset_mm(0), 0.0)

        # Moving right (dir=-1) and stopping early (positive dx_jaw) increases stop_offset_neg_mm
        init_neg = ctrl.params['stop_offset_neg_mm']
        out_neg = ctrl.update_from_run({
            'run_id': 2001,
            'direction': -1,
            'attempts': [{
                'id': 1, 'mark': 2, 'action': 'pick', 'result': 'empty',
                'required_stroke_mm': 220.0,
                'plan_observation': {'station_mm': 900.0, 'camera_point_mm': [-60.0, 0.0, 350.0]},
                'pick_observation': {'mode': 'station', 'station_mm': 1220.0, 'camera_x_mm': 142.0, 'jaw_x_mm': 160.0, 'dx_jaw_mm': 18.0},
            }],
        })
        self.assertGreater(ctrl.params['stop_offset_neg_mm'], init_neg)
        self.assertLessEqual(abs(out_neg['deltas']['stop_offset_neg_mm']), PARAM_SPECS['stop_offset_neg_mm']['max_step'] + 1e-6)

        # Moving left (dir=+1) and overshooting (positive dx_jaw) decreases stop_offset_pos_mm
        init_pos = ctrl.params['stop_offset_pos_mm']
        out_pos = ctrl.update_from_run({
            'run_id': 2002,
            'direction': 1,
            'attempts': [{
                'id': 1, 'mark': 2, 'action': 'pick', 'result': 'empty',
                'required_stroke_mm': 220.0,
                'plan_observation': {'station_mm': 1100.0, 'camera_point_mm': [240.0, 0.0, 350.0]},
                'pick_observation': {'mode': 'station', 'station_mm': 1300.0, 'camera_x_mm': 145.0, 'jaw_x_mm': 161.0, 'dx_jaw_mm': 16.0},
            }],
        })
        self.assertLess(ctrl.params['stop_offset_pos_mm'], init_pos)
        self.assertLessEqual(abs(out_pos['deltas']['stop_offset_pos_mm']), PARAM_SPECS['stop_offset_pos_mm']['max_step'] + 1e-6)

    def test_ekf_depth_fused_station_fallback_and_early_replan(self):
        import tempfile
        from x5_pick_link import RowMotion

        class FakeLink:
            def __init__(self, s_val):
                self.s_val = s_val
                self.picks = []
                self.skips = []

            def pose_at(self, at, run_id):
                return self.s_val

            def pick(self, run, token, mark, stroke, at, lift_deg=None):
                self.picks.append((run, token, mark, round(stroke, 1)))

            def skip(self, run, token):
                self.skips.append((run, token))

        # Case 1: Fused fallback picks when |dx_fused| <= 24 mm and records camera_x_mm / dx_jaw_mm
        with tempfile.TemporaryDirectory() as td:
            clk = [100.0]
            link = FakeLink(550.0)
            scout = row_scout.Scout(link, Path(td), clock=lambda: clk[0], allow_prior=True)
            scout.event(RowMotion(1801, 0, 1000, 410, 120, 0.0, 1, 'scout', True, 99.8, goal_mm=2500))
            t = row_scout.Target(id=1, side='left', serial=row_scout.FRONT_CAMERA_SERIAL,
                                 first_s=410.0, mark=1, status='candidate', reason='reachable_on_route_prior',
                                 last_at=99.8, last_s=410.0, stop=550.0,
                                 camera_point_mm=(190.0, -48.0, 275.0), camera_x=190.0,
                                 surface=252.0, stroke=192.0, depth_source='measured')
            scout.journal.inventory.targets.append(t)
            scout.journal.begin(t)
            scout.ekf_depth[1] = (275.0, 252.0, 10.0)
            clk[0] = 101.0
            scout.event(RowMotion(1801, 1, 2000, 550, 0, 0.0, 1, 'station', True, 101.0, goal_mm=2500))
            # u_mid = 485 -> x_fused = (485 - 321.13) * 275 / 359.6 = 125.3 mm vs jaw_x(1,275)=130.9 -> dx = +5.6 mm
            for dt in (0.1, 0.2):
                clk[0] = 101.0 + dt
                report = {
                    'rgb_epoch': clk[0],
                    'status': 'observed',
                    'yolo_boxes': [{'xyxy': [450, 80, 520, 170], 'score': 0.85, 'range_status': 'insufficient_support'}],
                    'targets': [],
                }
                self.assertTrue(scout.frame(True, report, None))
            self.assertEqual(link.picks, [(1801, 1, 1, 192.0)])
            obs = scout.journal.pending['pick_observation']
            self.assertEqual(obs['mode'], 'station_plan_fallback')
            self.assertAlmostEqual(obs['ekf_z_mm'], 275.0, places=1)
            self.assertLess(abs(obs['dx_jaw_mm']), 10.0)

        # Case 2: Fused early-replan triggers when depth drops out and fruit is > 25 mm ahead
        with tempfile.TemporaryDirectory() as td:
            clk = [200.0]
            link = FakeLink(550.0)
            scout = row_scout.Scout(link, Path(td), clock=lambda: clk[0], allow_prior=True)
            scout.event(RowMotion(1802, 0, 1000, 410, 120, 0.0, -1, 'scout', True, 199.8, goal_mm=2500))
            t = row_scout.Target(id=1, side='left', serial=row_scout.FRONT_CAMERA_SERIAL,
                                 first_s=410.0, mark=1, status='candidate', reason='reachable_on_route_prior',
                                 last_at=199.8, last_s=410.0, stop=550.0,
                                 camera_point_mm=(-80.0, -48.0, 275.0), camera_x=-80.0,
                                 surface=252.0, stroke=192.0, depth_source='measured')
            scout.journal.inventory.targets.append(t)
            scout.journal.begin(t)
            scout.ekf_depth[1] = (275.0, 252.0, 10.0)
            clk[0] = 201.0
            scout.event(RowMotion(1802, 1, 2000, 550, 0, 0.0, -1, 'station', True, 201.0, goal_mm=2500))
            # Moving right (dir=-1): fruit at u_mid = 435 -> x_fused = 87.0 -> ahead_x = (87.0 - 130.9)*(-1) = +43.9 mm > 25 mm
            for dt in (0.1, 0.2):
                clk[0] = 201.0 + dt
                report = {
                    'rgb_epoch': clk[0],
                    'status': 'observed',
                    'yolo_boxes': [{'xyxy': [400, 80, 470, 170], 'score': 0.85, 'range_status': 'insufficient_support'}],
                    'targets': [],
                }
                self.assertTrue(scout.frame(True, report, None))
            self.assertEqual(link.picks, [])
            self.assertEqual(link.skips, [(1802, 1)])

    def test_detected_station_without_depth_picks_and_retries_explicit_rejection(self):
        import tempfile
        from x5_pick_link import RowMotion, RowReceipt, RowServo

        class Link:
            def __init__(self):
                self.picks=[]
                self.fine=[]

            def pose_at(self, at, run):
                return 1999.

            def servo_at(self, motion, now):
                return RowServo(motion.run_id,motion.target_id,motion.board_ms,2001,0,False,now,0,0)

            def servo_stop(self, motion, stop, at, *, fine, lean_mm):
                self.fine.append((motion.target_id,stop,fine))
                return True

            def pick(self, run, token, mark, stroke, at):
                self.picks.append((run,token,mark,stroke,at))

        with tempfile.TemporaryDirectory() as folder:
            clock=[21.]
            link=Link()
            scout=row_scout.Scout(link,Path(folder),clock=lambda:clock[0],allow_prior=True)
            scout.event(RowMotion(15,0,1000,1871,120,0.,1,'scout',True,20.8,2500))
            target=row_scout.Target(id=1,side='left',serial=row_scout.FRONT_CAMERA_SERIAL,first_s=1871,
                                    last_at=20.8,last_s=1871,mark=1,stop=2001.,box=(575,35,635,126),
                                    camera_point_mm=(247.,-86.,320.),surface=294.,stroke=257.9,depth_source='measured')
            scout.journal.inventory.targets.append(target)
            scout.journal.begin(target)
            scout.event(RowMotion(15,1,1200,1999,0,0.,1,'station',True,21.,2500))
            def frame(at):
                clock[0]=at
                return scout.frame(True,{'rgb_epoch':at,'status':'observed','targets':[],
                                         'yolo_boxes':[{'xyxy':[440,35,505,118],'score':.65,
                                                        'range_status':'insufficient_support'}]},None)
            self.assertTrue(frame(21.12))
            self.assertEqual(link.fine,[])
            self.assertEqual(link.picks[0][:4],(15,1,1,200.))
            self.assertEqual(scout.journal.pending['pick_depth_source'],'plan_fallback')
            scout.event(RowReceipt(15,1,'pick','not_ready',21.25))
            scout.event(RowMotion(15,1,1450,1999,0,0.,1,'station',True,21.26,2500))
            self.assertTrue(frame(21.28))
            self.assertEqual([p[:4] for p in link.picks],[(15,1,1,200.),(15,1,1,200.)])
            scout.event(RowReceipt(15,1,'pick','accepted',21.29))
            self.assertTrue(frame(21.31))
            self.assertEqual(len(link.picks),2)
            scout.event(RowReceipt(15,1,'query','success',21.32))
            self.assertEqual(scout.journal.attempts[-1]['result'],'success')

    def test_prepared_pick_completion_records_board_station_to_pick_time(self):
        import tempfile
        from x5_pick_link import RowMotion, RowReceipt

        class TimingLink:
            def frame_state_at(self, at, run):
                return {'board_ms':1220,'phase':'picking','pose_valid':True}

        with tempfile.TemporaryDirectory() as folder:
            scout=row_scout.Scout(TimingLink(),Path(folder),clock=lambda:9.)
            scout.event(RowMotion(16,0,1000,1900,110,0.,1,'scout',True,8.8,2500))
            target=row_scout.Target(id=1,side='left',serial=row_scout.FRONT_CAMERA_SERIAL,first_s=1900,
                                    last_at=8.8,last_s=1900,mark=2,stop=2000.,
                                    camera_point_mm=(220.,-13.,367.),surface=345.)
            scout.journal.inventory.targets.append(target)
            scout.journal.begin(target)
            scout.journal.pending['queued_observation']=dict(mode='prepared_station',depth_source='measured',
                                                            required_stroke_mm=191.,sent_stroke_mm=191.)
            scout.event(RowReceipt(16,1,'queue_pick','accepted',8.9))
            scout.event(RowReceipt(16,1,'pick','accepted',9.,1200,1200,191.))
            scout.event(RowMotion(16,1,1200,1998,0,0.,1,'picking',True,9.,2500))
            attempt=scout.journal.pending
            self.assertEqual(attempt['action'],'pick')
            self.assertEqual(attempt['board_pick_timing']['station_to_pick_ms'],0)
            self.assertEqual(attempt['pick_observation']['confirmed_station_mm'],1998)
            fruit=row_scout.Sighting((452,141,505,201),.8,(157.6,-13.,367.),345.,2,246.7,None,'reachable')
            scout._measure_pick_alignment(scout.journal,attempt,1998.,9.02,[fruit],None)
            self.assertEqual(attempt['post_stop_alignment']['board_frame_ms'],1220)
            self.assertEqual(attempt['post_stop_alignment']['source'],'measured')

    def test_station_fine_align_triggered_and_rejected_lean_does_not_starve_retarget(self):
        import tempfile
        from x5_pick_link import RowMotion, RowReceipt, RowServo

        class ServoLink:
            def __init__(self):
                self.retargets = []
                self.fines = []
                self.queues = []
                self.picks = []
                self.servo_obj = None

            def pose_at(self, at, run):
                return self._s

            def servo_at(self, motion, now):
                return self.servo_obj

            def servo_stop(self, motion, stop, at, *, fine, lean_mm):
                if fine:
                    self.fines.append((motion.target_id, stop))
                else:
                    self.retargets.append((motion.target_id, stop, lean_mm))
                return True

            def plan(self, run, token, stop, observed_s):
                pass

            def queue_pick(self, motion, mark, stroke, at):
                self.queues.append((motion.target_id, mark, round(stroke, 1)))
                return True

            def pick(self, run, token, mark, stroke, at):
                self.picks.append((run, token, mark, round(stroke, 1)))

        # 1) Rejected lean_mm>0 must not starve normal retarget, and >10mm station dx must trigger ROW_FINE
        with tempfile.TemporaryDirectory() as folder:
            clk = [30.0]
            link = ServoLink()
            link._s = 925.0
            scout = row_scout.Scout(link, Path(folder), clock=lambda: clk[0], allow_prior=True)
            def obs_frame(at, cx_mm, z_mm):
                clk[0] = at
                u_mid = 321.13 + cx_mm * row_scout.FRONT_FOCAL_PX / z_mm
                return {
                    'rgb_epoch': at, 'status': 'observed', 'targets': [],
                    'yolo_boxes': [{'xyxy': [u_mid - 30., 60., u_mid + 30., 150.], 'score': .9,
                                    'range_status': 'measured',
                                    'surface_optical_z_mm': z_mm,
                                    'surface_camera_mm': (cx_mm, -80.0, z_mm)}],
                }
            # Pre-seed an active target matching obs_frame's scale (~1.07008) along slope -0.8
            scale = 1.0 + 0.42 * (60.0 / row_scout.FRONT_FOCAL_PX)
            z_surf = 278.0
            def pt_at(cx):
                return (cx * scale, -80.0 * scale, z_surf * scale)
            u900 = 321.13 + 201.0 * row_scout.FRONT_FOCAL_PX / z_surf
            target = row_scout.Target(
                id=1, side='left', serial=row_scout.FRONT_CAMERA_SERIAL,
                first_s=880, last_at=29.90, last_s=900, mark=1, status='candidate',
                stop=1000., box=(u900 - 30., 60., u900 + 30., 150.),
                camera_point_mm=pt_at(201.0), camera_x=201.0 * scale,
                surface=z_surf, stroke=202.0, depth_source='measured',
                view_rate=(-0.80, 0.0, 0.0, 0.0), view_fit_span_mm=20.0,
            )
            scout.event(RowMotion(17, 0, 990, 900, 120, 0., 1, 'scout', True, 29.90, 2500))
            scout.journal.inventory.targets.append(target)
            scout.journal.begin(target)
            stop0 = 1000
            # Trigger lean_mm request first (stroke ~202 > LIMIT_MM-2=198, |predicted_dx| > 10 -> no queue_pick)
            link._s = 925.0
            link.servo_obj = RowServo(17, 1, 1250, stop0, 0, False, 30.15, 0, 0, True)
            scout.event(RowMotion(17, 1, 1250, 925, 120, 0., 1, 'approach', True, 30.15, 2500))
            scout.frame(True, obs_frame(30.15, 182.3, z_surf), None)
            self.assertEqual(len(link.retargets), 1)
            self.assertGreater(link.retargets[0][2], 0)
            self.assertEqual(link.queues, [])  # |predicted_dx| > 10 mm -> must not queue pick
            # F407 rejects non-zero lean_mm
            scout.event(RowReceipt(17, 1, 'retarget', 'not_ready', 30.18))
            self.assertTrue(scout.lean_rejected)
            # Subsequent approach frames along same slope need retargeting (lean_mm=0) without starvation
            link._s = 945.0
            link.servo_obj = RowServo(17, 1, 1300, stop0, 0, False, 30.30, 0, 0, True)
            scout.event(RowMotion(17, 1, 1300, 945, 120, 0., 1, 'approach', True, 30.30, 2500))
            scout.frame(True, obs_frame(30.30, 167.3, z_surf), None)
            link._s = 965.0
            link.servo_obj = RowServo(17, 1, 1400, stop0, 0, False, 30.45, 0, 0, True)
            scout.event(RowMotion(17, 1, 1400, 965, 120, 0., 1, 'approach', True, 30.45, 2500))
            scout.frame(True, obs_frame(30.45, 152.3, z_surf), None)
            self.assertGreaterEqual(len(link.retargets), 2)
            self.assertEqual(link.retargets[-1][2], 0)
            # Now enter station with |dx| > 10 mm -> must trigger ROW_FINE instead of immediate blind PICK
            link._s = 1000.0
            link.servo_obj = RowServo(17, 1, 1500, stop0, 0, False, 30.80, 0, 0, True)
            scout.event(RowMotion(17, 1, 1500, 1000, 0, 0., 1, 'station', True, 30.80, 2500))
            scout.frame(True, obs_frame(30.90, 150.0, z_surf), None)
            self.assertEqual(len(link.fines), 1)
            self.assertEqual(link.picks, [])


if __name__ == '__main__':
    unittest.main()

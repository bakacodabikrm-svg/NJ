"""Dynamic lateral-jog pick state machine driven by YOLO26n + motor(+200 mm) jaw reference."""
from collections import deque
import math
from statistics import median
import threading
import time


TERMINAL_PHASES = {'IDLE', 'DONE', 'ABORTED', 'ERROR'}


def _safe_rear_mm(direction, mm, guide, speed_mm_s, rear_mm):
    if rear_mm is None:
        return None
    if guide == 'ridge' or mm > 1000 or (speed_mm_s is not None and speed_mm_s > 100):
        return int(rear_mm)
    return None


class DynamicJogPicker:
    """Coordinate manual-jog cruise, YOLO26n target tracking, braking, alignment, and ID1/3/5 picking."""

    def __init__(self, chassis, get_vision, pick_executor, *, clock=time.monotonic):
        self.chassis = chassis
        self.get_vision = get_vision
        self.pick_executor = pick_executor
        self.clock = clock
        self.lock = threading.RLock()

        # Tunable motion / vision tolerances
        self.slip_scale = 0.77
        self.approach_speed_mm_s = 100
        self.approach_confirm_frames = 2
        self.slow_no_target_timeout_s = 1.5
        self.slow_max_creep_mm = 520.0
        self.scan_overtravel_grace_mm = 600.0
        self.settle_cap_grace_mm = 600.0
        self.align_tol_mm = 15.0
        self.max_align_attempts = 2
        self.min_fruit_sep_mm = 90.0
        self.settle_frames_needed = 3
        self.blind_escort_u_ahead_px = 80.0
        self.max_total_timeout_s = 90.0

        self._session = self._empty_session()
        self._abort_flag = False
        self._pick_future = None

    def _empty_session(self):
        return {
            'phase': 'IDLE',
            'mode': 'pick',
            'direction': 'right',
            'total_mm': 0,
            'guide': 'auto',
            'rear_mm': None,
            'cruise_speed_mm_s': None,
            'active_speed_mm_s': None,
            'jaw_offset_mm': 184.4,
            'jaw_x_mm': 105.0,
            'motor_x_mm': -79.4,
            'traveled_mm': 0.0,
            'leg_goal_mm': 0,
            'prev_jog_run_id': None,
            'leg_seen_run': False,
            'leg_s_mm': 0.0,
            'stop_settled': False,
            'started_at': 0.0,
            'phase_since': 0.0,
            'stopped_at': 0.0,
            'slow_started_s': 0.0,
            'slow_last_seen_at': 0.0,
            'approach_streak': 0,
            'align_attempts': 0,
            'handled_stations': [],
            'overtravel_streak': 0,
            'stationary_samples': [],
            'last_vision_ts': -1.0,
            'last_target': None,
            'picked_count': 0,
            'aligned_count': 0,
            'skipped_count': 0,
            'last_message': '待机，勾选后点左移/右移/2.2米启动自动动态抓取',
            'events': deque(maxlen=12),
            'align_dir': None,
            'align_mm': 0,
        }

    def _log(self, msg):
        self._session['last_message'] = msg
        self._session['events'].appendleft({'at': round(time.time(), 1), 'msg': msg})

    def is_active(self):
        with self.lock:
            return self._session['phase'] not in TERMINAL_PHASES

    def snapshot(self):
        with self.lock:
            s = self._session
            hw = self.chassis.snapshot()
            laser = ((hw.get('laser') or {}).get('distance_mm') or [None, None])[:2]
            f_mm, b_mm = laser[0], laser[1]
            arm = hw.get('arm') or {}
            return {
                'active': s['phase'] not in TERMINAL_PHASES,
                'phase': s['phase'],
                'mode': s['mode'],
                'direction': s['direction'],
                'total_mm': s['total_mm'],
                'traveled_mm': round(self._current_total_s_locked(hw), 1),
                'jaw_offset_mm': s['jaw_offset_mm'],
                'motor_x_mm': s['motor_x_mm'],
                'jaw_x_mm': s['jaw_x_mm'],
                'picked_count': s['picked_count'],
                'aligned_count': s['aligned_count'],
                'skipped_count': s['skipped_count'],
                'last_target': s['last_target'],
                'last_message': s['last_message'],
                'events': list(s['events']),
                'ridge_status': {
                    'guide': s['guide'],
                    'front_mm': f_mm,
                    'rear_mm': b_mm,
                    'min_gap_mm': min(f_mm, b_mm) if (f_mm is not None and b_mm is not None) else None,
                    'skew_mm': abs(f_mm - b_mm) if (f_mm is not None and b_mm is not None) else None,
                    'can_jog': hw.get('can_jog'),
                    'arm_phase': arm.get('phase') if arm.get('fresh') else None,
                },
            }

    def _current_total_s_locked(self, hw):
        s = self._session
        route = hw.get('route') or {}
        if (s['leg_seen_run'] and route.get('fresh') and route.get('kind') == 'jog'
                and (s['prev_jog_run_id'] is None or route.get('jog_run_id') != s['prev_jog_run_id'])):
            return s['traveled_mm'] + abs(float(route.get('s_mm') or 0.0))
        return s['traveled_mm'] + s['leg_s_mm']

    def _apply_motor_offset(self, target_or_vision):
        s = self._session
        offset = float(s['jaw_offset_mm'])
        mref = (target_or_vision or {}).get('motor_ref') or {}
        if 'motor_x_mm' in mref:
            s['motor_x_mm'] = float(mref['motor_x_mm'])
            s['jaw_x_mm'] = round(s['motor_x_mm'] + offset, 1)

    def _adjust_target(self, target, vision):
        self._apply_motor_offset(vision)
        jaw_x = self._session['jaw_x_mm']
        out = dict(target)
        pt = out.get('camera_center_mm')
        if pt is not None:
            dx = round(jaw_x - float(pt[0]), 1)
            out['dx_jaw_mm'] = dx
        return out

    def start(self, *, direction, total_mm, guide='auto', rear_mm=None, speed_mm_s=None,
              mode='pick', jaw_offset_mm=184.4):
        if direction not in ('left', 'right'):
            raise ValueError('自动动态抓取仅支持 left 或 right 横移方向')
        if mode not in ('pick', 'align'):
            raise ValueError('动态抓取模式须为 pick 或 align')
        if not (100.0 <= float(jaw_offset_mm) <= 300.0):
            raise ValueError('爪子相对电机偏移应在 100~300 mm')
        now = self.clock()
        with self.lock:
            if self._session['phase'] not in TERMINAL_PHASES:
                raise RuntimeError('自动动态抓取正在运行中，请先停止当前任务')
            hw = self.chassis.snapshot()
            prev_run = (hw.get('route') or {}).get('jog_run_id')
            self._abort_flag = False
            self._pick_future = None
            self._session = self._empty_session()
            s = self._session
            s.update({
                'phase': 'SCANNING',
                'mode': mode,
                'direction': direction,
                'total_mm': int(total_mm),
                'guide': guide,
                'rear_mm': int(rear_mm) if rear_mm is not None else None,
                'cruise_speed_mm_s': int(speed_mm_s) if speed_mm_s is not None else None,
                'active_speed_mm_s': int(speed_mm_s) if speed_mm_s is not None else None,
                'jaw_offset_mm': float(jaw_offset_mm),
                'jaw_x_mm': round(s['motor_x_mm'] + float(jaw_offset_mm), 1),
                'leg_goal_mm': int(total_mm),
                'prev_jog_run_id': prev_run,
                'started_at': now,
                'phase_since': now,
            })
            self._log(f'启动动态{"抓取" if mode == "pick" else "对位试车"}: {direction} {total_mm} mm (爪偏 +{jaw_offset_mm:.0f} mm)')

        safe_rear = _safe_rear_mm(direction, int(total_mm), guide, speed_mm_s, rear_mm)
        receipt = self.chassis.jog(direction, int(total_mm), guide, rear_mm=safe_rear, speed_mm_s=speed_mm_s)
        if receipt is not None:
            receipt.result()
        return f'已启动动态{"抓取" if mode == "pick" else "对位试车"} {direction} {total_mm} mm'

    def abort(self, reason='操作员停车'):
        with self.lock:
            self._abort_flag = True
            if self._session['phase'] not in TERMINAL_PHASES:
                self._session['phase'] = 'ABORTED'
                self._session['phase_since'] = self.clock()
                self._log(f'已中止: {reason}')

    def _issue_stop(self):
        receipt = self.chassis.stop()
        if receipt is not None:
            receipt.result()

    def _issue_jog(self, direction, mm, guide, speed_mm_s, rear_mm):
        safe_rear = _safe_rear_mm(direction, mm, guide, speed_mm_s, rear_mm)
        receipt = self.chassis.jog(direction, int(mm), guide, rear_mm=safe_rear, speed_mm_s=speed_mm_s)
        if receipt is not None:
            receipt.result()

    def _chassis_ready_for_jog(self, hw):
        return bool((hw or {}).get('can_jog', True))

    def _arm_ready_for_resume(self, hw):
        arm = (hw or {}).get('arm') or {}
        if not arm.get('fresh'):
            return True
        return arm.get('phase') == 'IDLE'

    def _align_guide_and_rear(self, hw, s):
        if s.get('guide') == 'ridge' and (hw or {}).get('ridge_jog_supported', True):
            return 'ridge', s.get('rear_mm')
        return 'auto', None

    def _effective_slip_scale(self, hw=None):
        scale_info = (hw or {}).get('scale') or {}
        key = 'left_milli' if self._session.get('direction') == 'left' else 'right_milli'
        milli = scale_info.get(key)
        if milli is not None:
            try:
                milli_f = float(milli)
                if 200.0 < milli_f < 950.0:
                    return min(1.0, self.slip_scale * 1000.0 / milli_f)
            except (TypeError, ValueError):
                pass
        return self.slip_scale

    def _is_handled(self, est_station):
        return any(abs(est_station - st) < self.min_fruit_sep_mm for st in self._session['handled_stations'])

    def _select_target(self, vision, current_total_s, *, slip_scale=None):
        if not vision:
            return None
        targets = vision.get('targets') or []
        if not targets:
            return None
        slip = float(self.slip_scale if slip_scale is None else slip_scale)
        sign = 1.0 if self._session['direction'] == 'right' else -1.0
        best = None
        for raw_t in targets:
            t = self._adjust_target(raw_t, vision)
            dx = t.get('dx_jaw_mm')
            du = t.get('du_jaw_px')
            if dx is not None:
                ahead = sign * dx
                est_s = current_total_s + ahead / slip
                if self._is_handled(est_s):
                    continue
                if ahead < -45.0:
                    continue
                cand = (0 if ahead >= -10.0 else 1, abs(ahead), ahead, est_s, t)
            elif du is not None:
                u_ahead = sign * du
                est_s = current_total_s + max(0.0, u_ahead * 0.5)
                if self._is_handled(est_s) or u_ahead < -40.0:
                    continue
                cand = (2, abs(u_ahead), None, est_s, t)
            else:
                continue
            if best is None or cand < best:
                best = cand
        return best

    def _leg_finished_or_stopped(self, hw, now):
        s = self._session
        route = hw.get('route') or {}
        if not route.get('fresh') or route.get('kind') != 'jog':
            return False, None
        run_id = route.get('jog_run_id')
        state = route.get('state')
        if s['prev_jog_run_id'] is None or run_id != s['prev_jog_run_id']:
            if state in ('RUN', 'STOPPING', 'DONE', 'STOPPED'):
                s['leg_seen_run'] = True
                s['leg_s_mm'] = abs(float(route.get('s_mm') or 0.0))
        if not s['leg_seen_run']:
            return False, None
        if state in ('DONE', 'STOPPED'):
            ws = hw.get('wheel_status') or {}
            rpm = ws.get('rpm') or []
            if not ws.get('fresh') or len(rpm) != 4 or all(r is not None and abs(r) <= 1 for r in rpm):
                return True, state
            if now - s['phase_since'] > 1.5:
                return True, state
        return False, state

    def step(self):
        """Advance state machine by one tick. Called from workbench worker or unit tests."""
        with self.lock:
            if self._abort_flag or self._session['phase'] in TERMINAL_PHASES:
                return self._session['phase']
            now = self.clock()
            s = self._session
            if now - s['started_at'] > self.max_total_timeout_s:
                s['phase'] = 'ERROR'
                self._log('动态抓取总时长超时，已保护退出')
                return s['phase']

            phase = s['phase']
            hw = self.chassis.snapshot()
            vision = self.get_vision()

        # Outside lock so stop() never waits on serial/SSH I/O
        if phase in ('SCANNING', 'SLOW_APPROACH'):
            action = None
            with self.lock:
                done_leg, leg_state = self._leg_finished_or_stopped(hw, now)
                curr_s = self._current_total_s_locked(hw)
                if done_leg:
                    s['traveled_mm'] += s['leg_s_mm']
                    s['leg_s_mm'] = 0.0
                    s['leg_seen_run'] = False
                    if phase == 'SLOW_APPROACH':
                        rem = round(s['total_mm'] - s['traveled_mm'])
                        if rem < 25:
                            s['phase'] = 'DONE'
                            self._log(f'动态横移完成 ({s["traveled_mm"]:.0f}/{s["total_mm"]} mm), 已采 {s["picked_count"]}, 跳过 {s["skipped_count"]}')
                            return s['phase']
                        s['phase'] = 'RESUMING'
                        s['phase_since'] = now
                        return s['phase']
                    s['phase'] = 'DONE'
                    self._log(f'动态横移完成 ({s["traveled_mm"]:.0f}/{s["total_mm"]} mm), 已采 {s["picked_count"]}, 跳过 {s["skipped_count"]}')
                    return s['phase']

                eff_slip = self._effective_slip_scale(hw)
                v_ts = float((vision or {}).get('capture_monotonic_s') or -1.0)
                if vision and v_ts > s['last_vision_ts']:
                    s['last_vision_ts'] = v_ts
                    sel = self._select_target(vision, curr_s, slip_scale=eff_slip)
                    if not sel:
                        s['overtravel_streak'] = 0
                        s['approach_streak'] = 0
                        s['last_target'] = None
                    else:
                        _, _, ahead, est_s, t = sel
                        s['last_target'] = {
                            'mark': t.get('mark'),
                            'depth_mm': t.get('depth_mm'),
                            'stroke_mm': t.get('stroke_mm'),
                            'dx_jaw_mm': t.get('dx_jaw_mm'),
                            'u_center_px': t.get('u_center_px'),
                            'reason': t.get('reason'),
                        }

                        # Case 1: Depth missing (e.g., left stereo blind zone)
                        if t.get('depth_mm') is None:
                            s['overtravel_streak'] = 0
                            if phase == 'SLOW_APPROACH':
                                s['slow_last_seen_at'] = now
                            sign = 1.0 if s['direction'] == 'right' else -1.0
                            u_ahead = sign * float(t.get('du_jaw_px') or 999.0)
                            active_spd = s['active_speed_mm_s'] or 300
                            if u_ahead > self.blind_escort_u_ahead_px:
                                if active_spd > self.approach_speed_mm_s and phase == 'SCANNING':
                                    s['approach_streak'] += 1
                                    if s['approach_streak'] >= self.approach_confirm_frames:
                                        s['approach_streak'] = 0
                                        s['phase'] = 'SLOWDOWN_STOP'
                                        s['phase_since'] = now
                                        self._log('盲区检出无深度绿果，降速护送进入右测距区')
                                        action = ('stop', None)
                                else:
                                    s['approach_streak'] = 0
                            elif -25.0 <= u_ahead <= 28.0:
                                s['approach_streak'] = 0
                                s['phase'] = 'BRAKING'
                                s['phase_since'] = now
                                s['align_attempts'] = 0
                                self._log('无深度目标已抵爪心线，停车复测深度')
                                action = ('stop', None)
                            else:
                                s['approach_streak'] = 0
                        else:
                            # Case 2: Measured depth available
                            stroke = t.get('stroke_mm')
                            if stroke is not None and (stroke > 200.0 + self.scan_overtravel_grace_mm or stroke < 0.0):
                                s['approach_streak'] = 0
                                s['overtravel_streak'] += 1
                                if s['overtravel_streak'] >= 2 and ahead is not None and ahead <= 90.0:
                                    s['handled_stations'].append(est_s)
                                    s['skipped_count'] += 1
                                    s['overtravel_streak'] = 0
                                    self._log(f'过远果跳过 (需 {stroke:.1f} mm > {200.0 + self.scan_overtravel_grace_mm:.0f} mm, mark={t.get("mark")})')
                            else:
                                s['overtravel_streak'] = 0
                                if phase == 'SLOW_APPROACH':
                                    s['slow_last_seen_at'] = now
                                can_vy = ((hw.get('drive') or {}).get('feedback_mm_s') or [0, 0])[1]
                                v_est = max(80.0, abs(float(can_vy)) * eff_slip)
                                lead_mm = max(18.0, v_est * 0.16 + (v_est ** 2) / 850.0)
                                active_spd = s['active_speed_mm_s'] or 300
                                direct_brake = lead_mm + (25.0 if phase == 'SCANNING' else 0.0)
                                if ahead is not None and ahead <= direct_brake and ahead >= -35.0:
                                    s['approach_streak'] = 0
                                    s['phase'] = 'BRAKING'
                                    s['phase_since'] = now
                                    s['align_attempts'] = 0
                                    self._log(f'目标抵近爪心 (ahead={ahead:.1f}mm, lead={lead_mm:.1f}mm)，触发制动')
                                    action = ('stop', None)
                                elif ahead is not None and active_spd > 150 and phase == 'SCANNING' and direct_brake < ahead <= lead_mm + 165.0:
                                    s['approach_streak'] += 1
                                    if s['approach_streak'] >= self.approach_confirm_frames:
                                        s['approach_streak'] = 0
                                        s['phase'] = 'SLOWDOWN_STOP'
                                        s['phase_since'] = now
                                        self._log(f'前方 {ahead:.1f} mm 发现绿果，切入 100 mm/s 观察逼近')
                                        action = ('stop', None)
                                else:
                                    s['approach_streak'] = 0

                if action is None and phase == 'SLOW_APPROACH':
                    creep_mm = curr_s - s['slow_started_s']
                    no_target_s = now - s['slow_last_seen_at']
                    if no_target_s >= self.slow_no_target_timeout_s or creep_mm >= self.slow_max_creep_mm:
                        s['phase'] = 'RESUME_STOP'
                        s['phase_since'] = now
                        s['approach_streak'] = 0
                        why = f'爬行已达 {creep_mm:.0f} mm' if creep_mm >= self.slow_max_creep_mm else f'{no_target_s:.1f} s 未见有效目标'
                        self._log(f'低速逼近结束（{why}），停车恢复巡航速度')
                        action = ('stop', None)

            if action and action[0] == 'stop':
                try:
                    self._issue_stop()
                except (OSError, RuntimeError, ValueError) as exc:
                    with self.lock:
                        s['phase'] = 'ERROR'
                        self._log(f'减速/制动指令发送失败: {exc}')
            return self._session['phase']

        if phase in ('SLOWDOWN_STOP', 'RESUME_STOP'):
            with self.lock:
                if not s['stop_settled']:
                    done_leg, _ = self._leg_finished_or_stopped(hw, now)
                    if not done_leg:
                        if now - s['phase_since'] > 6.0:
                            s['phase'] = 'ERROR'
                            self._log('减速/恢复停车等待超时')
                        return s['phase']
                    s['traveled_mm'] += s['leg_s_mm']
                    s['leg_s_mm'] = 0.0
                    s['leg_seen_run'] = False
                    s['stop_settled'] = True
                rem = round(s['total_mm'] - s['traveled_mm'])
                if rem < 25:
                    s['stop_settled'] = False
                    s['phase'] = 'DONE'
                    self._log(f'到达总行程终点，已采 {s["picked_count"]}, 跳过 {s["skipped_count"]}')
                    return s['phase']
                if not self._chassis_ready_for_jog(hw):
                    if now - s['phase_since'] > 7.5:
                        s['phase'] = 'ERROR'
                        self._log('等待底盘待机回报超时')
                    return s['phase']
                if phase == 'RESUME_STOP':
                    s['stop_settled'] = False
                    s['phase'] = 'RESUMING'
                    s['phase_since'] = now
                    return s['phase']
                prev_phase_since = s['phase_since']
                prev_run = (hw.get('route') or {}).get('jog_run_id')
                s['stop_settled'] = False
                s['prev_jog_run_id'] = prev_run
                s['leg_seen_run'] = False
                s['leg_s_mm'] = 0.0
                s['leg_goal_mm'] = rem
                s['active_speed_mm_s'] = self.approach_speed_mm_s
                s['slow_started_s'] = s['traveled_mm']
                s['slow_last_seen_at'] = now
                s['phase'] = 'SLOW_APPROACH'
                s['phase_since'] = now
                direction, guide, rear_mm = s['direction'], s['guide'], s['rear_mm']
            try:
                self._issue_jog(direction, rem, guide, self.approach_speed_mm_s, rear_mm)
            except (OSError, RuntimeError, ValueError) as exc:
                with self.lock:
                    if isinstance(exc, RuntimeError) and now - prev_phase_since < 6.5:
                        s['phase'] = 'SLOWDOWN_STOP'
                        s['phase_since'] = prev_phase_since
                        s['stop_settled'] = True
                        return 'SLOWDOWN_STOP'
                    s['phase'] = 'ERROR'
                    self._log(f'低速逼近指令发送失败: {exc}')
            return self._session['phase']

        if phase in ('BRAKING', 'ALIGN_MICRO_JOG'):
            with self.lock:
                done_leg, _ = self._leg_finished_or_stopped(hw, now)
                if not done_leg:
                    if now - s['phase_since'] > 6.0:
                        s['phase'] = 'ERROR'
                        self._log('停车制动超时')
                    return s['phase']
                if phase == 'ALIGN_MICRO_JOG':
                    signed = s['leg_s_mm'] if s['align_dir'] == s['direction'] else -s['leg_s_mm']
                    s['traveled_mm'] += signed
                else:
                    s['traveled_mm'] += s['leg_s_mm']
                s['leg_s_mm'] = 0.0
                s['leg_seen_run'] = False
                s['stop_settled'] = False
                s['phase'] = 'SETTLING'
                s['phase_since'] = now
                s['stopped_at'] = now
                s['stationary_samples'] = []
            return 'SETTLING'

        if phase == 'SETTLING':
            do_action = None
            with self.lock:
                if len(s['stationary_samples']) < self.settle_frames_needed and now - s['stopped_at'] > 3.5:
                    s['handled_stations'].append(s['traveled_mm'])
                    s['skipped_count'] += 1
                    s['phase'] = 'RESUMING'
                    s['phase_since'] = now
                    self._log('停稳后未收齐有效深度复核帧，跳过继续前行')
                    return 'RESUMING'

                v_ts = float((vision or {}).get('capture_monotonic_s') or -1.0)
                pc_ts = (vision or {}).get('pc_capture_monotonic_s')
                after_stop = (float(pc_ts) >= s['stopped_at'] + 0.08) if pc_ts is not None else (now >= s['stopped_at'] + 0.08)
                if vision and v_ts > s['last_vision_ts'] and after_stop:
                    s['last_vision_ts'] = v_ts
                    sel = self._select_target(vision, s['traveled_mm'], slip_scale=self._effective_slip_scale(hw))
                    if sel and sel[4].get('depth_mm') is not None:
                        s['stationary_samples'].append(sel[4])

                if len(s['stationary_samples']) < self.settle_frames_needed:
                    return 'SETTLING'

                samples = s['stationary_samples'][-self.settle_frames_needed:]
                marks = [x.get('mark') for x in samples if x.get('mark') in (1, 2)]
                strokes = [x.get('stroke_mm') for x in samples if x.get('stroke_mm') is not None]
                dxs = [x.get('dx_jaw_mm') for x in samples if x.get('dx_jaw_mm') is not None]
                if len(marks) != len(samples) or len(set(marks)) != 1 or len(strokes) != len(samples) or len(dxs) != len(samples):
                    s['handled_stations'].append(s['traveled_mm'])
                    s['skipped_count'] += 1
                    s['phase'] = 'RESUMING'
                    s['phase_since'] = now
                    self._log('停稳静帧果位/深度不稳定，跳过继续前行')
                    return 'RESUMING'

                mark = marks[0]
                stroke = round(float(median(strokes)), 1)
                err_x = float(median(dxs))
                if stroke > 200.0 + self.settle_cap_grace_mm or stroke < 0.0:
                    s['handled_stations'].append(s['traveled_mm'])
                    s['skipped_count'] += 1
                    s['phase'] = 'RESUMING'
                    s['phase_since'] = now
                    self._log(f'停稳复核超程 ({stroke:.1f} mm)，跳过')
                    return 'RESUMING'
                pick_stroke = min(200.0, stroke)
                shortfall_mm = round(max(0.0, stroke - 200.0), 1)
                front_mm = ((hw.get('laser') or {}).get('distance_mm') or [None])[0]
                lean_needed = 0
                if shortfall_mm > 0 and front_mm is not None:
                    headroom = max(0, int(front_mm) - 20)
                    lean_needed = max(0, min(80, headroom, int(round(shortfall_mm + 5.0))))
                cap_note = f' (试抓封顶 200.0 mm, 原估 {stroke:.1f} mm, 差 {shortfall_mm:.1f} mm)' if stroke > 200.0 else ''

                if abs(err_x) > self.align_tol_mm:
                    if abs(err_x) <= 180.0 and s['align_attempts'] < self.max_align_attempts:
                        if not self._chassis_ready_for_jog(hw):
                            if now - s['phase_since'] > 6.5:
                                s['handled_stations'].append(s['traveled_mm'])
                                s['skipped_count'] += 1
                                s['phase'] = 'RESUMING'
                                s['phase_since'] = now
                                self._log('对位前等待底盘待机超时，跳过继续前行')
                                return 'RESUMING'
                            return 'SETTLING'
                        prev_phase_since = s['phase_since']
                        corr_dir = 'right' if err_x > 0 else 'left'
                        corr_mm = max(20, min(180, round(abs(err_x) / self._effective_slip_scale(hw))))
                        prev_run = (hw.get('route') or {}).get('jog_run_id')
                        s['prev_jog_run_id'] = prev_run
                        s['leg_seen_run'] = False
                        s['leg_s_mm'] = 0.0
                        s['leg_goal_mm'] = corr_mm
                        s['align_dir'] = corr_dir
                        s['align_mm'] = corr_mm
                        s['align_attempts'] += 1
                        s['phase'] = 'ALIGN_MICRO_JOG'
                        s['phase_since'] = now
                        align_guide, align_rear = self._align_guide_and_rear(hw, s)
                        self._log(f'对位微调 #{s["align_attempts"]}: 偏差 {err_x:+.1f} mm -> {corr_dir} {corr_mm} mm')
                        do_action = ('jog', corr_dir, corr_mm, align_guide, align_rear)
                    else:
                        s['handled_stations'].append(s['traveled_mm'])
                        s['skipped_count'] += 1
                        s['phase'] = 'RESUMING'
                        s['phase_since'] = now
                        self._log(f'横向对位偏差过大 ({err_x:+.1f} mm)，跳过')
                        return 'RESUMING'
                else:
                    # Aligned cleanly within +/-15 mm of claw center!
                    s['handled_stations'].append(s['traveled_mm'])
                    if s['mode'] == 'align':
                        s['aligned_count'] += 1
                        s['phase'] = 'RESUMING'
                        s['phase_since'] = now
                        self._log(f'试车对位完成: 果{mark}, 所需伸出 {pick_stroke:.1f} mm{cap_note}, 偏差 {err_x:+.1f} mm')
                        return 'RESUMING'
                    s['phase'] = 'PICKING'
                    s['phase_since'] = now
                    if isinstance(s.get('last_target'), dict):
                        s['last_target'] = {**s['last_target'], 'shortfall_mm': shortfall_mm, 'lean_needed_mm': lean_needed}
                    lean_note = ''
                    if lean_needed > 0 and hw.get('lean_supported') and hasattr(self.chassis, 'set_lean'):
                        try:
                            self.chassis.set_lean(lean_needed)
                            lean_note = f' · 已申请靠垄 {lean_needed} mm'
                        except (OSError, RuntimeError, ValueError):
                            lean_note = f' · 建议靠垄 {lean_needed} mm'
                    elif lean_needed > 0:
                        lean_note = f' · 建议靠垄 {lean_needed} mm'
                    if stroke > 200.0:
                        self._log(f'试抓超程果(需 {stroke:.1f} mm, 封顶 {pick_stroke:.1f} mm, 差 {shortfall_mm:.1f} mm{lean_note})，执行果{mark}')
                    else:
                        self._log(f'停稳对正 (偏差 {err_x:+.1f} mm)，执行果{mark} 伸出 {pick_stroke:.1f} mm{cap_note} 抓取')
                    do_action = ('pick', mark, pick_stroke, v_ts)

            if do_action and do_action[0] == 'jog':
                _, corr_dir, corr_mm, align_guide, align_rear = do_action
                try:
                    self._issue_jog(corr_dir, corr_mm, align_guide, self.approach_speed_mm_s, align_rear)
                except (OSError, RuntimeError, ValueError) as exc:
                    with self.lock:
                        if isinstance(exc, RuntimeError) and now - prev_phase_since < 6.0:
                            s['align_attempts'] = max(0, s['align_attempts'] - 1)
                            s['phase'] = 'SETTLING'
                            s['phase_since'] = prev_phase_since
                            return 'SETTLING'
                        s['phase'] = 'ERROR'
                        self._log(f'对位微调发送失败: {exc}')
            elif do_action and do_action[0] == 'pick':
                _, mark, stroke, cap_ts = do_action
                try:
                    res = self.pick_executor(mark, stroke, cap_ts)
                except Exception as exc:
                    res = {'status': 'error', 'message': f'抓取调用异常: {exc}'}
                with self.lock:
                    if self._abort_flag:
                        return self._session['phase']
                    status = (res or {}).get('status', 'error')
                    msg = (res or {}).get('message', status)
                    self._log(msg)
                    if status == 'done':
                        s['picked_count'] += 1
                    elif status == 'fault':
                        s['phase'] = 'ERROR'
                        return 'ERROR'
                    s['phase'] = 'RESUMING'
                    s['phase_since'] = self.clock()
            return self._session['phase']

        if phase == 'RESUMING':
            with self.lock:
                rem = round(s['total_mm'] - s['traveled_mm'])
                if rem < 25:
                    s['phase'] = 'DONE'
                    self._log(f'动态横移完成 ({s["traveled_mm"]:.0f}/{s["total_mm"]} mm), 已采 {s["picked_count"]}, 对位 {s["aligned_count"]}, 跳过 {s["skipped_count"]}')
                    return 'DONE'
                if not self._chassis_ready_for_jog(hw) or not self._arm_ready_for_resume(hw):
                    if now - s['phase_since'] > 6.5:
                        s['phase'] = 'ERROR'
                        self._log('恢复巡航前等待底盘/机械臂待机超时')
                    return s['phase']
                prev_phase_since = s['phase_since']
                prev_run = (hw.get('route') or {}).get('jog_run_id')
                s['prev_jog_run_id'] = prev_run
                s['leg_seen_run'] = False
                s['leg_s_mm'] = 0.0
                s['leg_goal_mm'] = rem
                s['active_speed_mm_s'] = s['cruise_speed_mm_s']
                s['phase'] = 'SCANNING'
                s['phase_since'] = now
                direction, guide, speed, rear_mm = s['direction'], s['guide'], s['cruise_speed_mm_s'], s['rear_mm']
                self._log(f'继续剩余横移 {direction} {rem} mm')
            try:
                self._issue_jog(direction, rem, guide, speed, rear_mm)
            except (OSError, RuntimeError, ValueError) as exc:
                with self.lock:
                    if isinstance(exc, RuntimeError) and now - prev_phase_since < 6.0:
                        s['phase'] = 'RESUMING'
                        s['phase_since'] = prev_phase_since
                        return 'RESUMING'
                    s['phase'] = 'ERROR'
                    self._log(f'恢复横移发送失败: {exc}')
            return self._session['phase']

        return phase

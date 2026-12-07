"""Local wireless harvesting workbench. Only operator button requests issue control commands."""
import base64
from collections import OrderedDict, deque
from contextlib import ExitStack
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from itertools import groupby
import math
import os
from pathlib import Path
import secrets
import socket
import subprocess
import threading
import time
from urllib.parse import urlsplit
import webbrowser

from field_learning import DATA, HERE, QUIET, Learning, load, save
from field_capture_link import CaptureLink
from field_policy import evaluate_window, fit_cycle_times
from field_control_learning import ControlLearner, record_steps
from field_shuttle_score import ADAPTIVE_TARGET_MS, rank_legs, retarget_prior_score
from dynamic_jog_pick import DynamicJogPicker
from wireless_chassis import WirelessChassis, chassis_ports, upper_fault_message

PORT = 8769
URL = f'http://127.0.0.1:{PORT}'
WEB = HERE/'field_web'
FRONT_MOUNT_CONFIG = HERE/'front_camera_mount.json'
STATIC_PICK_DIR = Path(r'D:\NJ\capture_data\static_picks')
CLAW_LENGTH_MM = 240.0
UPPER_AXES_META = {
    1: '左组升降 (57步进)',
    2: '另一轴升降 (57步进)',
    3: '左组伸缩 (42步进)',
    4: '右组伸缩 (42步进)',
    5: '左组夹爪 (28步进)',
    6: '右组夹爪 (28步进·停用)',
}


def _decode_upper_flags(flags):
    """Format CAN2 drive status bits for operator telemetry."""
    if flags is None:
        return '未知'
    parts = [
        '已使能' if (flags & 0x01) else '未使能',
        '已到位' if (flags & 0x02) else '未到位',
    ]
    if flags & 0x04:
        parts.append('堵转')
    if flags & 0x08:
        parts.append('堵转保护')
    return ' / '.join(parts)


def _estimate_stroke_from_depth(mark, depth_mm, config_path=FRONT_MOUNT_CONFIG):
    """Convert optical-axis fruit surface depth (mm) into ID3 extension stroke (mm)."""
    if int(mark) not in (1, 2):
        raise ValueError('果位须为上果 (1) 或下果 (2)')
    if type(depth_mm) not in (int, float) or not 100.0 <= float(depth_mm) <= 800.0:
        raise ValueError('果面光轴深度须在 100～800 mm 之间')
    tilt_deg = 40.2
    offsets = {'1': 42.0, '2': 42.0}
    try:
        cfg = json.loads(Path(config_path).read_text(encoding='utf-8'))
        if isinstance(cfg, dict):
            if cfg.get('tilt_deg') is not None:
                tilt_deg = float(cfg['tilt_deg'])
            if isinstance(cfg.get('outward_offsets_mm'), dict):
                offsets.update({str(k): float(v) for k, v in cfg['outward_offsets_mm'].items()})
    except (OSError, ValueError, TypeError):
        pass
    outward_mm = float(depth_mm) * math.cos(math.radians(tilt_deg))
    offset_mm = float(offsets.get(str(int(mark)), 42.0))
    stroke_mm = round(outward_mm - offset_mm, 1)
    reach_mm = round(stroke_mm + CLAW_LENGTH_MM, 1)
    return {
        'mark': int(mark),
        'depth_mm': round(float(depth_mm), 1),
        'tilt_deg': round(tilt_deg, 1),
        'offset_mm': round(offset_mm, 1),
        'stroke_mm': stroke_mm,
        'reach_mm': reach_mm,
        'in_range': 0.0 <= stroke_mm <= 200.0,
    }


def _run_x5_pick_stdin(mark, stroke_mm, *, runner=subprocess.run, script_path=HERE/'field_pick_x5.py'):
    """Execute field_pick_x5.py on X5 via SSH stdin to avoid bash quoting issues."""
    source = Path(script_path).read_text(encoding='utf-8')
    remote_cmd = f'python3 -u - --mark {int(mark)} --stroke {float(stroke_mm):.1f}'
    cmd = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=4', 'rdk-x5', remote_cmd]
    try:
        proc = runner(cmd, input=source, capture_output=True, text=True,
                      encoding='utf-8', timeout=38, creationflags=QUIET)
    except (OSError, subprocess.SubprocessError) as exc:
        return {'ok': False, 'status': 'error', 'message': f'SSH 执行 X5 抓取失败: {exc}'}
    lines = [line.strip() for line in (proc.stdout or '').splitlines() if line.strip().startswith('{')]
    if lines:
        try:
            return json.loads(lines[-1])
        except ValueError:
            pass
    detail = (proc.stderr or proc.stdout or '').strip()[:200]
    return {'ok': False, 'status': 'error', 'message': f'X5 抓取返回异常: {detail or "无输出"}'}

def record_jog_load(samples,root=DATA):
    if not samples:
        return
    folder=root/'telemetry'
    folder.mkdir(parents=True,exist_ok=True)
    for run,rows in groupby(samples,key=lambda row:row['run_id']):
        with (folder/f'jog-{run}.load.jsonl').open('a',encoding='utf8') as out:
            for row in rows:
                out.write(json.dumps(row)+'\n')


class OperatorControls:
    """Only arbitrate explicit motion clicks; telemetry, disk and training use other locks."""
    NAMES = {'start', 'stop', 'jog', 'forward', 'train-loop', 'torque'}
    MAX_AGE_S = 2.5

    def __init__(self, chassis, vision_online, clock=time.monotonic, previous_trials=None, *,
                 on_stop=None, dynamic_picker=None):
        self.chassis = chassis
        self.vision_online = vision_online
        self.clock = clock
        self.lock = threading.Lock()
        self.generation = 0
        self.previous_trials = previous_trials
        self.on_stop = on_stop
        self.dynamic_picker = dynamic_picker

    def snapshot(self):
        with self.lock:
            hw = self.chassis.snapshot()
            if not hw.get('trials') and self.previous_trials:
                hw=dict(hw,trials=self.previous_trials)
            ticket = dict(generation=self.generation, connection=hw['connection_epoch'], at=self.clock())
            snap = dict(chassis=hw, ticket=ticket, x5=self.vision_online())
            if self.dynamic_picker is not None:
                snap['auto_pick'] = self.dynamic_picker.snapshot()
            return snap

    def submit(self, name, body):
        with self.lock:
            if name=='stop':
                # Invalidate even when idle or disconnected. A delayed HTTP start can
                # otherwise arrive after stop and create a new journey from idle.
                self.generation += 1
                if self.on_stop is not None:
                    self.on_stop('操作员点击停车')
                receipt=self.chassis.stop()
            else:
                t = body.get('ticket')
                if not isinstance(t,dict) or type(t.get('at')) not in (float,int) or not (
                        0 <= self.clock()-t['at'] <= self.MAX_AGE_S
                        and t.get('generation') == self.generation
                        and t.get('connection') == self.chassis.snapshot()['connection_epoch']):
                    raise ValueError('动作请求已过期或已被停车取消，请按当前状态重新操作')
                self.generation += 1
                if name=='start':
                    if not self.vision_online():
                        raise RuntimeError('X5 已离线，巡采未启动')
                    receipt=self.chassis.start()
                elif name=='jog' and body.get('auto_pick') is True and body.get('auto_pick_mode')=='align':
                    if not self.vision_online():
                        raise RuntimeError('X5 视觉离线，无法启动对位试车')
                    if self.dynamic_picker is None:
                        raise RuntimeError('对位试车控制器未就绪')
                    msg = self.dynamic_picker.start(
                        direction=body.get('direction'),
                        total_mm=body.get('mm'),
                        guide=body.get('guide', 'auto'),
                        rear_mm=body.get('rear_mm'),
                        speed_mm_s=body.get('speed_mm_s'),
                        mode='align',
                        jaw_offset_mm=float(body.get('jaw_offset_mm', 200.0)),
                    )
                    return dict(message=msg, generation=self.generation)
                elif name=='jog':
                    settings = {}
                    if 'speed_mm_s' in body:
                        settings['speed_mm_s'] = body['speed_mm_s']
                    if body.get('auto_pick') is True:
                        if body.get('auto_pick_mode','pick')!='pick':
                            raise ValueError('动态动作须为 pick 或 align')
                        settings['auto_pick'] = True
                    receipt=self.chassis.jog(body.get('direction'),body.get('mm'),body.get('guide','auto'),
                                             rear_mm=body.get('rear_mm'),**settings)
                elif name=='torque':
                    receipt=self.chassis.set_torque_current(body.get('ma'))
                elif name=='forward':
                    receipt=self.chassis.calibrate_forward()
                elif name=='train-loop':
                    settings = {}
                    if body.get('adaptive') is True:
                        settings.update(adaptive=True, prior=self.previous_trials)
                    receipt=self.chassis.train(body.get('rear_mm'),scored=True,yaw_cdeg=body.get('yaw_cdeg'),**settings)
                else:
                    raise ValueError('未知动作')
            generation=self.generation
        # A stop must be able to invalidate starts while a different HTTP
        # thread awaits its UART write. The receipt belongs to this click.
        message=receipt.result() if receipt is not None else self.chassis.snapshot()['last_action']
        return dict(message=message,generation=generation)


class Workbench:
    def __init__(self):
        self.token = secrets.token_urlsafe(32)
        self.lock = threading.RLock()
        self.capture = CaptureLink()
        env_port = os.environ.get('MANGO_DAP_PORT')
        ports = chassis_ports()
        self.chassis = WirelessChassis(
            port=env_port or (ports[0] if len(ports) == 1 else 'COM18'),
            capture_event=self.capture.publish,
            auto_discover=not env_port,
        )
        self.learning = Learning()
        self.control_learner = ControlLearner()
        self.cycle_times = fit_cycle_times()
        self.frames = OrderedDict()
        self.last_sample = {}
        self.samples = None
        self.sample_revision = 0
        self.frozen = None
        self.vision = {}
        self.frame_id = None
        self.last_vision = self.last_link = 0
        files=sorted((DATA/'ridge_training').glob('*/summary.json'),reverse=True)
        last_trial=load(files[0]) if files else None
        if last_trial and last_trial.get('result')=='training':
            last_trial=dict(last_trial,result='interrupted')
        if last_trial and last_trial.get('adaptive') and last_trial.get('target_ms')==ADAPTIVE_TARGET_MS:
            reports=[retarget_prior_score(r,ADAPTIVE_TARGET_MS) for r in last_trial.get('reports',[])]
            if reports:
                last_trial=dict(last_trial,reports=reports,ranking=rank_legs(reports))
        # The workbench uses this controller for alignment trials only.
        self.dynamic_picker = DynamicJogPicker(self.chassis, self._latest_vision, pick_executor=None)
        self._pick_runner = _run_x5_pick_stdin
        self._error_log = deque(maxlen=50)
        self._error_seq = 0
        self._seen_error_keys = {}
        self.static_pick_dir = STATIC_PICK_DIR
        self.static_pick = {
            'busy': False,
            'state': 'idle',
            'mark': None,
            'stroke_mm': None,
            'message': '待机，可选择果位直接抓取或手动填写外伸毫米数',
            'at': None,
            'last_record_dir': None,
            'saved_count': 0,
            'events': deque(maxlen=20),
        }
        self._static_thread = None
        self.upper_axes = {}
        self.upper_scan = {
            'running': False,
            'current_node': None,
            'message': '点击上方按钮读取上层 CAN2 电机（ID1～ID6）',
            'at': None,
        }
        self._upper_thread = None
        self.controls = OperatorControls(self.chassis, lambda: bool(self.last_link and time.monotonic()-self.last_link<4),
                                         previous_trials=last_trial, on_stop=self._handle_operator_stop,
                                         dynamic_picker=self.dynamic_picker)
        self.runs = load(DATA/'runs.json', {})
        self.motion = load(DATA/'motion.json', {})
        self.jogs = load(DATA/'jogs.json', {})
        self.current_jog = None
        self.closed = threading.Event()
        self.capture_thread = threading.Thread(target=self.capture.run, args=(self.closed,), daemon=True)
        self.capture_thread.start()
        for fn in (self.stream_loop, self.telemetry_loop, self.alignment_loop):
            threading.Thread(target=fn, daemon=True).start()

    def _handle_operator_stop(self, reason):
        self.dynamic_picker.abort(reason)
        with self.lock:
            if self.static_pick.get('busy'):
                self._static_log('已发送紧急停车，等待 X5 / F407 停机回读')

    def _static_log(self, msg):
        self.static_pick['message'] = msg
        self.static_pick['at'] = round(time.time(), 1)
        self.static_pick['events'].appendleft({'at': self.static_pick['at'], 'msg': msg})

    def _record_error(self, source, message, *, code='', level='error', dedup_key=None):
        now_wall = round(time.time(), 1)
        with self.lock:
            if dedup_key:
                prev_entry, prev_ts = self._seen_error_keys.get(dedup_key, (None, 0.0))
                if prev_entry is not None and time.monotonic() - prev_ts < 10.0 and prev_entry in self._error_log:
                    prev_entry['count'] += 1
                    prev_entry['last_at'] = now_wall
                    prev_entry['message'] = message
                    self._seen_error_keys[dedup_key] = (prev_entry, time.monotonic())
                    return prev_entry
            self._error_seq += 1
            entry = {
                'id': self._error_seq,
                'at': now_wall,
                'last_at': now_wall,
                'source': source,
                'code': str(code or ''),
                'level': level,
                'message': str(message),
                'count': 1,
            }
            self._error_log.appendleft(entry)
            if dedup_key:
                self._seen_error_keys[dedup_key] = (entry, time.monotonic())
            return entry

    def _sync_runtime_errors(self, hw, now):
        active = []
        hw = hw or {}
        if hw.get('error'):
            msg = f"无线串口异常: {hw['error']}"
            active.append({'source': '无线串口', 'code': 'uart_error', 'level': 'error', 'message': msg})
            self._record_error('无线串口', msg, code='uart_error', dedup_key=f"uart:{hw['error']}")
        fault = hw.get('fault') or {}
        if fault.get('fresh') and fault.get('cause'):
            ds = fault.get('drive_sample') or {}
            extra = f" (flags=0x{ds['flags']:02X}, {ds.get('rpm')} rpm)" if ds.get('flags') is not None else ''
            msg = f"底盘轮 ID{fault.get('id') or '?'} {fault['cause']} ({fault.get('frame') or fault.get('op') or ''}){extra}"
            active.append({'source': '底盘 CAN1', 'code': str(fault['cause']), 'level': 'error', 'message': msg})
            self._record_error('底盘 CAN1', msg, code=str(fault['cause']),
                               dedup_key=f"fault:{fault.get('run_id')}:{fault.get('id')}:{fault.get('board_ms')}:{fault['cause']}")
        rf = hw.get('row_fault') or {}
        if rf.get('fresh') and rf.get('reason'):
            msg = f"巡采/上层故障 (run={rf.get('run_id')}, arm={rf.get('arm') or '?'}): {rf['reason']}"
            active.append({'source': '巡采/上层', 'code': str(rf['reason']), 'level': 'error', 'message': msg})
            self._record_error('巡采/上层', msg, code=str(rf['reason']),
                               dedup_key=f"row_fault:{rf.get('run_id')}:{rf.get('phase')}:{rf.get('arm')}:{rf['reason']}")
        route = hw.get('route') or {}
        r_reason = route.get('reason')
        if route.get('fresh') and route.get('state') == 'STOPPED' and r_reason not in ('', None, 'IDLE', 'END', 'UART', 'KEY STOP'):
            rid = route.get('jog_run_id') or route.get('run_id') or ''
            msg = f"底盘异常停机 ({r_reason}, s={route.get('s_mm')} mm)"
            active.append({'source': '底盘运动', 'code': str(r_reason), 'level': 'error', 'message': msg})
            self._record_error('底盘运动', msg, code=str(r_reason),
                               dedup_key=f"route_stop:{route.get('kind')}:{rid}:{r_reason}")
        arm = hw.get('arm') or {}
        upper_fault = upper_fault_message(arm)
        if upper_fault:
            code = 'BUS_VOLTAGE' if arm.get('voltage_id') else arm['phase']
            active.append({'source': '上层机械臂', 'code': code, 'level': 'error', 'message': upper_fault})
            self._record_error('上层机械臂', upper_fault, code=code,
                               dedup_key=f"arm:{arm.get('job') or arm.get('last_job')}:{code}")
        last_action = str(hw.get('last_action') or '')
        if any(tag in last_action for tag in ('REFUSED', '超时', '中断', '未知')):
            active.append({'source': '底盘指令', 'code': 'command_error', 'level': 'warn', 'message': last_action})
            self._record_error('底盘指令', last_action, code='command_error', level='warn',
                               dedup_key=f"act:{last_action}")
        with self.lock:
            x5_online = bool(self.last_link and now - self.last_link < 4)
            sp = dict(self.static_pick)
            us = dict(self.upper_scan)
            capture_obj = getattr(self, 'capture', None)
        ap = self.dynamic_picker.snapshot() if getattr(self, 'dynamic_picker', None) is not None else {}
        if ap.get('phase') == 'ERROR':
            msg = f"动态对位/抓取异常: {ap.get('last_message') or 'ERROR'}"
            active.append({'source': '动态抓取', 'code': 'auto_pick_error', 'level': 'error', 'message': msg})
            self._record_error('动态抓取', msg, code='auto_pick_error', dedup_key=f"ap:{msg}")
        if sp.get('state') == 'error':
            active.append({'source': '静态抓取', 'code': 'static_pick_error', 'level': 'error', 'message': sp.get('message') or '静态抓取失败'})
        if capture_obj is not None:
            cap = capture_obj.snapshot()
            if cap.get('state') == 'error':
                msg = f"随车录像异常: {cap.get('reason') or 'error'}"
                active.append({'source': '随车录像', 'code': str(cap.get('reason') or 'error'), 'level': 'warn', 'message': msg})
                self._record_error('随车录像', msg, code=str(cap.get('reason') or 'error'), level='warn',
                                   dedup_key=f"cap:{cap.get('folder')}:{cap.get('reason')}")
        if not x5_online:
            active.append({'source': 'X5 视觉', 'code': 'x5_offline', 'level': 'warn', 'message': 'X5 无线视频/控制链路当前离线'})
        if us.get('message') and '失败' in str(us.get('message')):
            active.append({'source': '上层电机', 'code': 'upper_warn', 'level': 'warn', 'message': us['message']})
        with self.lock:
            return {'active': active, 'recent': list(self._error_log), 'count': len(active)}

    def _static_snapshot(self):
        with self.lock:
            sp = dict(self.static_pick)
            sp['events'] = list(self.static_pick['events'])
            return sp

    def _latest_frame_bundle(self):
        with self.lock:
            frames = getattr(self, 'frames', None)
            frame_id = getattr(self, 'frame_id', None)
            if frames:
                if frame_id in frames:
                    raw_jpg, vis, dep = frames[frame_id]
                    return frame_id, raw_jpg, vis, dep
                last_key = next(reversed(frames))
                raw_jpg, vis, dep = frames[last_key]
                return last_key, raw_jpg, vis, dep
            return None, None, getattr(self, 'vision', None), None

    @staticmethod
    def _write_frame_bundle(folder, prefix, bundle):
        fid, raw_jpg, vis, dep = bundle
        folder.mkdir(parents=True, exist_ok=True)
        rgb_file = depth_file = None
        if raw_jpg:
            rgb_file = f'{prefix}_rgb.jpg'
            (folder / rgb_file).write_bytes(raw_jpg)
        if dep:
            depth_file = f'{prefix}_depth.png'
            (folder / depth_file).write_bytes(dep)
        return {'frame_id': fid, 'rgb_file': rgb_file, 'depth_file': depth_file, 'vision': vis}

    @staticmethod
    def _write_json_safe(path, obj):
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix('.tmp')
        tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=2, default=str), encoding='utf8')
        os.replace(tmp, path)

    def _start_static_pick(self, mark, stroke_mm=None):
        if isinstance(mark, bool) or not isinstance(mark, (int, float)) or int(mark) not in (1, 2):
            raise ValueError('请选择上果 (1) 或下果 (2)')
        mark_i = int(mark)
        with self.lock:
            if self.static_pick.get('busy'):
                raise RuntimeError('静态抓取正在执行中，请等待当前动作结束或点紧急停车')
            if self.dynamic_picker is not None and self.dynamic_picker.is_active():
                raise RuntimeError('动态抓取/对位正在运行中，请先点击停止')
            now = time.monotonic()
            if not (self.last_link and now - self.last_link < 4):
                raise RuntimeError('X5 未在线，无法下发静态抓取')
            hw = self.chassis.snapshot()
            route = hw.get('route') or {}
            if route.get('fresh') and route.get('state') in ('RUN', 'STOPPING'):
                raise RuntimeError('底盘正在移动，静态抓取须在底盘完全静止后执行')
            vision = self._latest_vision()
            targets = (vision or {}).get('targets') or []
            match = next((t for t in targets if t.get('mark') == mark_i and t.get('stroke_mm') is not None), None)
            if match is None:
                match = next((t for t in targets if t.get('stroke_mm') is not None), None)
            manual_override = stroke_mm not in (None, '')
            requested_stroke = None
            resolved_stroke = None
            if manual_override:
                try:
                    requested_stroke = float(stroke_mm)
                    resolved_stroke = requested_stroke
                except (TypeError, ValueError):
                    raise ValueError('外伸长度须为数值 (0～200 mm)') from None
            elif match is not None:
                resolved_stroke = min(200.0, float(match['stroke_mm']))
            if resolved_stroke is None:
                raise RuntimeError('当前画面未测得有效外伸量，请等待有效深度或手动填写毫米数')
            if not 0.0 <= resolved_stroke <= 200.0:
                raise ValueError(f'外伸量 {resolved_stroke:.1f} mm 超出 0～200 mm 安全范围')
            resolved_stroke = round(resolved_stroke, 1)
            laser = hw.get('laser') or {}
            dist = laser.get('distance_mm') or []
            valid = laser.get('valid') or []
            laser_fresh = bool(laser.get('fresh'))
            front_laser = round(float(dist[0]), 1) if laser_fresh and len(dist) > 0 and len(valid) > 0 and valid[0] and dist[0] is not None else None
            rear_laser = round(float(dist[1]), 1) if laser_fresh and len(dist) > 1 and len(valid) > 1 and valid[1] and dist[1] is not None else None
            imu = hw.get('imu') or {}
            yaw_deg = round(float(imu['yaw_deg']), 2) if imu.get('fresh') and imu.get('valid') and imu.get('yaw_deg') is not None else None
            outward_mm = round(float(match['outward_mm']), 1) if match and match.get('outward_mm') is not None else None
            depth_mm = round(float(match['depth_mm']), 1) if match and match.get('depth_mm') is not None else None
            height_mm = round(float(match['height_mm']), 1) if match and match.get('height_mm') is not None else None
            before_bundle = self._latest_frame_bundle()
            started_wall = datetime.now()
            started_ts = time.time()
            pick_id = f"{started_wall.strftime('%Y%m%d_%H%M%S_%f')[:18]}_m{mark_i}_{resolved_stroke:.1f}mm"
            base_dir = Path(getattr(self, 'static_pick_dir', STATIC_PICK_DIR))
            pick_dir = base_dir / pick_id
            record = {
                'pick_id': pick_id,
                'started_at': started_wall.isoformat(timespec='milliseconds'),
                'mark': mark_i,
                'requested_stroke_mm': requested_stroke,
                'resolved_stroke_mm': resolved_stroke,
                'manual_override': manual_override,
                'front_laser_mm': front_laser,
                'rear_laser_mm': rear_laser,
                'yaw_deg': yaw_deg,
                'depth_mm': depth_mm,
                'outward_mm': outward_mm,
                'height_mm': height_mm,
                'matched_target': dict(match) if match is not None else None,
                'chassis_before': dict(hw),
                'before': None,
                'status': 'running',
            }
            try:
                record['before'] = self._write_frame_bundle(pick_dir, 'before', before_bundle)
                self._write_json_safe(pick_dir / 'record.json', record)
            except Exception:
                pass
            diag_parts = []
            if front_laser is not None:
                diag_parts.append(f'前激光 {front_laser:g} mm')
            if yaw_deg is not None:
                diag_parts.append(f'偏航 {yaw_deg:.1f}°')
            if outward_mm is not None:
                diag_parts.append(f'3D外伸 {outward_mm:.1f} mm')
            diag_note = f'（{" / ".join(diag_parts)}；等待 X5 / F407 完成）' if diag_parts else '（等待 X5 / F407 完成）'
            self.static_pick.update(
                busy=True, state='running', mark=mark_i, stroke_mm=resolved_stroke,
                front_laser_mm=front_laser, rear_laser_mm=rear_laser, yaw_deg=yaw_deg,
                outward_mm=outward_mm, depth_mm=depth_mm,
            )
            self._static_log(f'下发静态抓取: 果{mark_i} 伸出 {resolved_stroke:.1f} mm{diag_note}')

        def worker():
            try:
                res = self._pick_runner(mark_i, resolved_stroke)
            except Exception as exc:
                res = {'ok': False, 'status': 'error', 'message': f'静态抓取线程异常: {exc}'}
            status = (res or {}).get('status', 'error')
            ok = bool((res or {}).get('ok')) or status == 'done'
            msg = (res or {}).get('message') or f'果{mark_i} 伸出 {resolved_stroke:.1f} mm -> {status}'
            finished_wall = datetime.now()
            duration_s = round(time.time() - started_ts, 2)
            after_bundle = self._latest_frame_bundle()
            hw_after = self.chassis.snapshot()
            saved_ok = False
            try:
                after_meta = self._write_frame_bundle(pick_dir, 'after', after_bundle)
                record.update({
                    'finished_at': finished_wall.isoformat(timespec='milliseconds'),
                    'duration_s': duration_s,
                    'ok': ok,
                    'status': status,
                    'message': msg,
                    'raw_result': res,
                    'chassis_after': dict(hw_after),
                    'after': after_meta,
                })
                self._write_json_safe(pick_dir / 'record.json', record)
                summary_line = {
                    'pick_id': pick_id,
                    'started_at': record['started_at'],
                    'mark': mark_i,
                    'resolved_stroke_mm': resolved_stroke,
                    'manual_override': manual_override,
                    'status': status,
                    'ok': ok,
                    'depth_mm': depth_mm,
                    'outward_mm': outward_mm,
                    'height_mm': height_mm,
                    'front_laser_mm': front_laser,
                    'rear_laser_mm': rear_laser,
                    'yaw_deg': yaw_deg,
                    'duration_s': duration_s,
                    'dir': str(pick_dir),
                }
                base_dir.mkdir(parents=True, exist_ok=True)
                with (base_dir / 'index.jsonl').open('a', encoding='utf8') as fh:
                    fh.write(json.dumps(summary_line, ensure_ascii=False, default=str) + '\n')
                saved_ok = True
            except Exception:
                saved_ok = False
            with self.lock:
                self.static_pick['busy'] = False
                self.static_pick['state'] = 'done' if ok else ('empty' if status == 'empty' else 'error')
                if saved_ok:
                    self.static_pick['last_record_dir'] = str(pick_dir)
                    self.static_pick['saved_count'] = int(self.static_pick.get('saved_count', 0)) + 1
                    self._static_log(f'已保存抓取数据与照片: {pick_id}')
                self._static_log(msg)
            if not ok and status != 'empty':
                self._record_error('静态抓取', msg, code=status, dedup_key=f'static:{mark_i}:{status}:{round(time.time(), 1)}')

        self._static_thread = threading.Thread(target=worker, name='static-pick', daemon=True)
        self._static_thread.start()
        return f'已触发静态抓取：果{mark_i} 伸出 {resolved_stroke:.1f} mm'

    def _start_upper_read(self, nodes):
        clean_nodes = []
        for n in nodes:
            if isinstance(n, bool) or not isinstance(n, int) or not 1 <= n <= 6:
                raise ValueError('上层电机轴号须为 1～6 的整数')
            if n not in clean_nodes:
                clean_nodes.append(n)
        if not clean_nodes:
            raise ValueError('请至少选择一个上层电机轴号 (1～6)')
        hw = self.chassis.snapshot()
        if not hw.get('upper_read_supported'):
            raise RuntimeError('当前 F407 固件未报告 CAN2 单轴回读能力（upper_read=1）')
        if not hw.get('can_read_upper'):
            raise RuntimeError('等待 F407 待机、四轮静止及 CAN2 空闲后再读取')
        with self.lock:
            if self.upper_scan.get('running'):
                raise RuntimeError('上层电机读取正在进行中，请稍候')
            self.upper_scan = {
                'running': True,
                'current_node': clean_nodes[0],
                'message': f'正在读取上层 CAN2 电机 ({len(clean_nodes)} 轴)...',
                'at': round(time.time(), 1),
            }

        def worker():
            ok_count = 0
            fail_count = 0
            for idx, node in enumerate(clean_nodes):
                if self.closed.is_set():
                    break
                with self.lock:
                    self.upper_scan['current_node'] = node
                    self.upper_scan['message'] = f'正在读取 ID{node}（{idx + 1}/{len(clean_nodes)}）...'
                try:
                    info = self.chassis.read_upper(node)
                    record = {
                        'node': node,
                        'label': UPPER_AXES_META.get(node, f'ID{node}'),
                        'ok': True,
                        'flags_text': _decode_upper_flags(info.get('flags')),
                        'error': '',
                        'at': round(time.time(), 1),
                        **info,
                    }
                    ok_count += 1
                except Exception as exc:
                    err_msg = str(exc)
                    record = {
                        'node': node,
                        'label': UPPER_AXES_META.get(node, f'ID{node}'),
                        'ok': False,
                        'error': err_msg,
                        'at': round(time.time(), 1),
                    }
                    fail_count += 1
                    self._record_error('上层电机', f'CAN2 ID{node} 读取失败: {err_msg}', code='upper_read',
                                       dedup_key=f'upper:{node}:{err_msg}')
                with self.lock:
                    self.upper_axes[str(node)] = record
                if idx + 1 < len(clean_nodes):
                    self.closed.wait(0.06)
            with self.lock:
                self.upper_scan = {
                    'running': False,
                    'current_node': None,
                    'message': f'读取完成：成功 {ok_count} 轴，失败 {fail_count} 轴' if fail_count else f'已完成 {ok_count} 轴 CAN2 参数回读',
                    'at': round(time.time(), 1),
                }

        self._upper_thread = threading.Thread(target=worker, name='upper-read', daemon=True)
        self._upper_thread.start()
        return f'已发起上层电机读取：{" / ".join(f"ID{n}" for n in clean_nodes)}'

    def _latest_vision(self):
        with self.lock:
            now = time.monotonic()
            if not self.last_link or now - self.last_link >= 4 or not self.last_vision or now - self.last_vision >= 2.5:
                return None
            if not self.vision:
                return None
            v = dict(self.vision)
            v['pc_capture_monotonic_s'] = self.last_vision
            return v

    def alignment_loop(self):
        while not self.closed.is_set():
            try:
                if self.dynamic_picker.is_active():
                    self.dynamic_picker.step()
            except Exception as exc:
                self.dynamic_picker.abort(f'对位试车线程异常: {exc}')
            self.closed.wait(0.05)

    def stream_loop(self):
        source = (HERE/'field_stream.py').read_bytes()
        encoded = base64.b64encode(source).decode('ascii')
        cmd = ['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=4','-o','ServerAliveInterval=4',
               '-o','ServerAliveCountMax=2','rdk-x5',
               'python3 -u -c "import base64;exec(base64.b64decode(\''+encoded+'\'))"']
        while not self.closed.is_set():
            try:
                with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                      creationflags=QUIET) as proc:
                    for line in proc.stdout:
                        if self.closed.is_set():
                            proc.terminate()
                            return
                        event=json.loads(line)
                        with self.lock:
                            self.last_link=time.monotonic()
                            if 'run' in event:
                                row=event['run']
                                self.runs[str(row['run_id'])]=row
                                save(DATA/'runs.json',self.runs)
                            elif 'vision' in event:
                                self.vision=event['vision']
                                self.last_vision=time.monotonic()-event['source_age']
                                if 'jpeg' in event:
                                    key=self.vision['frame_id']
                                    dep=base64.b64decode(event['depth']) if 'depth' in event else None
                                    self.frames[key]=(base64.b64decode(event['jpeg']), self.vision,dep)
                                    self.frame_id=key
                                    while len(self.frames)>18:
                                        self.frames.popitem(last=False)
                                    self.collect_frame(key,*self.frames[key])
            except (OSError,ValueError,KeyError):
                pass
            self.closed.wait(2)

    def collect_frame(self,key,raw,v,depth):
        if v.get('mode')!='patrol' or v.get('state') not in ('detected','no_target') or not v.get('run_id'):
            return
        group=(v['run_id'],v['state'])
        now=time.monotonic()
        if now-self.last_sample.get(group,0)<(2. if v['state']=='detected' else 12.):
            return
        self.last_sample[group]=now
        folder=DATA/'samples'/str(v['run_id'])
        folder.mkdir(parents=True,exist_ok=True)
        (folder/(key+'.jpg')).write_bytes(raw)
        if depth:
            (folder/(key+'.png')).write_bytes(depth)
        save(folder/(key+'.json'),v)
        with self.lock:
            self.sample_revision+=1
            self.samples=None

    def telemetry_loop(self):
        last_connect=0
        trial_records=deque()
        while not self.closed.is_set():
            now=time.monotonic()
            try:
                hw=self.chassis.snapshot()
                self._sync_runtime_errors(hw, now)
                record_steps(self.chassis.drain_arm_steps())
                record_jog_load(self.chassis.drain_jog_load())
                trial_records.extend(self.chassis.drain_trials())
                while trial_records:
                    from ridge_training_trace import archive_leg
                    summary,capture,report=trial_records[0]
                    if capture is not None:
                        archive_leg(DATA,summary['session'],capture,score=report)
                    save(DATA/'ridge_training'/summary['session']/'summary.json',summary)
                    trial_records.popleft()
                if not hw.get('port_open') and now-last_connect>4:
                    last_connect=now
                    self.chassis.connect()
                route=hw.get('route') or {}
                if route.get('fresh') and route.get('kind')=='jog':
                    with self.lock:
                        state=route['state']
                        job=route.get('jog_run_id')
                        if job:
                            key='jog-'+str(job)
                            item=self.jogs.setdefault(key,dict(start=time.time(),direction=route.get('direction'),
                                goal=route.get('goal_mm'),revision=hw.get('revision')))
                            if not item.get('end'):
                                self.current_jog=key
                                item.update(s=route.get('s_mm'),raw_mm=route.get('raw_mm'),scale_milli=route.get('scale_milli'),
                                            state=state,board_ms=route.get('board_ms'),start_ms=route.get('start_board_ms'))
                                item['duration_ms']=route.get('duration_ms')
                                if state in ('DONE','STOPPED'):
                                    item['end_ms']=route.get('end_board_ms')
                                    item['end']=time.time()
                                    self.current_jog=None
                                save(DATA/'jogs.json',self.jogs)
                                p=DATA/'telemetry'/f'{key}.jsonl'
                                p.parent.mkdir(parents=True,exist_ok=True)
                                with p.open('a',encoding='utf8') as out:
                                    out.write(json.dumps(dict(at=time.time(),chassis=hw),ensure_ascii=False)+'\n')
                elif route.get('fresh') and self.current_jog:
                    with self.lock:
                        self.jogs[self.current_jog]['state']='unknown'
                        self.current_jog=None
                        save(DATA/'jogs.json',self.jogs)
                if route.get('fresh') and route.get('run_id'):
                    key=str(route['run_id'])
                    with self.lock:
                        data=self.motion.setdefault(key,dict(start=None,end=None,revision=hw.get('revision'),
                                                            mode=hw.get('mode'),full=False))
                        state=route.get('state')
                        if data['start'] is None and state=='RUN':
                            data['start']=time.time()
                            data['full']=(route.get('s_mm') or 0)<=3
                            save(DATA/'motion.json',self.motion)
                        if state in ('DONE','STOPPED','STOPPING') and data['end'] is None and data['start']:
                            data['end']=time.time()
                            save(DATA/'motion.json',self.motion)
                        collecting=state=='RUN' or (data['end'] and time.time()-data['end']<2)
                        if collecting:
                            p=DATA/'telemetry'/f'{key}.jsonl'
                            p.parent.mkdir(parents=True,exist_ok=True)
                            with p.open('a',encoding='utf8') as out:
                                out.write(json.dumps(dict(at=time.time(),chassis=hw,
                                    vision_frame=self.vision.get('frame_id'),vision_age_s=round(now-self.last_vision,3),
                                    vision={k:self.vision.get(k) for k in ('run_id','frame_id','mode','state','targets',
                                            'timestamp','capture_monotonic_s','capture_motion')}),ensure_ascii=False)+'\n')
            except (OSError,RuntimeError,ValueError):
                pass
            self.closed.wait(.55)

    def state(self):
        reviews=load(DATA/'outcomes.json',{})
        with self.lock:
            now=time.monotonic()
            runs=[]
            for key,row in self.runs.items():
                m=self.motion.get(key,{})
                row=dict(row)
                row['revision']=m.get('revision')
                row['timing']='capture'
                if m.get('full') and m.get('end') and m.get('start'):
                    row.update(duration=round(m['end']-m['start'],2),timing='route')
                row['wins']=row['empty']=0
                row['targets']=[dict(t) for t in row.get('targets',[])]
                for target in row['targets']:
                    review=reviews.get(f"{key}/{target['id']}",{})
                    target['reviewed']=review.get('success')
                    val=review.get('success')
                    if val is None:
                        val={'success':True,'empty':False}.get(target['status'])
                    row['wins']+=val is True
                    row['empty']+=val is False
                runs.append(row)
            runs.sort(key=lambda r:r['at'],reverse=True)
            payload=dict(token=self.token,x5=now-self.last_link<4,vision=self.vision,frame=self.frame_id,
                         age=round(now-self.last_vision,1) if self.last_vision else None,
                         auto_pick=self.dynamic_picker.snapshot(),
                         static_pick=self._static_snapshot(),
                         upper_axes={k:dict(v) for k,v in self.upper_axes.items()},
                         upper_scan=dict(self.upper_scan),
                         runs=runs,jogs={key:dict(row) for key,row in self.jogs.items()})
        # Training, indexing and history readers can block on disk independently of the live feed.
        hw=self.chassis.snapshot()
        payload.update(chassis=hw,errors=self._sync_runtime_errors(hw,now),
                       measured=load(DATA/'ground.json',{}),
                       samples=self.sample_index(),policy=policy_summary(runs),cycle_times=self.cycle_times,
                       learning=self.learning.snapshot(),motor_learning=self.control_learner.snapshot())
        return payload

    def action(self, name, body):
        if name in OperatorControls.NAMES:
            return self.controls.submit(name, body)
        elif name=='chassis-lean':
            raw_mm=body.get('mm', 0)
            if isinstance(raw_mm, bool) or not isinstance(raw_mm, (int, float)):
                raise ValueError('靠垄偏置须为 0～80 mm 的整数')
            receipt=self.chassis.set_lean(int(round(raw_mm)))
            msg=receipt.result() if receipt is not None else self.chassis.snapshot()['last_action']
            return dict(message=msg, chassis=self.chassis.snapshot())
        elif name=='rolling-pick':
            enabled=body.get('enabled')
            if not isinstance(enabled, bool):
                raise ValueError('enabled 须为布尔值')
            receipt=self.chassis.set_rolling_pick(enabled)
            msg=receipt.result() if receipt is not None else self.chassis.snapshot()['last_action']
            return dict(message=msg, chassis=self.chassis.snapshot())
        elif name=='wheel-power':
            self.chassis.read_power()
            return dict(message='已申请一次待机电参读取')
        elif name=='wheel-fw-x':
            node=body.get('id')
            if node is not None and (isinstance(node,bool) or not isinstance(node,int) or not 1<=node<=4):
                raise ValueError('电机 ID 须为 1～4，或不传 id 切换全部四轮')
            receipt=self.chassis.switch_fw_x(node)
            msg=receipt.result() if receipt is not None else self.chassis.snapshot()['last_action']
            return dict(message=msg,chassis=self.chassis.snapshot())
        elif name=='static-pick':
            msg = self._start_static_pick(body.get('mark'), body.get('stroke_mm'))
            return dict(message=msg, static_pick=self._static_snapshot())
        elif name=='static-depth-calc':
            return _estimate_stroke_from_depth(body.get('mark'), body.get('depth_mm'))
        elif name=='upper-read':
            if body.get('all') is True:
                nodes = [1, 2, 3, 4, 5]
            elif isinstance(body.get('nodes'), list):
                nodes = body['nodes']
            else:
                nodes = [body.get('node')]
            msg = self._start_upper_read(nodes)
            return dict(message=msg, upper_scan=dict(self.upper_scan))
        elif name=='clear-errors':
            with self.lock:
                self._error_log.clear()
                self._seen_error_keys.clear()
            return dict(message='已清空历史错误记录')
        elif name=='measure':
            with self.lock:
                key=str(body.get('id'))
                actual=body.get('mm')
                source=self.jogs.get(key) or self.runs.get(key)
                if not source or source.get('s') in (None,0) or type(actual) not in (int,float) or not 0<actual<=5000:
                    raise ValueError('请选择有里程的已结束趟次，并输入实测毫米数')
                if source.get('state',source.get('phase')) not in ('DONE','STOPPED','done','fault'):
                    raise ValueError('请等本次运行结束后登记')
                measured=load(DATA/'ground.json',{})
                raw=source.get('raw_mm') or source['s']
                measured[key]=dict(mm=actual, wheel_mm=abs(raw), ratio=round(actual/abs(raw),4),
                                   direction=source.get('direction','RIGHT'),
                                   basis='raw' if source.get('raw_mm') is not None else 'reported')
                save(DATA/'ground.json',measured)
        elif name=='calibrate_lateral':
            with self.lock:
                direction=body.get('direction')
                raw_mm=body.get('raw_mm')
                ground_mm=body.get('ground_mm')
                if direction is None and body.get('id') is not None:
                    key=str(body.get('id'))
                    source=self.jogs.get(key) or self.runs.get(key)
                    if not source or source.get('s') in (None,0):
                        raise ValueError('请选择已结束的横移趟次')
                    if source.get('state',source.get('phase')) not in ('DONE','STOPPED','done','fault'):
                        raise ValueError('请等本次横移结束后再标定')
                    direction=str(source.get('direction') or 'right').lower()
                    raw_mm=abs(int(round(source.get('raw_mm') or source['s'])))
                    ground_mm=body.get('mm')
                if direction is not None:
                    direction=str(direction).lower()
                if raw_mm is None or ground_mm is None or type(raw_mm) not in (int,float) or type(ground_mm) not in (int,float):
                    raise ValueError('请提供轮里程与地面实测毫米数')
                receipt=self.chassis.calibrate_lateral(direction, int(round(raw_mm)), int(round(ground_mm)))
            msg=receipt.result() if receipt is not None else self.chassis.snapshot()['last_action']
            return dict(message=msg)
        elif name=='train':
            self.learning.start(body.get('epochs',12))
        elif name=='train-control':
            self.control_learner.start()
        elif name=='cancel-train':
            self.learning.cancel()
        elif name=='freeze':
            with self.lock:
                key=body.get('frame')
                if key in self.frames:
                    self.frozen=(key,*self.frames[key])
                else:
                    sample=next((s for s in self.sample_index() if s['key']==key),None)
                    if not sample:
                        raise ValueError('画面已过期，请重新截帧')
                    p=DATA/'samples'/str(sample['run'])/key
                    self.frozen=(key,p.with_suffix('.jpg').read_bytes(),load(p.with_suffix('.json')),
                                 p.with_suffix('.png').read_bytes() if p.with_suffix('.png').exists() else None)
        elif name=='save-boxes':
            with self.lock:
                if not self.frozen or self.frozen[0]!=body.get('frame'):
                    raise ValueError('标注帧已更换')
                key,raw,v,depth=self.frozen
                stem=self.learning.annotate(raw,v['width'],v['height'],body.get('boxes'))
                if depth:
                    (self.learning.root/'reviewed'/(stem+'.depth.png')).write_bytes(depth)
        elif name=='review':
            with self.lock:
                run=str(body.get('run'))
                t=next((t for t in self.runs.get(run,{}).get('targets',[]) if t['id']==body.get('target')),None)
                self.learning.label_outcome(run,t,body.get('success'))
        elif name=='score':
            with self.lock:
                rec=self.runs.get(str(body.get('run')))
                if not rec:
                    raise ValueError('先选择一趟巡采记录')
                position=body.get('position')
                speed=body.get('speed')
                overhead=body.get('overhead')
                if any(type(z) not in (float,int) for z in (position,speed,overhead)) or not (
                        0<=position<=2200 and 0<speed<=500 and 0<=overhead<=60):
                    raise ValueError('检查站位、速度和额外停车用时')
                return evaluate_window(rec['targets'],self.learning.outcome_model,self.cycle_times,
                    current_s_mm=position,travel_speed_mm_s=speed,stop_overhead_s=overhead)
        else:
            raise ValueError('未知操作')

    def sample_index(self):
        with self.lock:
            if self.samples is not None:
                return self.samples
            revision=self.sample_revision
        files=sorted((DATA/'samples').glob('*/*.json'),key=lambda p:p.stat().st_mtime,reverse=True)[:80]
        samples=[dict(key=p.stem,run=p.parent.name,state=load(p,{}).get('state')) for p in files]
        with self.lock:
            if self.sample_revision==revision:
                self.samples=samples
        return samples


def policy_summary(runs):
    # Compare observed policies by completed, fully timed routes. Incomplete routes are reported separately.
    groups={}
    for r in runs:
        rev=r.get('revision')
        if not rev or r.get('timing')!='route' or not r.get('duration'):
            continue
        g=groups.setdefault(rev,dict(revision=rev,done=0,other=0,wins=0,empty=0,seconds=0.))
        if r['phase'] in ('done','fault'):
            g['done' if r['phase']=='done' else 'other']+=1
            g['wins']+=r['wins']
            g['empty']+=r['empty']
            g['seconds']+=r['duration']
    for g in groups.values():
        g['per_min']=round(60*g['wins']/g['seconds'],2) if g['seconds'] else None
    return sorted(groups.values(),key=lambda g:-(g['per_min'] or 0))


class Handler(BaseHTTPRequestHandler):
    timeout = 5  # Bound incomplete local HTTP reads/writes on their own worker.

    def log_message(self, *args):
        pass

    def reply(self, code, body, kind):
        self.send_response(code)
        if getattr(self,'response_origin',None):
            self.send_header('Access-Control-Allow-Origin',self.response_origin)
            self.send_header('Vary','Origin')
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length',str(len(body)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('X-Frame-Options','DENY')
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError,ConnectionResetError,ConnectionAbortedError):
            pass

    def json(self, code, data):
        self.reply(code,json.dumps(data,ensure_ascii=False,allow_nan=False).encode(),'application/json; charset=utf-8')

    def local(self):
        return self.headers.get('Host') in (f'127.0.0.1:{PORT}', f'localhost:{PORT}')

    def do_GET(self):
        if not self.local():
            return self.json(403,{'error':'仅限本机'})
        p=urlsplit(self.path).path
        if p in ('/','/app.js','/style.css'):
            file=WEB/({'/':'index.html'}.get(p,p[1:]))
            content=file.read_bytes()
            if p=='/' and hasattr(self.server,'motion_urls'):
                for tag,value in [('__FIELD_SESSION__',self.server.app.token),
                                  ('__STOP_URL__',self.server.motion_urls['stop_url']),
                                  ('__MOTION_URL__',self.server.motion_urls['motion_url'])]:
                    content=content.replace(tag.encode(),value.encode('ascii'))
            return self.reply(200,content,{'.html':'text/html; charset=utf-8','.js':'text/javascript; charset=utf-8',
                '.css':'text/css; charset=utf-8'}[file.suffix])
        if p=='/api/state':
            return self.json(200,self.server.app.state())
        if p=='/api/control':
            app=self.server.app
            capture = getattr(app, 'capture', None)
            return self.json(200, dict(token=app.token, capture=capture.snapshot() if capture else {},
                                       **getattr(self.server,'motion_urls',{}), **app.controls.snapshot()))
        if p.startswith(('/frames/','/depth/')):
            key=p.split('/')[-1]
            with self.server.app.lock:
                app=self.server.app
                item=app.frames.get(key)
                if app.frozen and key==app.frozen[0]:
                    item=app.frozen[1:]
            if item and p.startswith('/depth/') and item[2]:
                import cv2
                import numpy as np
                depth=cv2.imdecode(np.frombuffer(item[2],np.uint8),cv2.IMREAD_UNCHANGED)
                if depth is not None and depth.ndim==2:
                    coded=np.clip((depth.astype(float)-150)*255/650,0,255).astype(np.uint8)
                    heat=cv2.applyColorMap(255-coded,cv2.COLORMAP_TURBO)
                    heat[depth==0]=0
                    return self.reply(200,cv2.imencode('.jpg',heat)[1].tobytes(),'image/jpeg')
            elif item and p.startswith('/frames/'):
                return self.reply(200,item[0],'image/jpeg')
        self.json(404,{'error':'资源不存在'})

    def do_POST(self):
        app=self.server.app
        if not self.local() or self.headers.get('X-Field-Session')!=app.token:
            return self.json(403,{'error':'请从本机工作台操作'})
        try:
            size=int(self.headers.get('Content-Length',0))
            if not 0<=size<=32000 or not self.path.startswith('/actions/'):
                raise ValueError('请求无效')
            body=json.loads(self.rfile.read(size) or b'{}')
            if not isinstance(body,dict):
                raise ValueError('参数无效')
            result=app.action(self.path[9:],body)
            self.json(200,{'ok':True,'result':result})
        except (OSError,ValueError,RuntimeError,TypeError) as exc:
            self.json(409,{'error':str(exc)})


class DirectHandler(Handler):
    """Dedicated loopback origin, separate from camera requests and from the other motion lane."""
    def do_GET(self):
        self.json(404,{'error':'无此操作'})

    def do_POST(self):
        origin=self.headers.get('Origin')
        if (self.headers.get('Host')!=f'127.0.0.1:{self.server.server_port}' or
                origin not in self.server.page_origins):
            return self.json(403,{'error':'请从本机工作台操作'})
        self.response_origin=origin
        path=self.path
        allowed=self.server.commands
        if not path.startswith('/actions/') or path[9:] not in allowed:
            return self.json(404,{'error':'无此操作'})
        try:
            size=int(self.headers.get('Content-Length','0'))
            if not 0<size<=2048 or self.headers.get_content_type()!='text/plain':
                raise ValueError('无效的控制请求')
            body=json.loads(self.rfile.read(size))
            if not isinstance(body,dict) or body.pop('token',None)!=self.server.app.token:
                return self.json(403,{'error':'工作台已重启，请刷新页面'})
            result=self.server.app.controls.submit(path[9:],body)
            self.json(200,{'ok':True,'result':result})
        except (OSError,ValueError,RuntimeError,TypeError) as exc:
            self.json(409,{'error':str(exc)})


class WorkbenchHTTPServer(ThreadingHTTPServer):
    # Windows permits multiple listeners on the same address with SO_REUSEADDR.
    # Only one workbench may own the control page and its vehicle session.
    allow_reuse_address = os.name != 'nt'
    request_queue_size = 64
    block_on_close = False

    def server_bind(self):
        if os.name == 'nt':
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


def start_control_ports(server, cleanup):
    url={}
    for key,commands in [('stop_url',{'stop'}),('motion_url',OperatorControls.NAMES-{'stop'})]:
        direct=WorkbenchHTTPServer(('127.0.0.1',0),DirectHandler)
        cleanup.callback(direct.server_close)
        direct.commands=commands
        direct.app=server.app
        direct.page_origins={f'http://{host}:{server.server_port}' for host in ('127.0.0.1','localhost')}
        thread=threading.Thread(target=direct.serve_forever,name=key,daemon=True)
        thread.start()
        cleanup.callback(direct.shutdown)
        prefix=f'http://127.0.0.1:{direct.server_port}/actions'
        url[key]=prefix+'/stop' if key=='stop_url' else prefix
    server.motion_urls=url


def main(open_window=True):
    try:
        server=WorkbenchHTTPServer(('127.0.0.1',PORT),Handler)
    except OSError:
        from urllib.request import urlopen
        with urlopen(URL+'/api/state',timeout=2) as response:
            if 'chassis' not in json.load(response):
                raise RuntimeError('本机工作台端口已被其他程序使用')
        if open_window:
            webbrowser.open(URL)
        return
    server.app=Workbench()
    try:
        with ExitStack() as cleanup:
            start_control_ports(server,cleanup)
            if open_window:
                threading.Timer(.4,lambda:webbrowser.open(URL)).start()
            server.serve_forever()
    finally:
        server.app.closed.set()
        server.app.chassis.disconnect()
        server.app.capture_thread.join(timeout=4)
        server.server_close()

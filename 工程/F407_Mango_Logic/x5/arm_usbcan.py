"""PC bench control for the two X-firmware arms (candleLight at 500 kbit/s).

Install pyusb, libusb-package and gs-usb in the Python used to run this script.
Use --help for all axis commands. The grip cycle starts with the jaws open
around a target. A separate camera process can supply a live JSON sight check.
Angles are motor-shaft degrees. Only save-auto-home writes a persistent setting.
"""
import argparse
from copy import copy
from contextlib import contextmanager
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import struct
import time
import os
import tempfile
from datetime import datetime

import libusb_package
import usb.core
import usb.util
from gs_usb.constants import CAN_EFF_FLAG
from gs_usb.gs_usb import GsUsb
from gs_usb.gs_usb_frame import GsUsbFrame

from arm_geometry import EXT_TRAVEL_DEG, EXT_TRAVEL_MM, require_pc_pick_axis

AXES = {1: ('相机侧', '升降', 57), 2: ('另一', '升降', 57), 3: ('前', '伸缩', 28),
        4: ('后', '伸缩', 28), 5: ('前', '夹爪', 42), 6: ('后', '夹爪', 42)}
CHECK = 0x6B
# Limits in rpm, rpm/s, rpm/s and mA for normal picking moves.
PICK_LIFT_MOTION = (1800, 3500, 2500, 3000)
PICK_EXTENSION_MOTION = (2100, 4500, 4000, 1000)
# Standalone ID1 shuttle endpoint (motor degrees down from the settled top).
ID1_POINT_B = 10000.0
ID1_AUTO_HOME = struct.pack('>BBHIHHHB', 2, 1, 90, 48000, 8, 800, 100, 1)
EXT_AUTO_HOME = struct.pack('>BBHIHHHB', 2, 1, 90, 28000, 8, 800, 100, 1)
EXT_HOME_MAX_MA = 1000


def extension_deg_per_mm(node):
    return EXT_TRAVEL_DEG[node] / EXT_TRAVEL_MM


def pick_rail_motion(node):
    return PICK_EXTENSION_MOTION if node in EXT_TRAVEL_DEG else PICK_LIFT_MOTION


# End the position-controlled approach here, at rest, before contact homing.
LIFT_HOME_APPROACH_DEG = 2000


@dataclass(frozen=True)
class LiftFruitMark:
    label: str
    cw_deg_from_top: int


# Both lifts (ID1 and ID2) use these marker IDs, each from its own top datum.
LIFT_FRUIT_MARKS = {
    1: LiftFruitMark('高点果', 1000),
    2: LiftFruitMark('低点果', 10500),
}

JAW_CLOSE_CW = 0
JAW_OPEN_CCW = 1
ID5_PICK_OPEN_DEG = -3500.0

REPLY_LENGTH = {0x0E: 3, 0x16: 6, 0x1A: (3, 4), 0x1F: 6, 0x24: 4, 0x27: 4, 0x33: 7, 0x34: 7, 0x35: 5,
                0x22: 17, 0x36: 7, 0x39: 4, 0x3A: 3, 0x3B: 3, 0x3F: 4, 0x42: 36, 0x4C: 3,
                0x45: 3, 0x50: 3, 0x5C: 3, 0x68: 3, 0x9A: 3, 0x9C: 3, 0xC5: 3, 0xCB: 3,
                0xCD: 3, 0xF3: 3, 0xFE: 3}


@contextmanager
def connection(node=5):
    if node not in AXES:
        raise ValueError('未知电机地址')
    import msvcrt
    path = Path(tempfile.gettempdir()) / 'mango_upper_usbcan.lock'
    with path.open('a+b') as lock:
        lock.seek(0)
        try:
            msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
        except OSError as exc:
            raise RuntimeError('另一调试进程正在使用 USB-CAN') from exc
        with open_adapter(node) as bus:
            yield bus


@contextmanager
def open_adapter(node):
    backend = libusb_package.get_libusb1_backend()
    devices = list(usb.core.find(find_all=True, idVendor=0x1D50, idProduct=0x606F, backend=backend))
    if len(devices) != 1:
        raise RuntimeError(f'Expected one candleLight adapter, found {len(devices)}')
    dev = devices[0]
    usb.util.claim_interface(dev, 0)
    bus = GsUsb(dev)
    bus.node = node
    try:
        dev.ctrl_transfer(0x41, 0, 0, 0, struct.pack('<I', 0xBEEF), timeout=500)
        dev.ctrl_transfer(0x41, 2, 0, 0, struct.pack('<II', 0, 0), timeout=500)
        if not bus.set_bitrate(500000):
            raise RuntimeError('500 kbit/s unsupported')
        bus.device_flags = 0
        dev.ctrl_transfer(0x41, 2, 0, 0, struct.pack('<II', 1, 0), timeout=500)
        time.sleep(.09)
        for _ in range(128):
            if not bus.read(GsUsbFrame(), 3):
                break
        yield bus
    finally:
        try:
            bus.stop()
        finally:
            usb.util.release_interface(dev, 0)
            usb.util.dispose_resources(dev)


def exchange(bus, op, args=b''):
    address = CAN_EFF_FLAG | (bus.node << 8)
    sizes = REPLY_LENGTH[op]
    payload = args + bytes([CHECK])
    for offset in range(0, len(payload), 7):
        frame = GsUsbFrame(address | (offset // 7), bytes([op]) + payload[offset:offset + 7])
        bus.gs_usb.write(2, frame.pack(False), timeout=100)
    until = time.monotonic() + .14
    assembled = bytearray()
    controller_status = 0
    while time.monotonic() < until:
        frame = GsUsbFrame()
        if not bus.read(frame, 8):
            continue
        data = bytes(frame.data[:frame.can_dlc])
        if frame.is_error_frame:
            # candleLight can report controller warning/passive/active status
            # before a valid motor reply. Overflow and other errors still fail.
            if (frame.can_id == 0x20000004 and len(data) == 8
                    and not data[1] & 0x83 and not any(data[:1] + data[2:])):
                controller_status |= data[1]
                continue
            raise RuntimeError(f'CAN controller error {frame.can_id:x} {data.hex()}')
        if frame.echo_id != 0xFFFFFFFF or frame.channel != 0 or frame.can_id & ~0xff != address:
            continue
        if data[:1] != bytes([op]):
            continue
        if op in (0x22, 0x42):
            if frame.can_id & 0xff != len(assembled) // 7 or len(data) < 2:
                raise RuntimeError(f'0x{op:02X} 参数分包顺序无效')
            assembled.extend(data[1:])
            if len(assembled) < sizes - 1:
                if len(data) != 8:
                    raise RuntimeError(f'0x{op:02X} 参数分包不完整')
                continue
            data = bytes([op]) + assembled
        elif frame.can_id != address:
            continue
        if len(data) not in ((sizes,) if isinstance(sizes, int) else sizes) or data[-1] != CHECK:
            raise RuntimeError(f'Invalid ID{bus.node} reply {data.hex()}')
        return data[1:-1]
    detail = f'（CAN 控制器状态 0x{controller_status:02X}）' if controller_status else ''
    raise TimeoutError(f'ID{bus.node} 未应答 0x{op:02X}{detail}')


def command(bus, op, args):
    reply = exchange(bus, op, args)
    if reply != b'\x02':
        raise RuntimeError(f'ID{bus.node} 指令 0x{op:02X} 返回 {reply.hex()}')
    return reply.hex()


def number(bus, op):
    return int.from_bytes(exchange(bus, op), 'big')


def read_home_settings(bus):
    # The drive can briefly ignore queries after writing the homing configuration.
    for attempt in range(6):
        try:
            return exchange(bus, 0x22)
        except TimeoutError:
            if attempt == 5:
                raise
            time.sleep(.035)


def signed(bus, op):
    data = exchange(bus, op)
    if data[0] not in (0, 1):
        raise ValueError('反馈符号无效')
    return (1, -1)[data[0]] * int.from_bytes(data[1:], 'big') / 10


@dataclass
class State:
    q: float
    rpm: float
    mA: int
    flags: int
    target: float


def state(bus):
    return State(signed(bus, 0x36), signed(bus, 0x35), number(bus, 0x27),
                 number(bus, 0x3A), signed(bus, 0x33))


def ready(bus):
    # Only read requests are retried while the adapter settles after connection.
    for attempt in range(5):
        try:
            return state(bus)
        except (RuntimeError, TimeoutError):
            if attempt == 4:
                raise
            time.sleep(.035)


def heartbeat(bus, ms):
    if number(bus, 0x16) == ms:
        return
    try:
        command(bus, 0x68, b'\x38\x00' + struct.pack('>I', ms))
    except TimeoutError:
        pass
    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        try:
            if number(bus, 0x16) == ms:
                return
        except TimeoutError:
            pass
        time.sleep(.03)
    raise RuntimeError(f'Could not verify temporary heartbeat {ms} ms')


def stop(bus, *, fault=False):
    # Stop is idempotent. Retry it on a transport failure, never retry a move.
    last = None
    for _ in range(3):
        try:
            command(bus, 0xFE, b'\x98\x00')
            for _ in range(12):
                time.sleep(.022)
                s = state(bus)
                if abs(s.rpm) <= 1 and (s.mA <= 500 or AXES[bus.node][1] != '夹爪'):
                    return s
                if fault and AXES[bus.node][1] == '夹爪' and abs(s.rpm) <= 1 and s.mA > 500:
                    break
            if fault and AXES[bus.node][1] == '夹爪':
                command(bus, 0xF3, b'\xab\x00\x00')
                time.sleep(.055)
                s = state(bus)
                if not s.flags & 1 and abs(s.rpm) <= 1 and s.mA < 100:
                    return s
        except (RuntimeError, TimeoutError, usb.core.USBError) as exc:
            last = exc
            time.sleep(.045)
    raise RuntimeError(f'ID{bus.node} 停机反馈未确认 ({last})')


def sight(path):
    if path is None:
        return None
    view = json.loads(path.read_text(encoding='utf8'))
    age = time.time() - view['t']
    if not (0 <= age <= .28 and view['bgok'] and view['core'] >= .30 and view['change'] <= .28):
        raise RuntimeError('Camera sight check lost')
    return view['rgb']


def log_directory():
    folder = Path(os.environ.get('LOCALAPPDATA', Path.home())) / 'MangoRobot' / '上层调试'
    folder.mkdir(parents=True, exist_ok=True)
    return folder


def reference_path(node):
    return log_directory() / f'ID{node}_reference.json'


def set_reference(bus, current):
    if AXES[bus.node][1] == '夹爪' or abs(current.rpm) > 1 or current.flags & 12:
        raise RuntimeError('请在滑台停稳并确认位于机械基准后标记')
    command(bus, 0x50, b'\x01')
    if not number(bus, 0x3A) & 128:
        raise RuntimeError('驱动上电标记未建立')
    record = dict(node=bus.node, zero=current.q, firmware=number(bus, 0x1F), time=time.time())
    path = reference_path(bus.node)
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(record), encoding='utf8')
    tmp.replace(path)
    return record


def power_on_home(bus):
    config = read_home_settings(bus)
    if not config[-1]:
        return False
    if config[:2] != bytes((2, 1)) or config[-1] != 1:
        raise RuntimeError(f'ID{bus.node} 上电回零模式或方向与机械零点不符')
    return True


def check_home_idle(bus):
    flags = number(bus, 0x3B)
    if flags != 3:
        raise RuntimeError(f'ID{bus.node} 回零进行中、失败或未就绪（0x{flags:02X}）')


def rail_reference(bus, current):
    check_home_idle(bus)
    if power_on_home(bus):
        return 0.0  # Native multi-turn homing clears the drive position at its mechanical stop.
    path = reference_path(bus.node)
    if not path.is_file() or not current.flags & 128:
        raise RuntimeError('驱动未启用上电自动回零，请先回零或手动确认机械基准')
    ref = json.loads(path.read_text(encoding='utf8'))
    if ref['node'] != bus.node or ref['firmware'] != number(bus, 0x1F) or not math.isfinite(ref['zero']):
        raise RuntimeError('机械基准与当前驱动不匹配')
    return ref['zero']


def limits(args, s):
    source = args.bottom
    if source == 'f407':
        if not args.limit_file:
            raise ValueError('请选择 F407 的实时下限反馈文件')
        v = json.loads(Path(args.limit_file).read_text(encoding='utf8'))
        value = v['bottom'][str(args.id)]
        if not 0 <= time.time() - v['t'] < .20 or type(value) is not bool:
            raise RuntimeError('F407 下限开关反馈无效或已过期')
        return value
    if source not in ('left-high', 'left-low', 'right-high', 'right-low'):
        raise RuntimeError('下行前请选定已核对接线和极性的下限信号')
    pin, active = source.split('-')
    return bool(s.flags & (16 if pin == 'left' else 32)) == (active == 'high')


def checkpoint(args):
    if args.cancel is not None and args.cancel.is_set():
        raise InterruptedError('操作员已停止')
    if getattr(args, 'stop_path', None) and args.stop_path.exists():
        raise InterruptedError('收到停止指令')


def valid_drive(s):
    if not s.flags & 1 or s.flags & 12:
        conditions=['已使能' if s.flags&1 else '未使能']
        if s.flags&4:
            conditions.append('堵转')
        if s.flags&8:
            conditions.append('堵转保护')
        raise RuntimeError(f'驱动状态 0x{s.flags:02X}（{"、".join(conditions)}）')


def clear_jaw_stall(bus, args, log, current):
    if not current.flags & 12:
        log('stall_not_present', motor=asdict(current))
        return
    home_flags = number(bus, 0x3B)
    if home_flags & 0x30:
        raise RuntimeError(f'ID{bus.node} 同时报告过热或过流，请先排查电气保护')
    if abs(current.rpm) > 1 or home_flags & 4:
        raise RuntimeError(f'ID{bus.node} 仍在运动或回零')

    if current.flags & 8:
        # A latched drive rejects FE with E2 even when its enable bit stays set.
        # Check that the output is already off before clearing the latch.
        if current.mA > 100:
            raise RuntimeError(f'ID{bus.node} 堵转保护中仍有相电流 {current.mA} mA')
    else:
        checkpoint(args)
        current = stop(bus, fault=True)
        if current.flags & 1:
            command(bus, 0xF3, b'\xab\x00\x00')
            current = state(bus)
        if current.flags & 1 or abs(current.rpm) > 1:
            raise RuntimeError(f'ID{bus.node} 失能停稳未确认')
    if abs(current.q-current.target) > 2 or abs(current.q-signed(bus, 0x34)) > 2:
        raise RuntimeError(f'ID{bus.node} 的旧运动目标尚未清除')

    checkpoint(args)
    log('stall_clear_ack', ack=command(bus, 0x0E, b'\x52'))
    for _ in range(6):
        s = state(bus)
        if abs(s.rpm) > 1 or abs(s.q-current.q) > 2:
            stop(bus, fault=True)
            command(bus, 0xF3, b'\xab\x00\x00')
            raise RuntimeError(f'ID{bus.node} 清除时位置变化，已发送停机和失能')
        if not s.flags & 12:
            if s.flags & 1:
                command(bus, 0xF3, b'\xab\x00\x00')
            elif s.mA <= 100:
                log('stall_cleared', motor=asdict(s))
                return
        time.sleep(.03)
    raise RuntimeError(f'ID{bus.node} 未确认堵转解除及驱动失能')


def check_claw_enable(bus, origin, log):
    # 0x33 is the last requested goal. 0x34 is the instantaneous setpoint.
    for sample_index in range(2):
        if sample_index:
            time.sleep(.025)
        current = state(bus)
        setpoint = signed(bus, 0x34)
        log('enable_check', motor=asdict(current), setpoint=setpoint)
        if (current.flags & 12 or abs(current.rpm) > 1 or abs(current.q-origin.q) > 2
                or abs(current.q-current.target) > 2 or abs(current.q-setpoint) > 2
                or (current.flags ^ origin.flags) & 1):
            raise RuntimeError(f'ID{bus.node} 夹爪状态改变或旧目标未解除：实际 {current.q:g}°，'
                               f'目标 {current.target:g}°，实时设定 {setpoint:g}°')


def check_gripper_supply(bus, log):
    if bus.node in (5, 6):
        mv = number(bus, 0x24)
        if not 10000 <= mv <= 29000:
            log('supply_fault', mv=mv)
            raise RuntimeError(f'ID{bus.node} 总线电压回报异常：{mv} mV')


class SuspectedEmptyGrip(RuntimeError):
    pass


def gripper(bus, args, log, initial, scale, *, hold=False, check_empty=False, reset_to_zero=False):
    q0 = initial.q
    closed = initial
    if args.action in ('cycle', 'close'):
        check_gripper_supply(bus, log)
        data = struct.pack('>BHHBH', JAW_CLOSE_CW, args.slope, args.grip_ma, 0, round(args.grip_rpm * 10))
        checkpoint(args)
        log('close_accepted', ack=command(bus, 0xC5, data), data=data.hex())
        start = time.monotonic()
        contact_since = None
        while time.monotonic() - start < args.close_seconds:
            checkpoint(args)
            s = state(bus)
            check_gripper_supply(bus, log)
            log('close', motor=asdict(s), rgb=sight(args.vision))
            valid_drive(s)
            if reset_to_zero:
                _check_jaw_reset_range(bus, s)
            travel = s.q - q0
            if (s.mA > args.grip_ma + 250 or travel < -20 or travel > args.close_limit or
                    s.rpm < -30 or s.rpm > args.grip_rpm + 150):
                raise RuntimeError('合爪行程、电流或速度越界')
            if (travel > 5 or reset_to_zero) and abs(s.rpm) <= 15 and s.mA >= .75 * args.grip_ma:
                if contact_since is None:
                    contact_since = time.monotonic()
                if time.monotonic() - contact_since >= .075:
                    break
            else:
                contact_since = None
            time.sleep(.007)
        else:
            raise RuntimeError('超时，未确认合爪接触')
        if hold:
            contact_s = time.monotonic()-start
            # This signature is tied to the tested ID5 opening and torque settings.
            if (check_empty and bus.node == 5 and abs(q0-ID5_PICK_OPEN_DEG) <= 5
                    and (args.slope,args.grip_ma,args.grip_rpm) == (1500,1500,3000)
                    and contact_s <= 1.05 and s.mA <= 1350 and travel >= 3500):
                log('grip_suspected_empty', motor=asdict(s), travel_deg=travel, contact_s=round(contact_s,3))
                raise SuspectedEmptyGrip(f'ID5 合爪疑似抓空（{contact_s:.2f} 秒、{s.mA} mA），中止下拉')
            log('grip_contact', motor=asdict(s), travel_deg=travel, contact_s=round(contact_s,3))
            return s
        closed = stop(bus)
        check_gripper_supply(bus, log)
        log('closed', motor=asdict(closed), travel_deg=closed.q - q0)
        if args.action == 'close':
            return
    for _ in open_steps(bus, args, log, closed, scale, reset_to_zero=reset_to_zero, _blocking=True):
        pass


def open_steps(bus, args, log, initial, scale, *, reset_to_zero=False, _blocking=False):
    """Select args.id before each advance. Yields None on ACK/wait and State on feedback.

    Completion returns the verified stopped State. The scheduler owns the heartbeat
    and fault stop, including when it closes an unfinished generator.
    """
    def check_node():
        if bus.node != args.id or bus.node not in (5, 6):
            raise ValueError('推进开爪监控前须选中原夹爪节点')

    def wait_until(deadline):
        yield None
        while time.monotonic() < deadline:
            yield None

    check_node()
    check_gripper_supply(bus, log)
    sight(args.vision)
    checkpoint(args)
    goal = initial.q - args.open_deg
    data = struct.pack('>BHIBBH', JAW_OPEN_CCW, round(args.open_rpm * 10),
                       round(args.open_deg * scale), 2, 0, args.open_ma)
    log('release_accepted', ack=command(bus, 0xCB, data), goal=goal, data=data.hex())
    last_progress = time.monotonic()
    best_q = initial.q
    end = last_progress + args.open_seconds
    yield None
    while time.monotonic() < end:
        check_node()
        checkpoint(args)
        s = state(bus)
        check_gripper_supply(bus, log)
        log('release', motor=asdict(s), rgb=sight(args.vision))
        valid_drive(s)
        if reset_to_zero:
            _check_jaw_reset_range(bus, s)
        if (abs(s.target - goal) > 3 or s.q < goal - 35 or s.q > initial.q + 30 or
                abs(s.rpm) > args.open_rpm + 150 or s.mA > args.open_ma + 250):
            raise RuntimeError('松爪目标、行程、电流或速度越界')
        if abs(s.q - goal) <= 2 and abs(s.rpm) <= 1 and s.flags & 2:
            yield s
            break
        if best_q - s.q >= 1:
            best_q, last_progress = s.q, time.monotonic()
        elif (abs(s.q-goal) > 3 and s.mA >= .8*args.open_ma
              and time.monotonic()-last_progress > .30):
            raise RuntimeError('松爪有负载且位置无进展')
        yield s
        if _blocking:
            time.sleep(.007)
    else:
        raise RuntimeError('松爪未在时限内到位')
    check_node()
    if _blocking:
        final = stop(bus)
    else:
        # Keep the partner axis serviced through the normal FE confirmation and retries.
        final = last_error = None
        for _ in range(3):
            check_node()
            try:
                command(bus, 0xFE, b'\x98\x00')
                for _ in range(12):
                    yield from wait_until(time.monotonic() + .022)
                    check_node()
                    checkpoint(args)
                    s = state(bus)
                    if abs(s.rpm) <= 1 and s.mA <= 500:
                        final = s
                    yield s
                    if final is not None:
                        break
                if final is not None:
                    break
            except (RuntimeError, TimeoutError, usb.core.USBError) as exc:
                last_error = exc
                yield from wait_until(time.monotonic() + .045)
        if final is None:
            raise RuntimeError(f'ID{args.id} 停机反馈未确认 ({last_error})')
    check_node()
    check_gripper_supply(bus, log)
    if abs(final.q - goal) > 3:
        raise RuntimeError('松爪停止位置与目标不符')
    log('complete', motor=asdict(final), release_deg=initial.q - final.q)
    return final


def _check_jaw_reset_range(bus, current):
    check_home_idle(bus)
    open_deg = ID5_PICK_OPEN_DEG if bus.node == 5 else -3000.
    if not open_deg - 5 <= current.q <= 100:
        raise RuntimeError(f'ID{bus.node} 实际位置 {current.q:g}° 超出夹爪复位范围')


def check_reset_jaw(bus, args, log, initial, scale):
    """Read-only preflight. FE after torque can leave the old position command in 0x33."""
    if bus.node not in (5, 6) or args.id != bus.node:
        raise ValueError('复位只允许所选夹爪 ID5 或 ID6')
    checkpoint(args)
    options = number(bus, 0x1A)
    if (options & 2 or not options & 4 or options & 16
            or scale != (100 if options & 128 else 10)):
        raise RuntimeError(f'ID{bus.node} 需要 X 闭环、CW 正方向及正确角度倍率')
    config = read_home_settings(bus)
    if len(config) != 15 or config[:2] != bytes((2, 0)) or config[-1] != 1:
        raise RuntimeError(f'ID{bus.node} 未确认 CW 多圈上电回零基准')
    current = initial
    for repeat in (False, True):
        if repeat:
            time.sleep(.025)
            checkpoint(args)
            current = state(bus)
        valid_drive(current)
        _check_jaw_reset_range(bus, current)
        check_gripper_supply(bus, log)
        if abs(current.rpm) > 1 or current.mA > 500 or abs(current.q - initial.q) > 2:
            raise RuntimeError(f'ID{bus.node} 夹爪未确认停稳卸载，无法复位')
    return current


def jaw_at_reset_pose(s):
    return abs(s.q) <= 2 and abs(s.target) <= 2 and abs(s.q - s.target) <= 2


def _sync_jaw_zero_target(bus, args, log, current):
    # X manual §5.3.9: CB allows angle 0 and mode 02 is relative to measured position.
    checkpoint(args)
    data = struct.pack('>BHIBBH', JAW_OPEN_CCW, 100, 0, 2, 0, 500)
    ack = command(bus, 0xCB, data)
    log('jaw_reset_sync', node=bus.node, ack=ack, previous=asdict(current), data=data.hex())
    end = time.monotonic() + .4
    s = current
    while time.monotonic() < end:
        checkpoint(args)
        s = state(bus)
        valid_drive(s)
        _check_jaw_reset_range(bus, s)
        check_gripper_supply(bus, log)
        if abs(s.q) > 2 or abs(s.q - current.q) > 2 or abs(s.rpm) > 10 or s.mA > 750:
            raise RuntimeError(f'ID{bus.node} 同步零位目标时位置、转速或电流异常')
        if jaw_at_reset_pose(s) and abs(s.rpm) <= 1 and s.mA <= 500:
            return s
        time.sleep(.008)
    raise RuntimeError(f'ID{bus.node} 零位目标未同步：实际 {s.q:g}°、目标 {s.target:g}°')


def reset_jaw_pose(bus, args, log, initial, scale):
    """Return to the drive's boot coordinate. The caller owns the bus, heartbeat and fault stop."""
    current = check_reset_jaw(bus, args, log, initial, scale)
    if jaw_at_reset_pose(current):
        log('jaw_reset_done', node=bus.node, motor=asdict(current), already_at_zero=True)
        return current
    motion = copy(args)
    if current.q < -2:
        motion.action = 'close'
        motion.slope, motion.grip_ma, motion.grip_rpm = 1500, 1500, 3000
        motion.close_limit = min(motion.close_limit, 100 - current.q)
        motion.close_seconds = min(motion.close_seconds, 2)
        contact = gripper(bus, motion, log, current, scale, hold=True, reset_to_zero=True)
        current = stop(bus)
        valid_drive(current)
        _check_jaw_reset_range(bus, current)
        check_gripper_supply(bus, log)
        log('jaw_reset_contact', node=bus.node, contact=asdict(contact), released=asdict(current))
        if contact.q < -2 or current.q < -2:
            raise RuntimeError(f'ID{bus.node} 在零点前接触或卸力后未到零，实际 {current.q:g}°')
    if current.q > 2:
        motion.action = 'open'
        motion.open_deg = current.q
        # Only the short measured back-off remains; use the native homing speed ceiling.
        motion.open_rpm = min(motion.open_rpm, 90)
        motion.open_ma = min(motion.open_ma, 2000)
        gripper(bus, motion, log, current, scale, reset_to_zero=True)
        current = state(bus)
    if abs(current.q) <= 2 and not jaw_at_reset_pose(current):
        current = check_reset_jaw(bus, args, log, current, scale)
        if abs(current.q) <= 2 and not jaw_at_reset_pose(current):
            current = _sync_jaw_zero_target(bus, args, log, current)
    current = check_reset_jaw(bus, args, log, current, scale)
    if not jaw_at_reset_pose(current):
        raise RuntimeError(f'ID{bus.node} 夹爪复位未确认：实际 {current.q:g}°、目标 {current.target:g}°')
    log('jaw_reset_done', node=bus.node, motor=asdict(current), already_at_zero=False)
    return current


def rail(bus, args, log, initial, scale, point=None, *, watch=None, bounded_pull=False):
    steps = rail_steps(bus, args, log, initial, scale, point, watch=watch, bounded_pull=bounded_pull)
    try:
        next(steps)  # Acknowledged; check the first telemetry sample immediately.
        while True:
            next(steps)
            time.sleep(.008)
    except StopIteration as done:
        return done.value


def rail_steps(bus, args, log, initial, scale, point=None, *, watch=None, bounded_pull=False,
               observe_arrival=False, approach_handoff=False):
    """Select this axis before each advance. An observer receives a qualified State or None until closed."""
    axis = AXES[bus.node][1]
    maximum = 20200 if axis == '升降' else EXT_TRAVEL_DEG[bus.node]
    zero = rail_reference(bus, initial)
    offset = initial.q-zero
    direction = 1 if args.action in ('down', 'out', 'pull') else -1
    requested = offset + direction * args.degrees if point is None else point
    target_offset = requested
    if axis == '伸缩' and point is None and args.action in ('out','in'):
        if args.degrees > maximum:
            raise ValueError(f'单次点动超过 {maximum}° 行程')
        target_offset = min(maximum,max(0.,requested))
    if axis == '升降' and offset < -2:
        raise ValueError('当前升降位置超出顶端零点，请执行「寻找堵转零点」')
    if not -2 <= offset <= maximum+2 or not 0 <= target_offset <= maximum:
        raise ValueError(f'当前或目标超出已确认的 0 至 {maximum}° 行程')
    clipped = requested != target_offset
    if clipped:
        log('travel_clamped', requested_deg=requested, target_deg=target_offset)
    target = zero + target_offset
    distance = abs(target - initial.q)
    direction = 1 if target >= initial.q else -1
    handoff_deg = 0.
    if approach_handoff and point is not None:
        if bus.node == 1 and args.action in ('fruit-height', 'pull'):
            handoff_deg = 10.
        elif bus.node == 3 and args.action == 'extend' and direction > 0:
            handoff_deg = 0.1 * extension_deg_per_mm(bus.node)
    allow_handoff = handoff_deg > 0 and handoff_deg < target_offset < maximum - handoff_deg
    check_lower_switch = axis == '升降' and direction > 0
    if check_lower_switch and args.bottom == 'preset-only':
        mark = LIFT_FRUIT_MARKS.get(args.fruit)
        fixed_height = mark and args.action == 'fruit-height' and point == mark.cw_deg_from_top
        fixed_pull = (mark and bounded_pull and args.action == 'pull' and 0<args.degrees<=5000
                      and abs(offset-mark.cw_deg_from_top)<=2 and point==mark.cw_deg_from_top+args.degrees)
        if not (fixed_height or fixed_pull):
            raise RuntimeError('软件限位只允许去果1或果2，继续下拉需要下限信号')
        check_lower_switch = False
        log('preset_travel', point_deg=point, top_deg=zero)
    already_at_goal = ((point is not None or clipped) and distance <= (2 if axis == '伸缩' else 1)
                       and abs(initial.rpm) <= 1 and initial.flags & 2)
    if already_at_goal and not observe_arrival:
        log('arrived', node=bus.node, motor=asdict(initial), reference_deg=zero)
        return True
    if not already_at_goal and check_lower_switch and limits(args, initial):
        raise RuntimeError('下限已触发')
    rpm, accel, decel = args.rpm, args.accel, args.decel
    if axis == '升降' and args.action == 'fruit-height' and distance <= 1000:
        # The measured short lift moves settle within the existing position envelope at this ramp.
        rpm, accel, decel = min(rpm, 300), min(accel, 500), min(decel, 500)
    if not already_at_goal:
        data = struct.pack('>BHHHIBBH', int(direction < 0), accel, decel,
                           round(rpm*10), round(distance*scale), 2, 0, args.current)
        checkpoint(args)
        if watch:
            watch()
        log('position_accepted', node=bus.node, target=target, ack=command(bus, 0xCD, data), data=data.hex(),
            rpm=rpm, accel=accel, decel=decel)
    duration = distance / (6 * rpm) + rpm/accel + rpm/decel + 2
    started = last_progress = time.monotonic()
    end = started + duration
    bus_min_mv = bus_max_mv = None
    progress_q = initial.q
    reported_ready = False
    if not already_at_goal:
        yield
    while time.monotonic() < end:
        checkpoint(args)
        if watch:
            watch()
        s = state(bus)
        log('moving', node=bus.node, motor=asdict(s), reference_deg=zero)
        if check_lower_switch and limits(args, s):
            parked = stop(bus)
            log('lower_limit_stop', node=bus.node, motor=asdict(parked))
            return False
        valid_drive(s)
        if point is not None or args.action in ('out', 'in', 'pull'):
            if initial.flags & 128 and not s.flags & 128:
                log('rail_fault', node=bus.node, kind='reference_lost', initial_flags=initial.flags, motor=asdict(s))
                raise RuntimeError(f'ID{bus.node} 上电机械基准标记丢失')
            mv = number(bus, 0x24)
            if not 11500 <= mv <= 23000:
                kind, description = ('bus_undervoltage', '过低') if mv < 11500 else ('bus_overvoltage', '过高')
                log('rail_fault', node=bus.node, kind=kind, bus_mv=mv, target_deg=target, motor=asdict(s))
                raise RuntimeError(f'ID{bus.node} 母线电压{description} {mv/1000:.3f} V（保护范围 11.5～23.0 V）')
            bus_min_mv = min(bus_min_mv or mv, mv)
            bus_max_mv = max(bus_max_mv or mv, mv)
            if not initial.flags & 128:
                check_home_idle(bus)
            if abs(s.q-progress_q) >= 1:
                last_progress, progress_q = time.monotonic(), s.q
            elif (abs(target-s.q) > 3 and s.mA >= .80*args.current
                  and time.monotonic()-last_progress > .30):
                raise RuntimeError(f'ID{bus.node} 有负载且位置无进展，已中断运动')
        if (abs(s.target-target) > 3 or not -3 <= s.q-zero <= maximum+3 or
                (not already_at_goal and direction*(s.q-initial.q) < -3) or abs(s.rpm) > rpm+40 or s.mA > args.current+250):
            raise RuntimeError('滑台目标、行程、电流或速度越界')
        error = abs(s.q - target)
        settled = error <= 2 and abs(s.rpm) <= 1 and s.flags & 2
        if settled or (allow_handoff and round(error, 6) <= handoff_deg and abs(s.rpm) <= 60):
            now = time.monotonic()
            if not reported_ready:
                log('arrived' if settled else 'approach_handoff', node=bus.node, motor=asdict(s), reference_deg=zero,
                    error_deg=round(error, 2), elapsed_s=round(now-started, 3), bus_min_mv=bus_min_mv, bus_max_mv=bus_max_mv)
                reported_ready = True
            if not observe_arrival:
                return True
            end = now + duration
            yield s
        else:
            yield
    raise RuntimeError('滑台运行超时')


def id1_shuttle_reference(bus, args, log, initial):
    if power_on_home(bus) or (initial.flags & 128 and reference_path(bus.node).is_file()):
        rail_reference(bus, initial)
        return initial
    return lift_native_home(bus, args, log, initial)


def home_lift(bus, args, log, initial, scale):
    if number(bus, 0x3B) != 3:
        raise RuntimeError('升降轴已在回零或未就绪')
    if initial.flags & 128 and reference_path(bus.node).is_file():
        zero = rail_reference(bus, initial)
        if initial.q-zero > LIFT_HOME_APPROACH_DEG:
            approach = copy(args)
            approach.rpm, approach.accel, approach.decel, approach.current = 3000, 65535, 50000, 5000
            log('home_approach', node=bus.node, rpm=approach.rpm, accel=approach.accel,
                decel=approach.decel, max_ma=approach.current, offset=LIFT_HOME_APPROACH_DEG)
            if not rail(bus, approach, log, initial, scale, point=LIFT_HOME_APPROACH_DEG):
                raise RuntimeError('快速接近中断')
            initial = state(bus)
            if (initial.flags & 143 != 131 or abs(initial.rpm) > 1
                    or abs(initial.q-zero-LIFT_HOME_APPROACH_DEG) > 3):
                raise RuntimeError('快速段未确认到位停稳，已中断寻顶')
    if initial.flags & 128:
        command(bus, 0x50, b'\x00')
        if number(bus, 0x3A) & 128:
            raise RuntimeError('旧顶端标记未清除')
    return lift_native_home(bus, args, log, initial)


def verified_write(bus, op, payload, read, expected):
    try:
        ack = command(bus, op, payload)
    except TimeoutError:
        ack = 'timeout'
    for _ in range(8):
        try:
            if read(bus) == expected:
                return ack
        except TimeoutError:
            pass
        time.sleep(.04)
    raise RuntimeError(f'ID{bus.node} 设置 0x{op:02X} 回读不符（应答 {ack}）')


def write_ram_home_settings(bus, settings):
    verified_write(bus, 0x4C, b'\xae\x00' + settings, read_home_settings, settings)


def closed_loop_current(bus):
    data = exchange(bus, 0x42, b'\x6c')
    if len(data) != 34 or data[:2] != b'\x25\x18' or data[3] != 1:
        raise RuntimeError(f'ID{bus.node} 闭环驱动配置格式不符')
    return int.from_bytes(data[14:16], 'big')


def write_current(bus, ma, persist):
    return verified_write(bus, 0x45, bytes([0x66, int(persist)]) + struct.pack('>H', ma),
                          closed_loop_current, ma)


def home_settled(s):
    return s.flags & 15 == 3 and abs(s.rpm) <= 1 and abs(s.q) <= 1 and abs(s.target-s.q) <= 1


def await_idle(bus):
    # Drive configuration writes can be rejected during the native unloading phase.
    end = time.monotonic() + 2
    consecutive = 0
    while time.monotonic() < end:
        s = ready(bus)
        if not number(bus, 0x3B) & 4 and abs(s.rpm) <= 1 and abs(s.target-s.q) <= 2 and s.flags & 3 == 3:
            consecutive += 1
            if consecutive >= 3:
                return
        else:
            consecutive = 0
        time.sleep(.035)
    raise RuntimeError(f'ID{bus.node} 尚未确认停稳，保留当前 RAM 保护参数')


def save_auto_home(bus, args, log, current):
    valid_drive(current)
    zero = rail_reference(bus, current)
    if number(bus, 0x3B) != 3 or not home_settled(current) or abs(zero) > 1 or abs(current.q-zero) > 1:
        raise RuntimeError('请先确认实际机械零点并停稳，再保存上电自动回零')
    checkpoint(args)
    config = ID1_AUTO_HOME
    if bus.node in (3, 4):
        config = EXT_AUTO_HOME
        original = closed_loop_current(bus)
        if original < EXT_HOME_MAX_MA:
            raise RuntimeError('伸缩驱动已有更低限流，请先核对该电机额定电流')
        ack = write_current(bus, EXT_HOME_MAX_MA, True)
        log('current_limit_saved', old_ma=original, max_ma=EXT_HOME_MAX_MA, ack=ack)
        current = ready(bus)
        if not home_settled(current) or abs(rail_reference(bus, current)-zero) > 1:
            raise RuntimeError('保存限流后机械基准变动，自动回零尚未写入')
        checkpoint(args)
    ack = verified_write(bus, 0x4C, b'\xae\x01' + config, read_home_settings, config)
    log('auto_home_saved', ack=ack, config=config.hex(), motor=asdict(ready(bus)))


def lift_native_home(bus, args, log, initial):
    original = read_home_settings(bus)
    if bus.node == 1 and args.action != 'home-top' and original != ID1_AUTO_HOME:
        raise RuntimeError('请在实际顶端确认 A，或恢复本车已验证的上电回顶参数')
    profile = ID1_AUTO_HOME if original == ID1_AUTO_HOME else ID1_AUTO_HOME[:-1] + b'\x00'
    checkpoint(args)
    try:
        if original != profile:
            log('home_settings', original=original.hex(), temporary=profile.hex())
            write_ram_home_settings(bus, profile)
        settled = native_home_cycle(bus, args, log, initial)
    except BaseException as exc:
        if original != profile:
            try:
                await_idle(bus)
                write_ram_home_settings(bus, original)
                log('home_settings_restored', config=original.hex())
            except Exception as cleanup:
                raise RuntimeError(f'{exc}；恢复参数时：{cleanup}') from exc
        raise
    if original != profile:
            write_ram_home_settings(bus, original)
            log('home_settings_restored', config=original.hex())
    if original != profile:
        # Changing RAM settings can briefly interrupt telemetry again.
        settled = ready(bus)
        if (number(bus, 0x3B) != 3 or settled.flags & 15 != 3 or abs(settled.q) > 1
                or abs(settled.target-settled.q) > 1 or abs(settled.rpm) > 1):
            raise RuntimeError(f'ID{bus.node} 恢复参数后未确认顶端停稳，未记录 A')
    checkpoint(args)
    reference = set_reference(bus, settled)
    verified = state(bus)
    if verified.flags & 143 != 131 or abs(verified.rpm) > 1 or abs(verified.q-settled.q) > 1:
        raise RuntimeError(f'ID{bus.node} 顶端标记或停止位置回读不符')
    log('reference', reference=reference, motor=asdict(verified))
    return verified


def home_extension(bus, args, log, initial):
    if number(bus, 0x3B) != 3 or not 11500 <= number(bus, 0x24) <= 23000:
        raise RuntimeError('伸缩轴未就绪或母线电压异常')
    original = read_home_settings(bus)
    old_ma = closed_loop_current(bus)
    if old_ma < EXT_HOME_MAX_MA:
        raise RuntimeError('伸缩驱动原有限流低于试验设定，请核对驱动配置')
    trial = EXT_AUTO_HOME if original == EXT_AUTO_HOME else EXT_AUTO_HOME[:-1] + b'\x00'
    checkpoint(args)
    if initial.flags & 128:
        command(bus, 0x50, b'\x00')
        if number(bus, 0x3A) & 128:
            raise RuntimeError('旧内端标记未清除')
    # Both settings are RAM-only until the physical inner stop is witnessed.
    try:
        if old_ma != EXT_HOME_MAX_MA:
            write_current(bus, EXT_HOME_MAX_MA, False)
        if original != trial:
            write_ram_home_settings(bus, trial)
        log('inner_home_settings', original=original.hex(), profile=trial.hex(), max_ma=EXT_HOME_MAX_MA)
        settled = native_home_cycle(bus, args, log, initial)
    finally:
        if old_ma != EXT_HOME_MAX_MA or original != trial:
            await_idle(bus)
            if original != trial:
                write_ram_home_settings(bus, original)
            if old_ma != EXT_HOME_MAX_MA:
                write_current(bus, old_ma, False)
    final = ready(bus)
    if not home_settled(final) or number(bus, 0x3B) != 3:
        raise RuntimeError('回零结束后内端位置未稳定')
    log('inner_home_complete', motor=asdict(final), contact_zero=settled.q)


def native_home_cycle(bus, args, log, initial):
    # An explicitly triggered homing cycle must finish before accepting the new origin.
    checkpoint(args)
    started = False
    finished_at = None
    stable_samples = 0
    extension = bus.node in (3, 4)
    max_travel = 12300 if extension else 20300
    deadline = time.monotonic() + (30 if extension else 50)
    contact_since = None
    try:
        command(bus, 0x9A, b'\x02\x00')
        log('shuttle_homing')
        while time.monotonic() < deadline:
            checkpoint(args)
            flags = number(bus, 0x3B)
            s = state(bus)
            mv = number(bus, 0x24)
            outside = initial.q-s.q > max_travel or s.q-initial.q > 80
            if flags & 4 and (outside or abs(s.rpm)>145):
                # q resets at native completion; flags and q are separate CAN reads.
                flags = number(bus, 0x3B)
            log('moving', motor=asdict(s), home=flags, mv=mv)
            if flags & 0x38 or flags & 3 != 3 or s.flags & 8:
                raise RuntimeError(f'ID{bus.node} 回零或驱动故障：回零 0x{flags:02x}，电机 0x{s.flags:02x}')
            if not 11500 <= mv <= 23000 or flags & 4 and abs(s.rpm) > 145:
                raise RuntimeError(f'ID{bus.node} 回零速度或电压异常：{s.rpm:g} rpm，{mv} mV')
            if extension and s.mA > 1150:
                raise RuntimeError(f'ID{bus.node} 内收电流超过试验范围：{s.mA} mA')
            if flags & 4:
                started = True
                if outside:
                    raise RuntimeError(f'ID{bus.node} 回零方向或行程异常：起点 {initial.q:g}°，当前 {s.q:g}°')
                if abs(s.rpm) < 2 and s.mA >= 800:
                    if contact_since is None:
                        contact_since = time.monotonic()
                    elif time.monotonic()-contact_since > .45:
                        raise RuntimeError(f'ID{bus.node} 持续有载静止，驱动未结束回零')
                else:
                    contact_since = None
            elif started:
                if finished_at is None:
                    finished_at = time.monotonic()
                # This drive briefly drops the enable flag while backing off
                # the hard stop and establishing its position coordinates.
                dt = time.monotonic()-finished_at
                if abs(s.q) > 360 or abs(s.rpm) > 600 or dt > 2:
                    raise RuntimeError(f'ID{bus.node} 回零卸载未停稳：{s.q:g}°，{s.rpm:g} rpm')
                stable_samples = stable_samples+1 if home_settled(s) else 0
                if dt >= .12 and stable_samples >= 3:
                    return s
            time.sleep(.012)
        raise RuntimeError(f'ID{bus.node} 回零超时，未确认机械零点')
    except BaseException:
        # Native homing has its own abort; the outer handler then stops the axis.
        exchange(bus, 0x9C, b'\x48')
        raise


def id1_shuttle(bus, args, log, initial, scale):
    if limits(args, initial):
        raise RuntimeError('下限已触发，无法启动往返')
    if number(bus, 0x3B) != 3:
        raise RuntimeError('回零未就绪或驱动正报告故障')
    initial = id1_shuttle_reference(bus, args, log, initial)
    if not rail(bus, args, log, initial, scale, point=0):
        return
    completed = 0
    while not args.repeats or completed < args.repeats:
        for name, point in [('B', ID1_POINT_B), ('A', 0)]:
            checkpoint(args)
            current = state(bus)
            valid_drive(current)
            if not current.flags & 2 or abs(current.rpm) > 1 or abs(current.target-current.q) > 2:
                raise RuntimeError('上一段未停稳到位，无法换向')
            log('shuttle_leg', point=name, offset=point, cycle=completed+1)
            if not rail(bus, args, log, current, scale, point=point):
                return
        completed += 1
        log('shuttle_cycle', cycle=completed)


def top_search(bus, args, log, initial):
    # A stall indicates contact only. The operator marks the physical top after verification.
    data = struct.pack('>BHHBH', 1, args.slope, args.current, 0, round(args.rpm*10))
    checkpoint(args)
    log('seek_top', ack=command(bus, 0xC5, data))
    end = time.monotonic()+args.close_seconds
    held = None
    while time.monotonic() < end:
        checkpoint(args)
        s = state(bus)
        log('moving', motor=asdict(s))
        if (not s.flags & 1 or s.flags & 8 or s.q > initial.q+3 or initial.q-s.q > args.degrees
                or abs(s.rpm) > args.rpm+20 or s.mA > args.current+150):
            raise RuntimeError('寻顶超过设定范围或触发驱动保护')
        if abs(s.rpm) < 2 and s.mA >= .80*args.current:
            if held is None:
                held = time.monotonic()
            if time.monotonic()-held >= .080:
                log('top_contact_candidate', motor=asdict(stop(bus)))
                return
        else:
            held = None
        time.sleep(.008)
    raise RuntimeError('限定寻顶时间内未检测到接触')


def execute(args, log):
    if args.action not in ('status','stop'):
        require_pc_pick_axis(args.id)
    validate(args)
    stop_path = Path(tempfile.gettempdir()) / f'mango_upper_ID{args.id}_stop'
    if args.action == 'stop':
        end = time.monotonic() + 3
        while True:
            stop_path.touch()
            try:
                with connection(args.id) as bus:
                    log('stopped', motor=asdict(stop(bus, fault=True)))
                    stop_path.unlink(missing_ok=True)
                    return
            except RuntimeError as exc:
                if str(exc) != '另一调试进程正在使用 USB-CAN' or time.monotonic() >= end:
                    raise
                time.sleep(.025)
    with connection(args.id) as bus:
        args.stop_path = stop_path
        # Only discard an old idle stop request while holding exclusive ownership.
        if args.action not in ('status','reference'):
            stop_path.unlink(missing_ok=True)
        if args.cancel is not None and args.cancel.is_set():
            raise InterruptedError('操作员已停止')
        initial = ready(bus)
        opts = number(bus, 0x1A)
        log('start', motor=asdict(initial), node=args.id, action=args.action, options=opts,
            firmware=hex(number(bus, 0x1F)))
        if args.action == 'status':
            zero = None
            if bus.node in EXT_TRAVEL_DEG:
                try:
                    zero = rail_reference(bus, initial)
                except (RuntimeError, OSError, ValueError, KeyError):
                    pass  # Raw telemetry is still useful without a confirmed origin.
            log('status', motor=asdict(initial), reference_deg=zero)
            return
        if opts & 2 or not opts & 4 or opts & 16:
            raise RuntimeError('需要 X 闭环固件且 CW 为正方向')
        if args.action == 'clear-stall':
            clear_jaw_stall(bus, args, log, initial)
            return
        if args.action == 'reference':
            log('reference', reference=set_reference(bus, initial))
            return
        if args.action == 'save-auto-home':
            save_auto_home(bus, args, log, initial)
            return
        if args.action == 'enable':
            if initial.flags & 12 or abs(initial.q-initial.target) > 2 or abs(initial.rpm) > 1:
                raise RuntimeError('旧目标或驱动状态未满足使能条件')
            if bus.node in (5, 6):
                check_claw_enable(bus, initial, log)
                if initial.flags & 1:
                    log('enabled', motor=asdict(initial))
                    return
            command(bus, 0xF3, b'\xab\x01\x00')
            s = state(bus)
            if not s.flags & 1:
                raise RuntimeError('未确认驱动使能')
            log('enabled', motor=asdict(s))
            return
        valid_drive(initial)
        # A torque grip can leave the previous position target in the drive.
        # An explicit open is relative to actual position, on an already enabled axis.
        releasing_claw = bus.node in (5, 6) and args.action == 'open'
        if abs(initial.rpm) > 1 or (not releasing_claw and abs(initial.q-initial.target) > 2):
            raise RuntimeError('电机未停稳或旧目标仍有效')
        if args.action in ('up','down','in','out','pull','fruit-height','extend','retract','shuttle'):
            check_home_idle(bus)
        sight(args.vision)
        old_hb = number(bus, 0x16)
        log('settings', heartbeat_ms=old_hb, parameters={k:v for k,v in vars(args).items()
            if k not in ('cancel','log','vision','limit_file','stop_path')})
        restore_ok = True
        disable_after_fault = False
        try:
            try:
                if releasing_claw:
                    # Remove grip torque before changing settings. FE need not reset the old target.
                    initial = stop(bus)
                    valid_drive(initial)
                    check_gripper_supply(bus, log)
                heartbeat(bus, 300)
                checkpoint(args)
                scale = 100 if opts & 128 else 10
                if args.action in ('cycle', 'close', 'open'):
                    if releasing_claw:
                        current = state(bus)
                        valid_drive(current)
                        if abs(current.rpm) > 1 or abs(current.q - initial.q) > 2:
                            raise RuntimeError('松爪前实测位置不稳定')
                        initial = current
                    gripper(bus, args, log, initial, scale)
                elif args.action == 'seek-top':
                    top_search(bus, args, log, initial)
                elif args.action == 'home-top':
                    home_lift(bus, args, log, initial, scale)
                elif args.action == 'fruit-height':
                    if number(bus, 0x3B) != 3:
                        raise RuntimeError('升降轴已在回零或未就绪')
                    mark = LIFT_FRUIT_MARKS[args.fruit]
                    log('fruit_target', fruit=args.fruit, offset=mark.cw_deg_from_top)
                    rail(bus, args, log, initial, scale, point=mark.cw_deg_from_top)
                elif args.action in ('extend','retract'):
                    point = EXT_TRAVEL_DEG[bus.node] if args.action == 'extend' else 0
                    rail(bus, args, log, initial, scale, point=point)
                elif args.action == 'shuttle':
                    id1_shuttle(bus, args, log, initial, scale)
                else:
                    rail(bus, args, log, initial, scale)
            except BaseException as exc:
                log('interrupted', reason=str(exc))
                restore_ok = False
                disable_after_fault = bus.node in (5, 6) and args.action in ('cycle', 'close', 'open')
                parked = stop(bus, fault=True)
                restore_ok = True
                log('protective_stop', motor=asdict(parked))
                raise
        finally:
            # If no motion or standstill is confirmed, restore the prior setting.
            # Otherwise leave the temporary stop-on-link-loss active.
            try:
                stationary = state(bus)
                if restore_ok and abs(stationary.rpm) <= 1:
                    heartbeat(bus, old_hb)
                    log('restored', heartbeat_ms=number(bus, 0x16))
            except (TimeoutError, RuntimeError, usb.core.USBError) as exc:
                log('heartbeat_unverified', reason=str(exc))
                raise
            finally:
                if disable_after_fault:
                    # Restoring the communication timeout can re-enable this drive.
                    command(bus, 0xF3, b'\xab\x00\x00')
                    for _ in range(3):
                        time.sleep(.055)
                        parked = state(bus)
                        if parked.flags & 1 or abs(parked.rpm) > 1 or parked.mA > 150:
                            raise RuntimeError(f'ID{bus.node} 故障停机后未确认失能')
                    log('fault_disabled', motor=asdict(parked))


ACTIONS = ('status','stop','enable','reference','in','out','up','down','seek-top','close','open','cycle','shuttle',
           'home-top','fruit-height','pull','extend','retract','save-auto-home','clear-stall')
ALLOWED = {'伸缩': ('reference','in','out','extend','retract'), '升降': ('reference','up','down','seek-top','home-top','fruit-height','pull','save-auto-home'),
           '夹爪': ('close','open','cycle','clear-stall')}


def validate(args):
    if args.action == 'shuttle':
        if args.id != 1 or not isinstance(args.repeats, int) or args.repeats < 0:
            raise ValueError('两点往返仅用于 ID1，往返次数须为非负整数')
        if args.rpm > 300:
            raise ValueError('ID1 两点往返沿用实测限速，上限 300 rpm')
    elif args.id not in AXES or args.action not in ('status','stop','enable') + ALLOWED[AXES[args.id][1]]:
        raise ValueError('所选电机不支持该动作')
    if args.action == 'fruit-height' and args.fruit not in LIFT_FRUIT_MARKS:
        raise ValueError('请选择果1或果2')
    if args.action in ('fruit-height','pull','extend','retract'):
        max_rpm = pick_rail_motion(args.id)[0]
        if args.rpm > max_rpm:
            raise ValueError(f'采摘滑台速度上限为 {max_rpm} rpm')
    for val, cap in [(args.slope,65535), (args.grip_ma,5000), (args.open_ma,5000),
                     (args.grip_rpm,3000), (args.open_rpm,3000), (args.open_deg,42949672),
                     (args.close_limit,42949672), (args.close_seconds,60), (args.open_seconds,60),
                     (args.degrees,20200), (args.rpm,3000), (args.current,5000),
                     (args.accel,65535), (args.decel,65535)]:
        if not math.isfinite(val) or not 0 < val <= cap:
            raise ValueError(f'参数超出范围 {val:g}（上限 {cap:g}）')
    for val in (args.rpm,args.grip_rpm,args.open_rpm,args.degrees,args.open_deg):
        if round(val*10) < 1:
            raise ValueError('角度和转速最小步长为 0.1')


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=ACTIONS, nargs='?', default='status')
    p.add_argument('--id', type=int, choices=sorted(AXES), default=5)
    p.add_argument('--log', type=Path, help='new JSONL file (a timestamped file is created by default)')
    p.add_argument('--vision', type=Path, help='optional fresh camera-observer JSON')
    p.add_argument('--repeats', type=int, default=1, help='ID1 往返次数，0 为持续运行至停止')
    p.add_argument('--fruit', type=int, choices=sorted(LIFT_FRUIT_MARKS), help='以本轴顶端 A 为基准的果位标记')
    for flag, typ, default in [('slope',int,None),('grip-ma',int,1500),('grip-rpm',float,3000),
            ('open-rpm',float,3000),('open-deg',float,None),('open-ma',int,None),
            ('close-limit',float,5050),('close-seconds',float,2),('open-seconds',float,2),
            ('degrees',float,180),('rpm',float,60),('current',int,500),
            ('accel',int,120),('decel',int,180)]:
        p.add_argument('--'+flag, type=typ, default=default)
    p.add_argument('--bottom', choices=['unassigned','preset-only','left-high','left-low','right-high','right-low','f407'],
                   default='unassigned', help='verified lower-switch input and polarity')
    p.add_argument('--limit-file', type=Path, help='live F407 JSON: {"t":unix_time,"bottom":{"2":false,"1":true}}')
    return p


def parameters(argv):
    args = parser().parse_args(argv)
    if args.slope is None:
        args.slope = 1500 if args.id == 5 else 6000
    if args.open_ma is None:
        args.open_ma = 2000 if args.id == 5 else 3000
    if args.open_deg is None:
        args.open_deg = 3000 if args.id == 6 else 3500
    args.cancel = None
    return args


def run_logged(args, report):
    path = args.log or (log_directory()/f'ID{args.id}_{args.action}_{datetime.now():%Y%m%d_%H%M%S_%f}.jsonl')
    with path.open('x', encoding='utf8') as out:
        def log(stage, **fields):
            record = dict(t=time.time(), stage=stage, **fields)
            out.write(json.dumps(record, ensure_ascii=False)+'\n')
            out.flush()
            report(record)
        log('log_file', path=str(path))
        try:
            execute(args, log)
        except Exception as exc:
            log('error', reason=str(exc))
            raise


def main():
    import sys
    args = parameters(sys.argv[1:])
    def report(record):
        if record['stage'] not in ('moving','close','release'):
            print(json.dumps(record, ensure_ascii=False), flush=True)
    try:
        run_logged(args, report)
    except (ValueError, RuntimeError, OSError, TimeoutError, KeyError) as exc:
        raise SystemExit(str(exc)) from exc


if __name__ == '__main__':
    main()

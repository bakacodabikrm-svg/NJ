"""Return the selected upper axes to their existing power-on poses over one CAN connection."""
from dataclasses import asdict
from datetime import datetime
import json
from pathlib import Path
import tempfile
import time

import arm_usbcan as motor


GROUPS = {'全部六轴': (1, 2, 3, 4, 5, 6), '相机侧 1/3/5': (1, 3, 5), '另一侧 2/4/6': (2, 4, 6)}
ORDER = (3, 4, 1, 2, 5, 6)


def parameters(node, cancel):
    action = 'retract' if node in (3, 4) else 'up' if node in (1, 2) else 'close'
    args = motor.parameters([action, '--id', str(node)])
    args.cancel = cancel
    args.stop_path = Path(tempfile.gettempdir()) / f'mango_upper_ID{node}_stop'
    if node in (5, 6):
        args.slope, args.grip_ma, args.grip_rpm = 1500, 1500, 3000
    else:
        args.rpm, args.accel, args.decel, args.current = motor.pick_rail_motion(node)
    motor.validate(args)
    return args


def inspect_pose(bus, args, log):
    bus.node = args.id
    motor.checkpoint(args)
    current = motor.ready(bus)
    motor.valid_drive(current)
    opts = motor.number(bus, 0x1A)
    if opts & 2 or not opts & 4 or opts & 16:
        raise RuntimeError('需要 X 闭环固件且 CW 为正方向')
    scale = 100 if opts & 128 else 10
    if args.id in (5, 6):
        current = motor.check_reset_jaw(bus, args, log, current, scale)
        offset = current.q
    else:
        if abs(current.rpm) > 1 or abs(current.q-current.target) > 2:
            raise RuntimeError('滑台仍在运动或留有未完成的位置目标')
        offset = current.q - motor.rail_reference(bus, current)
        maximum = motor.EXT_TRAVEL_DEG.get(args.id, 20200)
        if not -2 <= offset <= maximum+2:
            raise RuntimeError(f'距机械零点 {offset:.1f}°，超出已确认行程')
        mv = motor.number(bus, 0x24)
        if not 11500 <= mv <= 23000:
            raise RuntimeError(f'母线电压异常 {mv/1000:.3f} V')
    return current, offset, scale


def reset_one(bus, args, log):
    current, offset, scale = inspect_pose(bus, args, log)
    jaw = args.id in (5, 6)
    at_zero = motor.jaw_at_reset_pose(current) if jaw else abs(offset) <= 2
    if at_zero:
        log('reset_at_zero', node=args.id, motor=asdict(current))
        return
    previous = motor.number(bus, 0x16)
    try:
        motor.heartbeat(bus, 300)
        motor.checkpoint(args)
        if jaw:
            motor.reset_jaw_pose(bus, args, log, current, scale)
        elif not motor.rail(bus, args, log, current, scale, point=0):
            raise RuntimeError('未到机械零点')
        motor.heartbeat(bus, previous)
    except BaseException as exc:
        try:
            parked = motor.stop(bus, fault=True)
            log('reset_stopped', node=args.id, motor=asdict(parked))
            # Writing the watchdog setting may re-enable a fault-disabled drive.
            if parked.flags & 1 and not parked.flags & 12:
                motor.heartbeat(bus, previous)
        except Exception as cleanup:
            raise RuntimeError(f'{exc}；停机或通信超时参数恢复未确认：{cleanup}') from exc
        raise


def run(nodes, cancel, report):
    if tuple(nodes) not in GROUPS.values():
        raise ValueError('未知复位范围')
    moves = [parameters(node, cancel) for node in ORDER if node in nodes]
    path = motor.log_directory() / datetime.now().strftime('上层一键复位_%Y%m%d_%H%M%S_%f.jsonl')
    completed = []
    with path.open('x', encoding='utf8') as file:
        def log(stage, **fields):
            file.write(json.dumps(dict(t=time.time(), stage=stage, **fields), ensure_ascii=False)+'\n')
            file.flush()

        node = None
        try:
            with motor.connection(moves[0].id) as bus:
                report('正在读取所选电机的状态和机械零点')
                for args in moves:
                    node = args.id
                    current, offset, _ = inspect_pose(bus, args, log)
                    log('reset_preflight', node=node, offset_deg=offset, motor=asdict(current))
                for args in moves:
                    node = args.id
                    label = {'up':'回顶端', 'retract':'收回内端', 'close':'快速收爪回零'}[args.action]
                    report(f'ID{node} {label}')
                    reset_one(bus, args, log)
                    completed.append(node)
                    log('reset_axis_complete', node=node)
                for args in moves:
                    node = args.id
                    current, offset, _ = inspect_pose(bus, args, log)
                    log('reset_final', node=node, offset_deg=offset, motor=asdict(current))
                    at_zero = motor.jaw_at_reset_pose(current) if node in (5, 6) else abs(offset) <= 2
                    if not at_zero:
                        raise RuntimeError(f'最终回读距上电零位 {offset:.1f}°，实际 {current.q:.1f}°，目标 {current.target:.1f}°')
        except Exception as exc:
            log('reset_failed', node=node, completed=completed, reason=str(exc))
            detail = f'ID{node} ' if node is not None else ''
            raise RuntimeError(f'{detail}复位中断：{exc}') from exc
        log('reset_complete', nodes=completed)
    return '复位完成 · '+ '、'.join(f'ID{n}' for n in nodes)+' 均已回到上电位置'

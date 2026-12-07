"""RDK X5 client for the dedicated Ethernet link to the F407."""
from dataclasses import dataclass
from collections import deque
from ipaddress import IPv4Address
import json
import math
import secrets
import socket
import time

import wire


ZERO = (0, 0, 0)
MAX_FRAME_AGE_S = 0.5
X5_IP, X5_PORT = "192.168.127.10", 32728
F407_IP, F407_PORT = "192.168.127.11", 32727
ACK_ERRORS = {9: "firmware only recorded the command", 11: "busy",
              12: "invalid target", 13: "chassis or arm not ready", 14: "stale target"}


class PickError(RuntimeError):
    pass


def _udp_endpoint(bind_ip, bind_port, peer_ip, peer_port):
    local, peer = IPv4Address(bind_ip), IPv4Address(peer_ip)
    for address in (local, peer):
        if address.is_unspecified or address.is_multicast or int(address) == 0xffffffff:
            raise ValueError("each end needs a unicast IPv4 address")
    if not all(isinstance(p, int) and 1 <= p <= 65535 for p in (bind_port, peer_port)):
        raise ValueError("UDP ports must be in 1..65535")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind((str(local), bind_port))
        sock.connect((str(peer), peer_port))
        sock.settimeout(.045)
        return sock
    except BaseException:
        sock.close()
        raise


@dataclass(frozen=True)
class Motion:
    received_at: float
    board_ms: int
    vx_mm_s: int
    vy_mm_s: int
    yaw_deg: float
    yaw_rate_dps: float
    gyro_valid: bool
    wheels_valid: bool
    wheel_age_ms: int
    stopped: bool
    active_job: int
    picking: bool
    bench_fixed: bool

    @classmethod
    def from_packet(cls, packet, now):
        return cls(now, packet.seq, *packet.xyz[:2], packet.xyz[2] / 10,
                   packet.claw[2] / 10, bool(packet.status & 4), bool(packet.status & 2),
                   packet.age_ms, bool(packet.status & 1), packet.job, bool(packet.status & 8),
                   bool(packet.status & 16))


class PickLink:
    def __init__(self, sock, *, clock=time.monotonic):
        self.sock = sock
        self.clock = clock
        self.job = None
        self.bench_fixed = False
        self.stopped_at = None
        self.submitted = None
        self.result = None

    @classmethod
    def open(cls, bind_ip=X5_IP, bind_port=X5_PORT, peer_ip=F407_IP, peer_port=F407_PORT):
        sock = _udp_endpoint(bind_ip, bind_port, peer_ip, peer_port)
        try:
            link = cls(sock)
            link._query_status()
            return link
        except BaseException:
            sock.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        try:
            if self.job is not None and self.submitted is None:
                self.cancel(self.job)
        finally:
            self.sock.close()

    def _query_status(self):
        self._control(wire.QUERY, self.job or secrets.randbelow(0xffffffff) + 1)

    def status(self, timeout=3.):
        """Read live motion telemetry. On this path the only transmitted opcode is QUERY."""
        deadline = self.clock() + timeout
        repeat = self.clock() + .3
        while self.clock() < deadline:
            for p in self._events():
                if p.op == wire.MOTION:
                    return Motion.from_packet(p, self.clock())
            if self.clock() >= repeat:
                self._query_status()
                repeat = self.clock() + .3
        raise TimeoutError("no valid motion telemetry from F407")

    def _control(self, op, job):
        self._write(wire.Packet(op, 0, 0, job, job, ZERO, ZERO, 0))

    def _write(self, packet):
        data = wire.encode(packet)
        if self.sock.send(data) != len(data):
            raise OSError("incomplete UDP datagram")

    def _events(self):
        try:
            data = self.sock.recv(65535)
        except socket.timeout:
            return ()
        if len(data) != wire.SIZE:
            return ()
        # The CRC parser also serves the PC serial stream. Each datagram gets a
        # fresh parser, so fragments from separate messages can never combine.
        packets = [p for p in wire.Decoder().feed(data) if p.side == 0]
        for p in packets:
            if (self.job is not None and p.job == self.job == p.seq
                    and p.op == wire.RESULT):
                self.result = p.status
        return packets

    def request_stop(self, *, bench_fixed=False):
        if self.job is not None:
            raise PickError("preceding transaction still active")
        self.job = secrets.randbelow(0xffffffff) + 1
        self.bench_fixed = bench_fixed
        self.result = self.submitted = self.stopped_at = None
        stop_op = wire.BENCH_STOP if self.bench_fixed else wire.STOP
        print(json.dumps(dict(event='requesting_stop', job=self.job, op=stop_op)), flush=True)
        self._control(stop_op, self.job)
        return self.job

    def _check_job(self, job):
        if job is None or job != self.job:
            raise PickError("transaction mismatch")

    def wait_stopped(self, job, timeout=5.0):
        self._check_job(job)
        deadline = self.clock() + timeout
        repeat = self.clock() + 0.4
        while self.clock() < deadline:
            for p in self._events():
                if p.op != wire.MOTION or p.job != job:
                    continue
                motion = Motion.from_packet(p, self.clock())
                feedback_valid = motion.gyro_valid if self.bench_fixed else motion.wheels_valid
                if motion.bench_fixed == self.bench_fixed and motion.stopped and feedback_valid:
                    self.stopped_at = motion.received_at
                    return motion
            if self.result is not None:
                raise PickError("stop transaction closed by F407")
            if self.clock() >= repeat:
                # The MCU first learns our MAC from QUERY. Repeat that handshake
                # if a lost or reordered UDP datagram made it ignore STOP.
                self._control(wire.QUERY, job)
                self._control(wire.BENCH_STOP if self.bench_fixed else wire.STOP, job)
                repeat = self.clock() + 0.4
        raise TimeoutError("no matching fixed-bench confirmation from F407" if self.bench_fixed
                           else "no matching wheel-confirmed stop from F407")

    def submit(self, job, arm, mark, extension_mm, captured_at):
        self._check_job(job)
        age = self.clock() - captured_at
        if (self.stopped_at is None or not math.isfinite(captured_at)
                or captured_at <= self.stopped_at or not 0 <= age <= MAX_FRAME_AGE_S):
            raise PickError("a fresh RGB-D pair acquired after the stop is required")
        if (self.submitted is not None or type(arm) is not int or arm != 3
                or type(mark) is not int or mark not in (1, 2)
                or not math.isfinite(extension_mm) or not 0 <= extension_mm <= 200):
            raise PickError("invalid target or already submitted")
        pkt = wire.Packet(wire.PICK, arm - 3, 15, job, job, ZERO,
                          (mark, round(10 * extension_mm), 0), math.ceil(age * 1000))
        self.submitted = pkt  # A write timeout may occur after the board has received it.
        self._write(pkt)
        print(json.dumps(dict(event='pick_sent', job=job, mark=mark, stroke_mm=extension_mm,
                              bench_fixed=self.bench_fixed)), flush=True)
        deadline = self.clock() + 2.5
        repeat = self.clock() + 0.3
        while self.clock() < deadline:
            for p in self._events():
                if (p.job == job == p.seq and p.side == pkt.side and p.op == wire.PICK_ACK
                        and p.claw == pkt.claw and p.xyz == pkt.xyz):
                    if p.status == 10:
                        return
                    if p.status in ACK_ERRORS:
                        raise PickError("F407 rejected pick: " + ACK_ERRORS[p.status])
                if (p.op == wire.MOTION and p.job == job and p.status & 8
                        and bool(p.status & 16) == self.bench_fixed):
                    return
            if self.result is not None:
                self._raise_failed_result()
                return
            if self.clock() >= repeat:
                self._control(wire.QUERY, job)
                repeat = self.clock() + 0.3
        raise TimeoutError("pick acceptance unknown; command was sent once")

    def _raise_failed_result(self):
        if self.result in (2, 3):
            raise PickError("F407 reported " + ("execution failed" if self.result == 2 else "cancellation"))

    def wait_result(self, job, timeout=60.0):
        self._check_job(job)
        if self.submitted is None:
            raise PickError("pick has not been submitted")
        deadline = self.clock() + timeout
        repeat = self.clock() + 0.5
        while self.result is None and self.clock() < deadline:
            self._events()
            if self.result is None and self.clock() >= repeat:
                self._control(wire.QUERY, job)
                repeat = self.clock() + 0.5
        if self.result is None:
            raise TimeoutError("no final result from F407; execution state unknown")
        self.job = None
        self._raise_failed_result()
        return "done"

    def cancel(self, job):
        self._check_job(job)
        if self.submitted is not None:
            raise PickError("cannot cancel an already submitted pick through vision")
        self._control(wire.CANCEL, job)
        self.job = None


ROW_PHASES = ('idle', 'scout', 'approach', 'station', 'picking', 'done', 'fault', 'wait')
ROW_REPLIES = ('', 'accepted', 'busy', 'invalid', 'stale', 'not_ready',
               'success', 'empty', 'skipped', 'fault', 'unknown')
ROW_COMMANDS = {wire.ROW_READY: 'ready', wire.ROW_PLAN: 'plan', wire.ROW_PICK: 'pick',
                wire.ROW_SKIP: 'skip', wire.ROW_QUERY: 'query', wire.ROW_READY_RIGHT: 'ready',
                wire.ROW_JOG_PLAN: 'plan', wire.ROW_RETARGET: 'retarget', wire.ROW_FINE: 'fine',
                wire.ROW_QUEUE_PICK: 'queue_pick'}


def signed_word(value, bits):
    sign = 1 << (bits - 1)
    return ((value + sign) % (2 * sign)) - sign


@dataclass(frozen=True)
class RowMotion:
    run_id: int
    target_id: int
    board_ms: int
    s_mm: int
    v_mm_s: int
    yaw_deg: float
    direction: int
    phase: str
    pose_valid: bool
    received_at: float
    goal_mm: int = 2200
    auto_pick_jog: bool = False


@dataclass(frozen=True)
class RowReceipt:
    run_id: int
    target_id: int
    command: str
    status: str
    received_at: float
    board_pick_ms: int | None = None
    board_station_ms: int | None = None
    board_stroke_mm: float | None = None


@dataclass(frozen=True)
class RowBrake:
    run_id: int
    board_ms: int
    command_mm_s: int
    decel_mm_s2: int
    distance_mm: int
    received_at: float


@dataclass(frozen=True)
class RowServo:
    run_id: int
    target_id: int
    board_ms: int
    stop_mm: int
    fine_count: int
    moving: bool
    received_at: float
    lean_mm: int | None = None
    lean_target_mm: int | None = None
    queue_pick: bool = False


class RowLink:
    """One UDP socket shared by both camera workers through a single polling thread."""
    def __init__(self, sock, *, clock=time.monotonic, right_k1=False):
        self.sock = sock
        self.clock = clock
        self.history = deque(maxlen=100)
        self.last_chassis = None
        self.retired = deque(maxlen=8)
        self.brakes = deque(maxlen=4)
        self.servo = None
        self.next_discovery = 0.
        self.state_op = wire.ROW_STATE_RIGHT_TRIGGER if right_k1 else wire.ROW_STATE
        self.ready_op = wire.ROW_READY_RIGHT if right_k1 else wire.ROW_READY

    @classmethod
    def open(cls, bind_ip=X5_IP, bind_port=X5_PORT, peer_ip=F407_IP, peer_port=F407_PORT,
             *, right_k1=False):
        return cls(_udp_endpoint(bind_ip, bind_port, peer_ip, peer_port), right_k1=right_k1)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.sock.close()

    def _write(self, packet):
        if self.sock.send(wire.encode(packet)) != wire.SIZE:
            raise OSError('incomplete UDP datagram')

    def _command(self, op, run, target, *, xyz=ZERO, claw=ZERO, captured_at=None):
        if not (type(run) is int and 1 <= run <= 0xffffffff and type(target) is int
                and 0 <= target <= 0xffffffff and (target == 0) == (op == self.ready_op)):
            raise ValueError('invalid route/target identifier')
        age = 0. if captured_at is None else self.clock() - captured_at
        if not math.isfinite(age) or not 0 <= age <= MAX_FRAME_AGE_S:
            raise PickError('stale row observation')
        self._write(wire.Packet(op, 0, 0, run, target, xyz, claw, math.ceil(age * 1000)))

    def ready(self, run_id):
        self._command(self.ready_op, run_id, 0)

    def _speed_hint(self, op, run_id, captured_at):
        if self.state_op != wire.ROW_STATE_RIGHT_TRIGGER:
            return False
        sample = self._sample_at(captured_at, run_id, scouting=True)
        if sample is None or sample[1] == 0:
            return False
        self._command(op, run_id, sample[1], captured_at=captured_at)
        return True

    def observe_right(self, run_id, captured_at):
        return self._speed_hint(wire.ROW_OBSERVE_RIGHT, run_id, captured_at)

    def clear_right(self, run_id, captured_at):
        return self._speed_hint(wire.ROW_CLEAR_RIGHT, run_id, captured_at)

    def plan(self, run_id, target_id, stop_mm, captured_at, *, source_mm):
        motion = self.history[-1][1] if self.history else None
        jog = motion is not None and motion.run_id == run_id and motion.auto_pick_jog
        goal = motion.goal_mm if jog else 2200
        if not math.isfinite(stop_mm) or not 0 <= stop_mm <= goal:
            raise ValueError('stop outside route')
        if not math.isfinite(source_mm):
            raise ValueError('invalid frame acquisition position')
        stop, source = round(stop_mm), round(source_mm)
        offset = stop - source
        if not -32768 <= offset <= 32767:
            raise ValueError('unrepresentable route observation')
        if jog:
            xyz = (signed_word(stop, 16), stop >> 16, offset)
            self._command(wire.ROW_JOG_PLAN, run_id, target_id, xyz=xyz, captured_at=captured_at)
        else:
            if not -32768 <= source <= 32767:
                raise ValueError('unrepresentable route observation')
            self._command(wire.ROW_PLAN, run_id, target_id, xyz=(stop, source, offset),
                          captured_at=captured_at)

    def pick(self, run_id, target_id, mark, extension_mm, captured_at, *, lift_deg=None):
        if (type(mark) is not int or mark not in (1, 2, 3) or not math.isfinite(extension_mm)
                or not 0 <= extension_mm <= 200):
            raise ValueError('invalid fruit mark or reach')
        if (mark==3 and (type(lift_deg) is not int or not 1000<lift_deg<11000)
                or mark!=3 and lift_deg is not None):
            raise ValueError('invalid lift angle for fruit mark')
        self._command(wire.ROW_PICK, run_id, target_id, claw=(mark, round(extension_mm * 10), lift_deg or 0),
                      captured_at=captured_at)

    def servo_at(self, motion, now):
        detail = self.servo
        if (detail is not None and detail.run_id == motion.run_id and detail.target_id == motion.target_id
                and 0 <= ((motion.board_ms-detail.board_ms) & 0xffffffff) <= 150
                and 0 <= now-detail.received_at <= .25):
            return detail
        return None

    def servo_stop(self, motion, stop, captured_at, *, fine=False, lean_mm=0):
        bracket = self._frame_bracket(captured_at, motion.run_id)
        phase = 'station' if fine else 'approach'
        detail = self.servo_at(motion, self.clock())
        if bracket is None or motion.phase != phase or detail is None:
            return False
        before, after, _, tick = bracket
        if any(m.phase != phase or m.target_id != motion.target_id or not m.pose_valid for m in (before, after)):
            return False
        if not 0 <= stop <= motion.goal_mm or not 0 <= lean_mm <= 80:
            return False
        if lean_mm and (fine or detail.lean_mm is None):
            return False
        op = wire.ROW_FINE if fine else wire.ROW_RETARGET
        self._command(op, motion.run_id, motion.target_id,
                      xyz=(signed_word(stop, 16), signed_word(stop >> 16, 16), lean_mm),
                      claw=(signed_word(tick, 16), signed_word(tick >> 16, 16), 0),
                      captured_at=captured_at)
        return True

    def queue_pick(self,motion,mark,stroke,at):
        bracket=self._frame_bracket(at,motion.run_id)
        if bracket is None or motion.phase not in ('approach','station'):
            return False
        before,after,_,tick=bracket
        if any(m.target_id!=motion.target_id or not m.pose_valid for m in (before,after)):
            return False
        self._command(wire.ROW_QUEUE_PICK,motion.run_id,motion.target_id,
                      xyz=(signed_word(tick,16),signed_word(tick>>16,16),0),
                      claw=(mark,round(stroke*10),0),captured_at=at)
        return True

    def skip(self, run_id, target_id):
        self._command(wire.ROW_SKIP, run_id, target_id)

    def query(self, run_id, target_id):
        self._command(wire.ROW_QUERY, run_id, target_id)

    def _receive(self, packet, now):
        if packet.op == wire.ROW_SERVO_STATE:
            stop = (packet.xyz[0] & 0xffff) | ((packet.xyz[1] & 0xffff) << 16)
            target = (packet.claw[0] & 0xffff) | ((packet.claw[1] & 0xffff) << 16)
            count, flags = packet.xyz[2], packet.claw[2]
            lean, goal = packet.age_ms & 0xff, packet.age_ms >> 8
            reach = bool(flags & 2)
            previous = self.servo
            if (self.state_op == wire.ROW_STATE_RIGHT_TRIGGER and not packet.side
                    and packet.job and target and stop <= 0x7fffffff and 0 <= count <= 2 and 0 <= flags <= 7
                    and (max(lean,goal) <= 80 if reach else packet.age_ms == 0)
                    and (previous is None or previous.run_id != packet.job
                         or 0 < ((packet.seq-previous.board_ms) & 0xffffffff) < 0x80000000)):
                self.servo = RowServo(packet.job, target, packet.seq, stop, count, bool(flags & 1), now,
                                      lean if reach else None, goal if reach else None,bool(flags & 4))
            return None
        if packet.op==wire.ROW_BRAKE_RIGHT:
            command,decel,distance=packet.xyz
            if (self.state_op==wire.ROW_STATE_RIGHT_TRIGGER and packet.side==packet.status==packet.age_ms==0
                    and packet.job and packet.claw==ZERO and command>=0 and decel in (350,650) and distance>=0):
                self.brakes.append(RowBrake(packet.job,packet.seq,command,decel,distance,now))
            return None
        if packet.op==wire.MOTION and packet.side==0:
            self.last_chassis=Motion.from_packet(packet,now)
            return None
        if packet.op == wire.ROW_RECEIPT and packet.claw[0] in ROW_COMMANDS:
            pickup=packet.claw[0]==wire.ROW_PICK and packet.status==1
            started=(packet.claw[1]&0xffff)|((packet.claw[2]&0xffff)<<16)
            station=(packet.xyz[0]&0xffff)|((packet.xyz[1]&0xffff)<<16)
            return RowReceipt(packet.job, packet.seq, ROW_COMMANDS[packet.claw[0]],
                              ROW_REPLIES[packet.status],now,
                              started if pickup and started else None,station if pickup and station else None,
                              packet.xyz[2]/10. if pickup and station else None)
        phase = ROW_PHASES[packet.status] if packet.status < len(ROW_PHASES) else None
        if packet.op == wire.ROW_JOG_STATE and self.state_op == wire.ROW_STATE_RIGHT_TRIGGER:
            if not packet.job or packet.age_ms & ~7:
                return None
            progress = signed_word((packet.xyz[0] & 0xffff) | ((packet.xyz[1] & 0xffff) << 16), 32)
            value = (packet.claw[1] & 0xffff) | ((packet.claw[2] & 0xffff) << 16)
            has_target = bool(packet.age_ms & 4)
            last = self.history[-1][1] if self.history else None
            goal = (last.goal_mm if last and last.run_id == packet.job else 0) if has_target else value
            direction = 1 if packet.age_ms & 2 else -1
            motion = RowMotion(packet.job, value if has_target else 0, packet.seq, progress, packet.xyz[2],
                               packet.claw[0] / 10., direction, phase, bool(packet.age_ms & 1), now, goal, True)
        else:
            if packet.op != self.state_op:
                return None
            if (packet.claw[2] not in (-1, 0, 1) or packet.age_ms not in (0, 65535) or
                    (packet.status not in (0, 6) and (not packet.job or not packet.claw[2]))):
                return None
            target = (packet.claw[0] & 0xffff) | ((packet.claw[1] & 0xffff) << 16)
            motion = RowMotion(packet.job, target, packet.seq, *packet.xyz[:2], packet.xyz[2] / 10.,
                               packet.claw[2], phase, packet.age_ms == 0, now)
        if self.history and self.history[-1][1].run_id != motion.run_id:
            if motion.run_id and motion.run_id in self.retired:
                return None
            last = self.history[-1][1]
            if ((motion.board_ms - last.board_ms) & 0xffffffff) >= 0x80000000 and now-last.received_at < .5:
                return None
            if self.history[-1][1].run_id:
                self.retired.append(self.history[-1][1].run_id)
            self.history.clear()
        tick = motion.board_ms
        if self.history:
            last_tick, last = self.history[-1]
            delta = (tick - last.board_ms) & 0xffffffff
            if not 0 < delta < 0x80000000:
                return None
            tick = last_tick + delta
        self.history.append((tick, motion))
        return motion

    def braking_at(self,motion,now):
        # Match the state/bound pair by MCU tick even if UDP packets were reordered.
        if motion.phase=='scout' and motion.pose_valid and 0<=now-motion.received_at<=.25:
            for b in reversed(self.brakes):
                if b.run_id==motion.run_id and b.board_ms==motion.board_ms and 0<=now-b.received_at<=.25:
                    return b
        return None

    def poll(self, timeout_s=0.):
        if not math.isfinite(timeout_s) or timeout_s < 0:
            raise ValueError('invalid poll timeout')
        now = self.clock()
        if now >= self.next_discovery:
            # Discovery is intentionally the original, read-only v2 QUERY.
            job = secrets.randbelow(0xffffffff) + 1
            self._write(wire.Packet(wire.QUERY, 0, 0, job, job, ZERO, ZERO, 0))
            self.next_discovery = now + .5
        events = []
        self.sock.settimeout(timeout_s)
        for _ in range(64):
            try:
                data = self.sock.recv(65535)
            except (socket.timeout, BlockingIOError):
                break
            self.sock.settimeout(0.)
            if len(data) != wire.SIZE:
                continue
            for packet in wire.Decoder().feed(data):
                event = self._receive(packet, self.clock())
                if event is not None:
                    events.append(event)
        return events

    def pose_at(self, captured_at, run_id):
        """Interpolate signed route progress at frame acquisition, without extrapolation."""
        sample = self._sample_at(captured_at, run_id)
        return sample[0] if sample is not None else None

    def _sample_at(self, captured_at, run_id, *, scouting=False):
        bracket = self._frame_bracket(captured_at, run_id)
        if bracket is None:
            return None
        a,b,part,board_ms = bracket
        if not (a.pose_valid and b.pose_valid):
            return None
        latest=self.history[-1][1]
        if scouting and (latest.phase!='scout' or not latest.pose_valid or a.phase!='scout' or b.phase!='scout'):
            return None
        return a.s_mm+(b.s_mm-a.s_mm)*part,board_ms

    def frame_state_at(self,captured_at,run_id):
        """Telemetry at exposure for offline replay, including invalid bracketing poses."""
        bracket=self._frame_bracket(captured_at,run_id)
        if bracket is None:
            return None
        a,b,part,board_ms=bracket
        valid=a.pose_valid and b.pose_valid
        yaw_step=(b.yaw_deg-a.yaw_deg+180.)%360.-180.
        return {'board_ms':board_ms, 'phase':b.phase if part==1. else a.phase,
                'bracket_phases':[a.phase,b.phase], 'pose_valid':valid,
                's_mm':round(a.s_mm+(b.s_mm-a.s_mm)*part,2) if valid else None,
                'v_mm_s':round(a.v_mm_s+(b.v_mm_s-a.v_mm_s)*part,2) if valid else None,
                'yaw_deg':round((a.yaw_deg+yaw_step*part+180.)%360.-180.,2) if valid else None}

    def _frame_bracket(self,captured_at,run_id):
        if (not math.isfinite(captured_at) or len(self.history) < 2 or
                self.history[-1][1].run_id != run_id or
                self.clock() - self.history[-1][1].received_at > .20):
            return None
        # Connected direct Ethernet: anchor board ticks to the earliest arrival
        # offset, not the scheduling delay of the last Python poll. Each pair
        # keeps its MCU interval even when multiple datagrams are read together.
        offset = min(m.received_at - tick * .001 for tick, m in self.history)
        wanted = (captured_at - offset) * 1000.
        previous = None
        for tick, m in self.history:
            if previous is not None and previous[0] <= wanted <= tick:
                before, a = previous
                if tick-before > 200:
                    return None
                return a,m,(wanted-before)/(tick-before),round(wanted)&0xffffffff
            previous = tick, m
        return None

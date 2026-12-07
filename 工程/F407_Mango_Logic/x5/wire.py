"""X5/F407 fixed-length little-endian protocol v2. Units are mm and ms."""
from binascii import crc_hqx
from dataclasses import dataclass
from struct import Struct

SYNC = b'\xa5\x5a'
VERSION = 2
BODY = Struct('<BBBBII3h3hH')
SIZE = 2 + BODY.size + 2

PICK, PICK_ACK, STOP, MOTION, RESULT, CANCEL, QUERY, BENCH_STOP = range(8, 16)
ROW_STATE, ROW_READY, ROW_PLAN, ROW_PICK, ROW_SKIP, ROW_QUERY, ROW_RECEIPT = range(16, 23)
ROW_STATE_RIGHT_TRIGGER, ROW_READY_RIGHT = 23, 24
ROW_OBSERVE_RIGHT = 25
ROW_CLEAR_RIGHT = 26
ROW_BRAKE_RIGHT = 27
ROW_JOG_STATE, ROW_JOG_PLAN = 28, 29
ROW_RETARGET, ROW_FINE, ROW_SERVO_STATE = 30, 31, 32
ROW_QUEUE_PICK = 33


def valid_status(op, status):
    if 1 <= op <= PICK_ACK:
        return status <= (14 if op == PICK_ACK else 8) or (op == PICK and status == 15)
    if op in (STOP, CANCEL, QUERY, BENCH_STOP):
        return status == 0
    if op == MOTION:
        return status <= 31
    if op in (ROW_STATE, ROW_STATE_RIGHT_TRIGGER, ROW_JOG_STATE):
        return 0 <= status <= 7
    if (ROW_READY <= op <= ROW_QUERY or ROW_JOG_PLAN <= op <= ROW_QUEUE_PICK
            or op in (ROW_READY_RIGHT, ROW_OBSERVE_RIGHT, ROW_CLEAR_RIGHT, ROW_BRAKE_RIGHT)):
        return status == 0
    if op == ROW_RECEIPT:
        return 1 <= status <= 10
    return op == RESULT and 1 <= status <= 3

@dataclass(frozen=True)
class Packet:
    op: int
    side: int
    status: int
    job: int
    seq: int
    xyz: tuple
    claw: tuple
    age_ms: int

def encode(p):
    body = BODY.pack(VERSION, p.op, p.side, p.status, p.job, p.seq, *p.xyz, *p.claw, p.age_ms)
    return SYNC + body + crc_hqx(body, 0xffff).to_bytes(2, 'little')

class Decoder:
    def __init__(self):
        self.data = bytearray()

    def feed(self, chunk):
        self.data.extend(chunk)
        result = []
        while True:
            start = self.data.find(SYNC)
            if start < 0:
                self.data[:] = self.data[-1:] if self.data[-1:] == SYNC[:1] else b''
                break
            del self.data[:start]
            if len(self.data) < SIZE:
                break
            body = self.data[2:SIZE-2]
            ver, op, side, status, job, seq, *values = BODY.unpack(body)
            if (ver == VERSION and side < 2 and (op < ROW_STATE or side == 0) and valid_status(op, status) and
                    crc_hqx(body, 0xffff) == int.from_bytes(self.data[SIZE-2:SIZE], 'little')):
                result.append(Packet(op, side, status, job, seq, tuple(values[:3]),
                                     tuple(values[3:6]), values[6]))
                del self.data[:SIZE]
            else:
                del self.data[0]
        return result

"""Exercise the UDP transaction client and the production binary codec."""
import sys
from collections import deque
import json
import socket
import subprocess
import threading
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "x5"))

import wire
from x5_pick_link import PickError, PickLink


class Port:
    def __init__(self):
        self.rx = deque()
        self.tx = []
        self.now = 10.0
        self.answer_query = None

    def clock(self):
        return self.now

    def recv(self, size):
        self.now += .015
        if not self.rx:
            raise socket.timeout
        return self.rx.popleft()

    def send(self, data):
        p, = wire.Decoder().feed(data)
        self.tx.append(p)
        if p.op == wire.QUERY and self.answer_query is not None:
            self.rx.append(wire.encode(self.answer_query))
        return len(data)

    def reply(self, op, job, status, seq=None, claw=(0, 0, 0)):
        p = wire.Packet(op, 0, status, job, job if seq is None else seq,
                        (0, 0, 0), claw, 0)
        self.rx.append(wire.encode(p))
        return p


class LinkTest(unittest.TestCase):
    def setUp(self):
        self.port = Port()
        self.link = PickLink(self.port, clock=self.port.clock)
        self.job = self.link.request_stop()

    def stop(self):
        self.port.reply(wire.MOTION, self.job, 7, 123)
        motion = self.link.wait_stopped(self.job)
        self.port.now += .01
        return motion

    def test_lost_ack_and_result_query_never_resubmits(self):
        self.port.reply(wire.MOTION, self.job ^ 1, 7, 121)
        self.port.reply(wire.MOTION, self.job, 2, 122)
        motion = self.stop()
        self.assertEqual(motion.board_ms, 123)
        t = self.port.now
        self.port.answer_query = wire.Packet(wire.PICK_ACK, 0, 10, self.job, self.job,
                                             (0, 0, 0), (2, 1843, 0), 0)
        self.link.submit(self.job, 3, 2, 184.3, t)
        self.port.answer_query = wire.Packet(wire.RESULT, 0, 1, self.job, self.job,
                                             (0, 0, 0), (0, 0, 0), 0)
        self.assertEqual(self.link.wait_result(self.job), "done")
        self.assertEqual(sum(p.op == wire.PICK for p in self.port.tx), 1)
        self.assertTrue(any(p.op == wire.QUERY for p in self.port.tx))

    def test_second_arm_is_rejected_before_any_pick_is_written(self):
        self.stop()
        self.assertRaises(PickError, self.link.submit, self.job, 4, 1, 100, self.port.now)
        self.assertIsNone(self.link.submitted)
        self.assertNotIn(wire.PICK, [p.op for p in self.port.tx])

    def test_old_frame_and_caliper_limits(self):
        self.assertRaises(PickError, self.link.submit, self.job, 3, 1, 10, self.port.now)
        motion = self.stop()
        self.assertRaises(PickError, self.link.submit, self.job, 3, 1, 10, motion.received_at)
        self.assertRaises(PickError, self.link.submit, self.job, 3, 2, 201, self.port.now)
        self.port.now += 1
        self.assertRaises(PickError, self.link.submit, self.job, 3, 1, 10, motion.received_at + .01)
        self.link.cancel(self.job)
        self.assertEqual([p.op for p in self.port.tx], [wire.STOP, wire.CANCEL])

    def test_fault_and_crc(self):
        self.stop()
        corrupt = bytearray(wire.encode(wire.Packet(wire.RESULT, 0, 1, self.job, self.job,
                                                     (0, 0, 0), (0, 0, 0), 0)))
        corrupt[-1] ^= 0x10
        self.port.rx.append(corrupt)
        self.port.reply(wire.RESULT, self.job, 2)
        self.assertRaises(PickError, self.link.submit, self.job, 3, 1, 140, self.port.now)
        self.assertEqual(self.link.result, 2)

    def test_missing_udp_feedback(self):
        self.port.reply(wire.MOTION, self.job, 1, 120)  # unusable wheels
        self.assertRaises(TimeoutError, self.link.wait_stopped, self.job, .5)
        self.assertFalse(any(p.op == wire.PICK for p in self.port.tx))

    def test_bench_requires_matching_job_bench_bit_and_fresh_gyro(self):
        self.link.cancel(self.job)
        self.job = self.link.request_stop(bench_fixed=True)
        self.assertEqual(self.port.tx[-1].op, wire.BENCH_STOP)
        self.port.reply(wire.MOTION, self.job, 7, 101)  # standard wheel-confirmed stop
        self.port.reply(wire.MOTION, self.job, 17, 102)  # fixed bench, stale IMU
        self.port.reply(wire.MOTION, self.job ^ 1, 21, 103)
        with self.assertRaises(TimeoutError):
            self.link.wait_stopped(self.job, .5)
        self.assertEqual([p.op for p in self.port.tx[-2:]], [wire.QUERY, wire.BENCH_STOP])
        self.port.reply(wire.MOTION, self.job, 21, 104)  # bench, ready, fresh IMU only
        motion = self.link.wait_stopped(self.job)
        self.assertEqual(motion.board_ms, 104)
        self.assertTrue(motion.bench_fixed)
        self.assertFalse(motion.wheels_valid)
        self.port.now += .01
        self.port.reply(wire.PICK_ACK, self.job, 10, claw=(2, 1600, 0))
        self.link.submit(self.job, 3, 2, 160., self.port.now)
        self.port.reply(wire.RESULT, self.job, 1)
        self.assertEqual(self.link.wait_result(self.job), 'done')
        self.assertEqual(sum(p.op == wire.PICK for p in self.port.tx), 1)

    def test_normal_stop_rejects_bench_even_with_valid_wheels(self):
        self.port.reply(wire.MOTION, self.job, 23, 34)
        with self.assertRaises(TimeoutError):
            self.link.wait_stopped(self.job, .2)
        self.assertIsNone(self.link.stopped_at)


def loopback_socket():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", 0))
    sock.settimeout(2.)
    return sock


class LoopbackTest(unittest.TestCase):
    def setUp(self):
        self.peer = loopback_socket()
        self.addCleanup(self.peer.close)
        with loopback_socket() as reserved:
            self.local = reserved.getsockname()
        self.peer_addr = self.peer.getsockname()

    def open(self):
        return PickLink.open(*self.local, *self.peer_addr)

    def receive(self):
        data, source = self.peer.recvfrom(1024)
        self.assertEqual(source, self.local)
        p, = wire.Decoder().feed(data)
        return p

    def test_probe_filters_wrong_sender_crc_fragment_and_oversize(self):
        def motion(tick):
            return wire.encode(wire.Packet(wire.MOTION, 0, 6, 0, tick, (0, 0, 0), (0, 0, 0), 0))

        with self.open() as link, loopback_socket() as other:
            self.assertEqual(self.receive().op, wire.QUERY)
            bad = motion(1)
            other.sendto(bad, self.local)
            for fragment in [bad[:10], bad[10:], bad + b'X', bad + bad,
                             bytes([bad[0] ^ 1]) + bad[1:], bad[:-1] + bytes([bad[-1]^1])]:
                self.peer.sendto(fragment, self.local)
            self.peer.sendto(motion(25), self.local)
            self.assertEqual(link.status(.6).board_ms, 25)
        # Opening, checking and closing a healthy link never transmits a motion command.
        self.peer.settimeout(.06)
        with self.assertRaises(socket.timeout):
            self.peer.recvfrom(1024)

    def test_complete_transaction_recovers_lost_ack_over_real_udp(self):
        opcodes = []
        faults = []
        def firmware():
            try:
                while True:
                    p = self.receive()
                    opcodes.append(p.op)
                    if p.op == wire.QUERY and len(opcodes) == 1:
                        continue
                    if p.op == wire.PICK:
                        continue  # lose only the acceptance acknowledgement
                    if p.op == wire.STOP:
                        reply = wire.Packet(wire.MOTION, 0, 7, p.job, 100, (0, 0, 0), (0, 0, 0), 0)
                    elif p.op == wire.QUERY:
                        reply = wire.Packet(wire.RESULT, 0, 1, p.job, p.seq, (0, 0, 0), (0, 0, 0), 0)
                    else:
                        raise AssertionError(p)
                    self.peer.sendto(wire.encode(reply), self.local)
                    if reply.op == wire.RESULT:
                        return
            except BaseException as exc:
                faults.append(exc)
        worker = threading.Thread(target=firmware)
        worker.start()
        try:
            with self.open() as link:
                job = link.request_stop()
                link.wait_stopped(job)
                link.submit(job, 3, 2, 160., captured_at=link.clock())
                self.assertEqual(link.wait_result(job), 'done')
        finally:
            worker.join(3.)
        self.assertFalse(worker.is_alive())
        self.assertFalse(faults, faults)
        self.assertEqual(opcodes, [wire.QUERY, wire.STOP, wire.PICK, wire.QUERY])

    def test_unregistered_peer_recovers_when_initial_query_is_lost_or_delayed(self):
        for lost in (True, False):
            with self.subTest(first_query_lost=lost):
                opcodes, faults = [], []
                def firmware():
                    try:
                        learned = False
                        while True:
                            p = self.receive()
                            opcodes.append(p.op)
                            if p.op == wire.QUERY:
                                if len(opcodes)>1:
                                    learned = True
                                continue
                            if p.op != wire.STOP:
                                raise AssertionError(p)
                            if not learned:
                                # Emulate firmware ignoring STOP before it processes
                                # an initial QUERY that was delayed or never arrived.
                                learned = not lost
                                continue
                            reply = wire.Packet(wire.MOTION, 0, 7, p.job, 100, (0, 0, 0), (0, 0, 0), 0)
                            self.peer.sendto(wire.encode(reply), self.local)
                            return
                    except BaseException as exc:
                        faults.append(exc)
                worker = threading.Thread(target=firmware)
                worker.start()
                with self.open() as link:
                    try:
                        self.assertTrue(link.wait_stopped(link.request_stop(), timeout=1.5).stopped)
                    finally:
                        worker.join(3.)
                self.assertFalse(faults, faults)
                self.assertEqual(opcodes, [wire.QUERY, wire.STOP, wire.QUERY, wire.STOP])
                self.assertEqual(self.receive().op, wire.CANCEL)

    def test_link_status_cli_does_not_open_camera_or_load_model(self):
        entry = Path(__file__).resolve().parents[1] / "x5/rdk_pick.py"
        args = [sys.executable, "-B", str(entry), "--link-status", "--timeout", "1",
                "--model", "no-such-model.onnx", "--factory", "no-such-camera-directory",
                "--bind-ip", self.local[0], "--bind-port", str(self.local[1]),
                "--peer-ip", self.peer_addr[0], "--peer-port", str(self.peer_addr[1])]
        with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as cli:
            try:
                self.peer.settimeout(15.)
                self.assertEqual(self.receive().op, wire.QUERY)
                reply = wire.Packet(wire.MOTION, 0, 6, 0, 2460, (3, 7, 30), (0, 0, 0), 10)
                self.peer.sendto(wire.encode(reply), self.local)
                out, err = cli.communicate(timeout=5.)
                self.assertEqual(cli.returncode, 0, err)
                status = json.loads(out)
                self.assertEqual((status["board_ms"], status["vx_mm_s"]), (2460, 3))
            finally:
                if cli.poll() is None:
                    cli.kill()

    def test_bench_cli_requires_single_execute(self):
        entry = Path(__file__).resolve().parents[1] / "x5/rdk_pick.py"
        for args in [[], ["--link-status"], ["--execute", "--continuous"]]:
            with self.subTest(args=args):
                cli = subprocess.run([sys.executable, "-B", str(entry), "--bench-fixed", *args],
                                     capture_output=True, text=True)
                self.assertEqual(cli.returncode, 2)
                self.assertIn('--bench-fixed requires a single --execute', cli.stderr)


if __name__ == "__main__":
    unittest.main()

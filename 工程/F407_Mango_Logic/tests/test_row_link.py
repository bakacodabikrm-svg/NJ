import socket
import sys
import unittest
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'x5'))
import wire
from x5_pick_link import PickError, RowLink


class DatagramQueue:
    def __init__(self):
        self.sent = []
        self.queue = deque()

    def settimeout(self, timeout):
        pass

    def recv(self, length):
        if not self.queue:
            raise socket.timeout
        return self.queue.popleft()

    def send(self, data):
        self.sent.extend(wire.Decoder().feed(data))
        return len(data)


class RowLinkTest(unittest.TestCase):
    def setUp(self):
        self.sock = DatagramQueue()
        self.now = 5.
        self.link = RowLink(self.sock, clock=lambda: self.now)

    def motion(self, t, s, *, phase=1, valid=True, run=5):
        self.sock.queue.append(wire.encode(wire.Packet(
            wire.ROW_STATE, 0, phase, run, t & 0xffffffff,
            (s, 100, -531), (2, -1, -1), 0 if valid else 65535)))

    def test_poll_and_frame_time_reconstruction(self):
        self.motion(0xfffffff0, 0)
        m, = self.link.poll()
        self.assertEqual((m.phase, m.target_id, m.direction), ('scout', 0xffff0002, -1))
        self.assertEqual(self.sock.sent[0].op, wire.QUERY)
        self.now += .104
        self.motion(0xfffffff0+50, 5)
        self.motion(0xfffffff0+100, 10)
        self.assertEqual(len(self.link.poll()), 2)
        self.assertAlmostEqual(self.link.pose_at(5.075, 5), 7.5, places=4)
        self.motion(0xfffffff0+50, 5)
        self.assertEqual(self.link.poll(), [])
        self.now += .050
        self.motion(0xfffffff0+150, 15, valid=False)
        self.link.poll()
        self.assertIsNone(self.link.pose_at(5.12, 5))
        self.assertIsNone(self.link.pose_at(5.075, 6))
        self.now += .4
        self.assertIsNone(self.link.pose_at(5.075, 5))

    def test_logged_frame_motion_keeps_the_board_time_and_validity(self):
        self.motion(1000,40)
        self.link.poll()
        self.now+=.1
        self.motion(1100,90)
        self.link.poll()
        sample=self.link.frame_state_at(5.06,5)
        self.assertEqual((sample['board_ms'],sample['s_mm'],sample['v_mm_s'],sample['yaw_deg']),
                         (1060,70.,100.,-53.1))
        self.assertTrue(sample['pose_valid'])
        self.now+=.1
        self.motion(1200,110,valid=False)
        self.link.poll()
        invalid=self.link.frame_state_at(5.15,5)
        self.assertEqual((invalid['board_ms'],invalid['phase'],invalid['s_mm']), (1150,'scout',None))
        self.assertFalse(invalid['pose_valid'])
        self.assertIsNone(self.link.frame_state_at(4.99,5))

    def test_commands_freshness_and_results(self):
        self.link.ready(7)
        self.link.plan(7, 1, 859.7, self.now-.3, source_mm=861.3)
        self.link.pick(7, 1, 1, 157.6, self.now)
        self.link.skip(7, 1)
        self.link.query(7, 1)
        self.assertEqual([(p.op, p.job, p.seq) for p in self.sock.sent],
                         [(17, 7, 0), (18, 7, 1), (19, 7, 1), (20, 7, 1), (21, 7, 1)])
        self.assertEqual(self.sock.sent[1].xyz, (860, 861, -1))
        self.assertEqual(self.sock.sent[2].claw, (1, 1576, 0))
        self.link.pick(7,2,3,194.22,self.now,lift_deg=5473)
        self.assertEqual((self.sock.sent[-1].op,self.sock.sent[-1].claw),(19,(3,1942,5473)))
        for mark,degree in [(1,5473),(2,5473),(3,None),(3,1000),(3,11000),(3,12.9)]:
            with self.assertRaises(ValueError):
                self.link.pick(7,2,mark,150,self.now,lift_deg=degree)
        with self.assertRaises(ValueError):
            self.link.pick(7, 1, 1, 201., self.now)
        with self.assertRaises(PickError):
            self.link.plan(7, 2, 1500, self.now-.6, source_mm=1300)
        with self.assertRaises(ValueError):
            self.link.plan(7, 2, 2200, self.now, source_mm=-32000)
        self.sock.queue.append(wire.encode(wire.Packet(
            wire.ROW_RECEIPT, 0, 7, 7, 1, (0, 0, 0), (wire.ROW_QUERY, 0, 0), 0)))
        ack, = self.link.poll()
        self.assertEqual((ack.run_id, ack.target_id, ack.command, ack.status), (7, 1, 'query', 'empty'))

    def test_long_jog_state_and_plan_then_use_existing_pick(self):
        link = RowLink(self.sock, clock=lambda: self.now, right_k1=True)
        state = wire.Packet(wire.ROW_JOG_STATE, 0, 1, 5, 1000,
                            (4464, 1, 100), (-531, 14464, 1), 3)
        self.sock.queue.append(wire.encode(state))
        motion, = link.poll()
        self.assertEqual((motion.s_mm, motion.goal_mm, motion.direction, motion.yaw_deg),
                         (70000, 80000, 1, -53.1))
        link.plan(5, 2, 70100, self.now, source_mm=70000)
        self.assertEqual((self.sock.sent[-1].op, self.sock.sent[-1].xyz),
                         (wire.ROW_JOG_PLAN, (4564, 1, 100)))
        with self.assertRaises(ValueError):
            link.plan(5, 2, 80001, self.now, source_mm=80000)
        link.pick(5, 2, 2, 150., self.now)
        self.assertEqual(self.sock.sent[-1].op, wire.ROW_PICK)

    def test_observation_uses_exposure_board_tick_and_no_target_fields(self):
        link = RowLink(self.sock, clock=lambda: self.now, right_k1=True)

        def receive(stamp, phase=1, age=0):
            event = wire.Packet(23,0,phase,5,stamp,(20,500,0),(0,0,-1),age)
            link._receive(event,self.now)

        receive(0xfffffff0)
        self.now += .050
        receive(34)
        self.assertTrue(link.observe_right(5,self.now-.010))
        hint, = self.sock.sent
        self.assertEqual((hint.op,hint.job,hint.seq,hint.xyz,hint.claw),
                         (25,5,24,(0,0,0),(0,0,0)))
        self.assertTrue(link.clear_right(5,self.now-.010))
        clear=self.sock.sent[-1]
        self.assertEqual((clear.op,clear.job,clear.seq,clear.xyz,clear.claw),
                         (26,5,24,(0,0,0),(0,0,0)))
        self.assertIn(hint.age_ms,(10,11))
        self.assertFalse(self.link.observe_right(5,self.now-.01))
        self.assertFalse(link.observe_right(99,self.now-.01))
        self.assertFalse(link.observe_right(5,self.now-.1))
        self.now += .050
        receive(84,age=65535)
        self.assertFalse(link.observe_right(5,self.now-.01))
        self.now += .050
        receive(134,phase=3)
        self.assertFalse(link.observe_right(5,self.now-.01))
        self.assertFalse(link.clear_right(5,self.now-.01))
        self.assertEqual(len(self.sock.sent),2)

    def test_brake_telemetry_pairs_by_run_and_tick_in_either_udp_order(self):
        link=RowLink(self.sock,clock=lambda:self.now,right_k1=True)
        state=wire.Packet(23,0,1,7,0xffffffff,(500,80,0),(0,0,-1),0)
        brake=wire.Packet(27,0,0,7,0xffffffff,(220,350,144),(0,0,0),0)
        self.assertEqual(wire.Decoder().feed(wire.encode(brake)),[brake])
        link._receive(brake,self.now)
        motion=link._receive(state,self.now)
        self.assertEqual(link.braking_at(motion,self.now).distance_mm,144)
        self.assertIsNone(link.braking_at(motion,self.now+.3))
        state=wire.Packet(23,0,1,7,49,(505,76,0),(0,0,-1),0)
        self.now+=.05
        motion=link._receive(state,self.now)
        self.assertIsNone(link.braking_at(motion,self.now))
        for packet in (wire.Packet(27,0,0,6,49,(210,350,135),(0,0,0),0),
                       wire.Packet(27,0,0,7,49,(210,350,135),(1,0,0),0)):
            link._receive(packet,self.now)
            self.assertIsNone(link.braking_at(motion,self.now))
        link._receive(wire.Packet(27,0,0,7,49,(155,650,88),(0,0,0),0),self.now)
        self.assertEqual(link.braking_at(motion,self.now).decel_mm_s2,650)
        self.assertIsNone(self.link._receive(brake,self.now))
        self.assertEqual(len(self.link.brakes),0)

    def test_servo_uses_same_target_and_exposure_after_phase_change(self):
        link=RowLink(self.sock,clock=lambda:self.now,right_k1=True)
        def state(tick,phase):
            self.now=5.+(tick-1000)/1000.
            return link._receive(wire.Packet(23,0,phase,7,tick,(500,0,0),(9,0,-1),0),self.now)
        state(1000,2)
        motion=state(1050,2)
        self.assertFalse(link.servo_stop(motion,515,5.02))
        detail=wire.Packet(wire.ROW_SERVO_STATE,0,0,7,1050,(510,0,0),(9,0,0),0)
        for packet in wire.Decoder().feed(wire.encode(detail)):
            link._receive(packet,self.now)
        self.assertTrue(link.servo_stop(motion,515,5.02))
        approach=self.sock.sent[-1]
        self.assertEqual((approach.op,approach.job,approach.seq,approach.claw[0]),
                         (wire.ROW_RETARGET,7,9,1020))
        self.assertFalse(link.servo_stop(motion,515,5.02,lean_mm=45))
        motion=state(1100,2)
        reach=wire.Packet(wire.ROW_SERVO_STATE,0,0,7,1100,(515,0,0),(9,0,2),0x2010)
        link._receive(reach,self.now)
        self.assertEqual(link.servo_at(motion,self.now).lean_mm,16)
        self.assertTrue(link.servo_stop(motion,515,5.07,lean_mm=45))
        self.assertEqual(self.sock.sent[-1].xyz,(515,0,45))
        motion=state(1150,3)
        self.assertFalse(link.servo_stop(motion,495,5.12,fine=True))
        motion=state(1200,3)
        self.assertTrue(link.servo_stop(motion,495,5.17,fine=True))
        self.assertEqual((self.sock.sent[-1].op,self.sock.sent[-1].xyz),(wire.ROW_FINE,(495,0,0)))
        self.assertTrue(link.queue_pick(motion,2,191.4,5.17))
        queued=self.sock.sent[-1]
        self.assertEqual((queued.op,queued.job,queued.seq,queued.xyz,queued.claw),
                         (wire.ROW_QUEUE_PICK,7,9,(1170,0,0),(2,1914,0)))
        ack=link._receive(wire.Packet(wire.ROW_RECEIPT,0,1,7,9,(1200,0,1914),
                                      (wire.ROW_PICK,1200,0),0),self.now)
        self.assertEqual((ack.board_station_ms,ack.board_pick_ms,ack.board_stroke_mm),(1200,1200,191.4))

    def test_k1_and_regular_routes_receive_only_their_own_state_and_ready(self):
        for right_mode, state, ready in ((True, 23, 24), (False, 16, 17)):
            link=RowLink(self.sock,clock=lambda:self.now,right_k1=right_mode)
            for op in (wire.ROW_STATE,wire.ROW_STATE_RIGHT_TRIGGER):
                self.sock.queue.append(wire.encode(wire.Packet(op,0,7,100+op,50,
                    (0,0,5),(0,0,-1),65535)))
            event,=link.poll()
            self.assertEqual((event.phase,event.run_id,event.direction),('wait',100+state,-1))
            link.ready(event.run_id)
            self.assertEqual((self.sock.sent[-1].op,self.sock.sent[-1].seq),(ready,0))
            link.pick(event.run_id,1,2,160,self.now)
            pick=self.sock.sent[-1]
            self.assertEqual((pick.op,pick.side,pick.claw),(wire.ROW_PICK,0,(2,1600,0)))


if __name__ == '__main__':
    unittest.main()

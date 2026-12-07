"""Exercise reset sequencing with simulated encoder feedback and a single simulated bus."""
from contextlib import contextmanager, ExitStack
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'x5'))
import upper_reset as reset


ALL = (1, 2, 3, 4, 5, 6)
FRONT = (1, 3, 5)
REAR = (2, 4, 6)


class ResetTests(unittest.TestCase):
    def setUp(self):
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.folder = Path(self.stack.enter_context(tempfile.TemporaryDirectory()))
        self.bus = SimpleNamespace(node=None)
        self.cancel = threading.Event()
        self.events = []
        self.pose = {1: 1000., 2: 900., 3: 6100., 4: 2000., 5: -3500., 6: -3000.}
        self.move_failure = self.cancel_during = self.offline_node = self.undervoltage = None
        self.drift_after_last_jaw = False
        replacements = dict(connection=self.connection, log_directory=lambda: self.folder,
                            ready=self.feedback, state=self.feedback, number=self.number,
                            read_home_settings=self.home_settings, check_reset_jaw=self.check_jaw,
                            reset_jaw_pose=self.jaw, rail=self.rail, stop=self.stop,
                            heartbeat=self.heartbeat, checkpoint=self.checkpoint)
        for name, replacement in replacements.items():
            self.stack.enter_context(patch.object(reset.motor, name, replacement))
        for name in ('command', 'exchange'):
            self.stack.enter_context(patch.object(reset.motor, name, side_effect=AssertionError('unexpected CAN I/O')))

    @contextmanager
    def connection(self, node):
        self.bus.node = node
        self.events.append(('connect', node))
        try:
            yield self.bus
        finally:
            self.events.append(('disconnect', self.bus.node))

    def feedback(self, bus):
        self.assertIs(bus, self.bus)
        self.events.append(('read', bus.node))
        if bus.node == self.offline_node:
            raise TimeoutError('模拟无反馈')
        q = self.pose[bus.node]
        return reset.motor.State(q, 0., 30, 3, q)

    def number(self, bus, op):
        self.events.append((op, bus.node))
        if op == 0x24 and self.undervoltage == bus.node:
            return 9000
        return {0x1A: 4, 0x3B: 3, 0x24: 15100, 0x16: 150}[op]

    def home_settings(self, bus):
        self.events.append(('reference', bus.node))
        return bytes((2, 1)) + bytes(12) + bytes((1,))

    def check_jaw(self, bus, args, log, initial, scale):
        self.assertEqual((bus.node, scale), (args.id, 10))
        self.events.append(('jaw_check', bus.node))
        return initial

    def checkpoint(self, args):
        if args.cancel.is_set():
            raise InterruptedError('操作员已停止')

    def heartbeat(self, bus, ms):
        self.events.append((f'heartbeat_{ms}', bus.node))

    def move(self, node):
        self.events.append(('move', node))
        if node == self.move_failure:
            raise RuntimeError('模拟运动失效')
        if node == self.cancel_during:
            self.cancel.set()
            raise InterruptedError('操作员已停止')
        self.pose[node] = 0.
        if self.drift_after_last_jaw and node == 6:
            self.pose[3] = 11.

    def rail(self, bus, args, log, initial, scale, *, point):
        self.assertEqual((args.id, scale, point), (bus.node, 10, 0))
        self.assertEqual(args.action, 'retract' if bus.node in (3, 4) else 'up')
        self.move(bus.node)
        return True

    def jaw(self, bus, args, log, initial, scale):
        self.assertIn(bus.node, (5, 6))
        self.assertEqual(args.id, bus.node)
        self.move(bus.node)
        return self.feedback(bus)

    def stop(self, bus, *, fault=False):
        self.assertTrue(fault)
        self.events.append(('stop', bus.node))
        return self.feedback(bus)

    def start(self, nodes):
        return reset.run(nodes, self.cancel, lambda message: None)

    def nodes_for(self, name):
        return [node for kind, node in self.events if kind == name]

    def test_preflight_each_selected_axis_then_retract_lift_jaws_and_verify_positions(self):
        for nodes, order in [(FRONT, [3,1,5]), (REAR, [4,2,6]), (ALL, [3,4,1,2,5,6])]:
            with self.subTest(nodes=nodes):
                self.events.clear()
                self.pose.update({n: -1000. if n >= 5 else 1000. for n in nodes})
                self.start(nodes)
                self.assertEqual(self.nodes_for('move'), order)
                self.assertEqual(len(self.nodes_for('connect')), 1)
                first = self.events.index(('move', order[0]))
                before = set(self.events[:first])
                for node in nodes:
                    self.assertIn(('read', node), before)
                    self.assertIn((0x1A, node), before)
                    if node < 5:
                        for check in (0x3B, 'reference', 0x24):
                            self.assertIn((check, node), before)
                    else:
                        self.assertIn(('jaw_check', node), before)
                last = self.events.index(('move', order[-1]))
                self.assertTrue({('read', n) for n in nodes} <= set(self.events[last+1:]))

    def test_any_preflight_failure_prevents_all_motion(self):
        for setting, node in [('offline_node', 6), ('undervoltage', 2)]:
            with self.subTest(failure=setting):
                self.events.clear()
                setattr(self, setting, node)
                with self.assertRaisesRegex(RuntimeError, f'ID{node}'):
                    self.start(ALL)
                self.assertFalse(self.nodes_for('move'))
                self.assertFalse(self.nodes_for('heartbeat_300'))
                setattr(self, setting, None)

    def test_stops_active_rear_axis_and_does_not_advance_on_error(self):
        for failing, expected in [(4, [4]), (6, [4,2,6])]:
            with self.subTest(failing=failing):
                self.events.clear()
                self.pose.update({4:1200., 2:2500., 6:-3000.})
                self.move_failure = failing
                with self.assertRaisesRegex(RuntimeError, f'ID{failing}.*运动失效'):
                    self.start(REAR)
                self.assertEqual(self.nodes_for('move'), expected)
                self.assertEqual(self.nodes_for('stop'), [failing])

    def test_cancellation_before_first_motion_and_during_motion(self):
        self.cancel.set()
        with self.assertRaisesRegex(RuntimeError, '停止'):
            self.start(REAR)
        self.assertFalse(self.nodes_for('move'))
        self.cancel.clear()
        self.cancel_during = 4
        with self.assertRaisesRegex(RuntimeError, '停止'):
            self.start(REAR)
        self.assertEqual(self.nodes_for('move'), [4])
        self.assertEqual(self.nodes_for('stop'), [4])

    def test_retry_rereads_actual_poses_and_skips_already_returned_axes(self):
        self.pose[3] = 1.2
        self.pose[1] = -.1
        self.move_failure = 2
        with self.assertRaisesRegex(RuntimeError, 'ID2'):
            self.start(ALL)
        self.assertEqual(self.nodes_for('move'), [4,2])
        self.move_failure = None
        self.events.clear()
        self.start(ALL)
        self.assertEqual(self.nodes_for('move'), [2,5,6])
        self.assertEqual(set(self.nodes_for('read')), set(ALL))

    def test_final_feedback_detects_a_previously_completed_axis_that_drifted(self):
        self.drift_after_last_jaw = True
        with self.assertRaisesRegex(RuntimeError, 'ID3'):
            self.start(ALL)
        self.assertEqual(self.nodes_for('move'), [3,4,1,2,5,6])


if __name__ == '__main__':
    unittest.main()

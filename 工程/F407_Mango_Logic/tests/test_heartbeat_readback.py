from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'x5'))
import arm_usbcan as motor


class HeartbeatReadbackTests(unittest.TestCase):
    def setUp(self):
        self.bus = object()
        self.io = Mock()
        self.clock = Mock()
        self.clock.monotonic.return_value = 0.
        self.clock.sleep.side_effect = self.advance
        for name, mock in [('number', self.io.read), ('command', self.io.write), ('time', self.clock)]:
            patcher = patch.object(motor, name, mock)
            patcher.start()
            self.addCleanup(patcher.stop)

    def advance(self, seconds):
        self.clock.monotonic.return_value += seconds

    def test_immediate_readback_after_write_including_lost_ack(self):
        for ack in (None, TimeoutError()):
            with self.subTest(lost_ack=bool(ack)):
                self.io.reset_mock()
                self.io.read.side_effect = [0, 300]
                self.io.write.side_effect = ack
                motor.heartbeat(self.bus, 300)
                self.assertEqual(self.io.mock_calls, [
                    call.read(self.bus, 0x16), call.write(self.bus, 0x68, bytes.fromhex('38 00 00 00 01 2c')),
                    call.read(self.bus, 0x16)])
                self.clock.sleep.assert_not_called()

    def test_mismatch_and_read_timeout_delay_only_subsequent_reads(self):
        self.io.read.side_effect = [0, 0, TimeoutError(), 300]
        motor.heartbeat(self.bus, 300)
        self.assertEqual(self.clock.sleep.call_args_list, [call(.03), call(.03)])
        self.assertEqual(self.io.read.call_count, 4)
        self.io.write.assert_called_once()

    def test_existing_value_skips_write_and_wait(self):
        self.io.read.return_value = 300
        motor.heartbeat(self.bus, 300)
        self.io.write.assert_not_called()
        self.clock.sleep.assert_not_called()

    def test_unverified_write_times_out_without_resending(self):
        self.io.read.return_value = 0
        with self.assertRaisesRegex(RuntimeError, 'Could not verify temporary heartbeat 300 ms'):
            motor.heartbeat(self.bus, 300)
        self.assertGreaterEqual(self.clock.monotonic.return_value, 1.5)
        self.assertLess(self.clock.monotonic.return_value, 1.54)
        self.io.write.assert_called_once()

    def test_can_rejection_propagates_without_polling(self):
        self.io.read.return_value = 0
        self.io.write.side_effect = RuntimeError('CAN rejected write')
        with self.assertRaisesRegex(RuntimeError, 'CAN rejected write'):
            motor.heartbeat(self.bus, 300)
        self.io.read.assert_called_once()
        self.clock.sleep.assert_not_called()


if __name__ == '__main__':
    unittest.main()

"""Cross-process native depth transport and cleanup without camera hardware."""
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

X5 = Path(__file__).resolve().parents[1] / 'x5'
sys.path.insert(0, str(X5))
import live_depth


FAKE_CAMERA = """
import runpy, sys, time
from pathlib import Path
sys.path.insert(0, {x5!r})
import numpy as np
import capture_pc

def acquire(root, serial, receive, stopped, *, preserve_detail):
    try:
        if serial == 'failure':
            raise RuntimeError('simulated SDK error')
        assert preserve_detail
        for i in range(10):
            mm = np.full((480, 640), i, np.uint16)
            mm[2, 3] = 65535
            receive(i, 1700000000000000 + 40000*i, mm, 1.0)
        while not stopped():
            time.sleep(.005)
    finally:
        (root / 'released').touch()

capture_pc.acquire_depth = acquire
runpy.run_path({worker!r}, run_name='__main__')
"""


class LiveDepthTest(unittest.TestCase):
    def setUp(self):
        directory = self.enterContext(tempfile.TemporaryDirectory())
        self.directory = Path(directory)
        stub = self.directory / 'fake_depth.py'
        stub.write_text(FAKE_CAMERA.format(x5=str(X5), worker=live_depth.__file__), encoding='utf-8')
        self.enterContext(patch.object(live_depth, '__file__', str(stub)))
        self.enterContext(patch.object(live_depth, '_sdk_directory', return_value=self.directory))

    def test_worker_preserves_pixels_timestamps_and_bounded_history(self):
        cwd = Path.cwd()
        with live_depth.DepthStream('simulated', preserve_detail=True, history=3) as stream:
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline:
                frames = stream.snapshot()
                if frames and frames[-1].frame == 9:
                    break
                time.sleep(.01)
            self.assertEqual([f.frame for f in frames], [7, 8, 9])
            self.assertEqual(frames[-1].system_us, 1700000000360000)
            self.assertEqual(frames[-1].mm.shape, (480, 640))
            self.assertEqual(int(frames[-1].mm[2, 3]), 65535)
            self.assertEqual(int(frames[-1].mm[2, 4]), 9)
            self.assertFalse(frames[-1].mm.flags.writeable)
            self.assertEqual(stream.nearest(1700000000.329).frame, 8)
            self.assertIsNone(stream.nearest(1700000000.419))
        self.assertEqual(Path.cwd(), cwd)
        self.assertTrue((self.directory / 'released').exists())
        self.assertEqual(stream.snapshot(), ())
        stream.close()

    def test_worker_failure_reaches_observer_after_release(self):
        with self.assertRaisesRegex(RuntimeError, 'simulated SDK error'):
            with live_depth.DepthStream('failure') as stream:
                deadline = time.monotonic() + 8
                while time.monotonic() < deadline:
                    stream.snapshot()
                    time.sleep(.01)
                self.fail('Worker fault did not reach the consumer')
        self.assertTrue((self.directory / 'released').exists())


if __name__ == '__main__':
    unittest.main()

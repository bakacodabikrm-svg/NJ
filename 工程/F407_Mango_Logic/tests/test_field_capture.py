import json
from pathlib import Path
import struct
import sys
import tempfile
import time
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'x5'))
from field_capture_x5 import Recorder, SERIAL, SIZE
from test_wireless_chassis import FakeSerial, RUN, START, wait_for
from vision import SharedCamera
from wireless_chassis import WirelessChassis


class MotionRecordingTests(unittest.TestCase):
    def test_serial_publishes_written_motion_and_board_feedback(self):
        events = []
        wire = FakeSerial()
        chassis = WirelessChassis(serial_factory=lambda _: wire,
                                  capture_event=lambda kind, **event: events.append((kind, event)))
        chassis.connect()
        try:
            wait_for(lambda: chassis.snapshot()['can_start'])
            wire.lose_command = START
            with self.assertRaises(RuntimeError):
                chassis.start().result()
            self.assertFalse(any(kind == 'start' for kind, _ in events))
            wire = FakeSerial()
            chassis.connect()
            wait_for(lambda: chassis.snapshot()['can_start'])
            chassis.start().result()
            wire.push(RUN)
            wait_for(lambda: any(e.get('route', {}).get('run_id') == 825674 for _, e in events))
            self.assertEqual([e['command'] for kind, e in events if kind == 'start'], [START])
            chassis.stop().result()
            self.assertTrue(any(kind == 'stop' for kind, _ in events))
        finally:
            chassis.disconnect()

    def test_right_camera_saves_indexed_video_and_exact_uint16_depth(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            width, height = SIZE
            rgb = np.full((height, width, 3), 90, np.uint8)
            depth = np.zeros((height, width), '<u2')
            depth[1, :4] = [1, 650, 4096, 65535]
            manifest = root/'rgbd_status.json'
            manifest.write_text(json.dumps(dict(timestamp=time.time(), streams=[
                dict(type=kind, serial=SERIAL, width=width, height=height, live=True, stream_index=1)
                for kind in ('rgb', 'depth')])), encoding='utf-8')
            camera = SharedCamera(1, root, serial=SERIAL, size=SIZE, map_path=manifest)
            recorder = Recorder(root/'motion_captures', camera, dict(serial=SERIAL))

            def scene(seq):
                stamp = time.monotonic()-.02
                header = struct.pack('<QdII', seq, stamp, width, height)
                (root/'mango_yolo26_rgb1.bin').write_bytes(header+rgb.tobytes())
                (root/'mango_yolo26_depth1.bin').write_bytes(header+struct.pack('<f', 1)+depth.tobytes())
                self.assertTrue(recorder.sample())

            scene(1)
            terminal = dict(kind='jog', state='DONE', direction='RIGHT', goal_mm=100, jog_run_id=10, start_board_ms=10)
            recorder.handle(dict(event='start', command='row220 jog right 100 speed 200', previous_route=terminal),
                            time.monotonic())
            recorder.handle(dict(event='route', route=terminal), time.monotonic())
            self.assertIsNotNone(recorder.active)
            time.sleep(.03)
            scene(2)
            self.assertFalse(recorder.sample())
            folder = recorder.active.folder
            current = dict(terminal, jog_run_id=11, start_board_ms=20)
            recorder.handle(dict(event='route', route=current), time.monotonic())
            self.assertEqual(recorder.status['state'], 'saved')
            rows = [json.loads(line) for line in (folder/'frames.jsonl').read_text().splitlines()]
            self.assertEqual([row['video_index'] for row in rows], [0, 1])
            self.assertLess(rows[0]['rgb_monotonic_s'], rows[1]['rgb_monotonic_s'])
            video = cv2.VideoCapture(str(folder/'rgb.avi'))
            try:
                for row in rows:
                    found, image = video.read()
                    self.assertTrue(found)
                    self.assertEqual(image.shape, rgb.shape)
                    decoded = cv2.imread(str(folder/row['depth_file']), cv2.IMREAD_UNCHANGED)
                    np.testing.assert_array_equal(decoded, depth)
                    self.assertEqual(decoded.dtype, np.uint16)
                self.assertFalse(video.read()[0])
            finally:
                video.release()
            summary = json.loads((folder/'capture.json').read_text())
            self.assertEqual(summary['post_trigger_frames'], 1)
            self.assertEqual(summary['final_route']['jog_run_id'], 11)
            logs = [json.loads(line) for line in (folder/'motion.jsonl').read_text().splitlines()]
            self.assertEqual([row['event'] for row in logs], ['start', 'route'])


if __name__ == '__main__':
    unittest.main()

"""Concurrent preview consumers, frame boundaries, and real target validation."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
from threading import Event
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'x5'))
import live_pick_sight as live
import pick_sight


class LivePickSightTests(unittest.TestCase):
    def setUp(self):
        self.epoch = 100.
        clock = SimpleNamespace(time=lambda: self.epoch, monotonic=time.monotonic)
        patcher = patch.object(live, 'time', clock)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.store = live.LivePickSight()
        self.serial = pick_sight.FRONT_CAMERA_SERIAL
        self.gen = self.store.start(self.serial)
        self.epoch += .4

    def frame(self, stamp, depth_id, delta=0, **fields):
        row = dict(status='observed', targets=[], rgb_epoch=stamp, depth_frame=depth_id, pair_delta_ms=delta)
        row.update(fields)
        return self.store.push(self.serial, row, self.gen)

    def snapshot(self, **options):
        return self.store.wait(self.serial, lambda report: report, timeout=0, **options)

    def test_both_exposures_must_be_after_boundary_and_independent(self):
        self.frame(100.15, 11)
        self.frame(100.21, 12, -20)  # Depth exposed before the boundary.
        self.frame(100.25, 13)
        self.frame(100.28, 13)
        with self.assertRaises(live.LiveSightUnavailable):
            self.snapshot(after=100.2)
        self.frame(100.30, 14)
        result = self.snapshot(after=100.2)
        self.assertEqual([r['depth_frame'] for r in result['frames']], [13, 13, 14])
        self.assertEqual(result['serial'], self.serial)
        self.assertFalse(self.frame(100.29, 52))
        self.assertFalse(self.frame(105, 52))
        self.frame(100.32, 15, 38)
        with self.assertRaises(live.LiveSightUnavailable):
            self.snapshot()

    def test_stale_malformed_or_wrong_source_is_unavailable(self):
        self.frame(100.1, 1)
        self.frame(100.2, 2)
        with self.assertRaises(live.LiveSightUnavailable):
            self.store.wait('other', lambda report: report, timeout=0)
        self.epoch = 101.
        with self.assertRaises(live.LiveSightUnavailable):
            self.snapshot()
        self.frame(100.9, 3)
        self.frame(100.95, 4, float('nan'))
        with self.assertRaises(live.LiveSightUnavailable):
            self.snapshot()

    def test_bounded_window_and_frame_ownership(self):
        boxes = [{'score': .8}]
        for i in range(40):
            self.frame(100.05 + .006 * i, i, yolo_boxes=boxes)
        boxes.clear()
        result = self.snapshot()
        self.assertEqual(len(result['frames']), 32)
        self.assertEqual(result['frames'][0]['depth_frame'], 8)
        result['frames'][0]['yolo_boxes'].clear()
        self.assertEqual(self.snapshot()['frames'][0]['yolo_boxes'], [{'score': .8}])

    def test_real_three_depth_surface_validation_retries_then_returns_target(self):
        box = dict(xyxy=(421,267,484,335), range_status='measured', surface_optical_z_mm=294.5,
                   surface_camera_mm=[106.8,97.4,294.5])
        self.frame(100.1, 1, yolo_boxes=[box])
        self.frame(100.2, 2, yolo_boxes=[box])
        checked = Event()
        def choose(report):
            candidates, _ = pick_sight.suggestions(report, 3)
            if not candidates:
                checked.set()
                raise ValueError('三帧未通过目标复核')
            return candidates[0]
        with self.assertRaisesRegex(live.LiveNoTarget, '三帧'):
            self.store.wait(self.serial, choose, timeout=0)
        checked.clear()
        with ThreadPoolExecutor(max_workers=1) as pool:
            result = pool.submit(self.store.wait, self.serial, choose)
            self.assertTrue(checked.wait(1))
            self.frame(100.3, 3, yolo_boxes=[box])
            target = result.result(1)
        self.assertEqual((target.mark, target.surface, target.surface_only), (2, 294.5, True))
        self.assertEqual(target.box_xyxy,box['xyxy'])

    def make_pull(self,boxes=None):
        self.box=(20,40,80,100)
        self.reference=object()
        entry=dict(status='observed',rgb_epoch=100.25,
                   yolo_boxes=[dict(xyxy=b) for b in boxes or [self.box]])
        self.store.push(self.serial,entry,self.gen,bgr=self.reference)
        self.target=SimpleNamespace(mark=2,box_xyxy=self.box,captured=100.25)
        return self.store.arm_detachment(self.serial,self.target)

    def observe_pull(self,stamp,jaws=None):
        self.store.observe_detachment(self.serial,self.gen,object(),stamp,[self.box],
                                      [self.box] if jaws is None else jaws)

    def test_close_can_transfer_original_fruit_away_before_pull_if_continuously_held(self):
        token=self.make_pull()
        self.observe_pull(100.32)
        self.store.begin_close(token,100.35)
        moving=lambda j:(20,40+10*j,80,100+10*j)
        for j in range(1,9):
            self.epoch=.4+100+j*.1
            self.store.observe_detachment(self.serial,self.gen,object(),self.epoch,
                                         [moving(j)],[moving(j)])
        self.epoch+=.04
        self.store.begin_pull(token,self.epoch)
        cls=Mock()
        cls.return_value.observe.side_effect=lambda im,ts,g,j:SimpleNamespace(
            status='DETACHED',epoch=ts,reason='test',features={})
        with patch.dict(sys.modules,detachment=SimpleNamespace(DetachmentTracker=cls)):
            self.epoch+=.05
            self.store.observe_detachment(self.serial,self.gen,object(),self.epoch,[moving(9)],[moving(9)])
        self.assertIsNotNone(self.store.detach_event(token))
        self.epoch+=.1
        self.store.observe_detachment(self.serial,self.gen,object(),self.epoch,[self.box],[moving(10)])
        self.assertIsNone(self.store.detach_event(token))
        self.assertTrue(self.store.end_detachment(token)['tracked_off_anchor_during_close'])

    def test_identity_loss_during_close_cannot_rearm_on_a_later_matching_fruit(self):
        token=self.make_pull()
        self.observe_pull(100.32)
        self.store.begin_close(token,100.35)
        self.store.observe_detachment(self.serial,self.gen,object(),100.37,[],[self.box])
        self.observe_pull(100.39)
        self.store.begin_pull(token,100.4)
        summary=self.store.end_detachment(token)
        self.assertEqual(summary['pull_frames'],0)
        self.assertIn('轨迹中断',summary['last_reason'])

    def test_visible_original_skin_may_bridge_yolo_occlusion_but_never_becomes_a_detection(self):
        token=self.make_pull()
        cls=Mock()
        cls.return_value.retained_surface.return_value=(35,47,78,96)
        cls.return_value.observe.return_value=SimpleNamespace(status='UNKNOWN',epoch=100.395,
                                                             reason='待确认',features={})
        with patch.dict(sys.modules,detachment=SimpleNamespace(DetachmentTracker=cls)):
            self.observe_pull(100.31)
            for stamp in (100.32,100.34):
                self.store.observe_detachment(self.serial,self.gen,object(),stamp,[],[self.box])
            self.store.begin_close(token,100.35)
            self.store.observe_detachment(self.serial,self.gen,object(),100.36,[],[self.box])
            self.store.begin_pull(token,100.38)
            self.store.observe_detachment(self.serial,self.gen,object(),100.395,[],[self.box])
            args=cls.return_value.observe.call_args.args
            self.assertEqual(args[2],[])
            self.assertIsNone(self.store.detach_event(token))
            self.assertEqual(self.store.end_detachment(token)['partial_surface_frames'],3)

    def test_stationary_visible_skin_rejects_a_thin_stalk_and_a_uniform_placeholder(self):
        import numpy as np
        ref=np.zeros((100,100,3),np.uint8)
        ref[20:80,20:80,1]=np.arange(60,dtype=np.uint8)[None,:]+65
        ref[20:80,20:80,0]=40
        view=ref.copy()
        view[:,:50]=225
        self.assertIsNotNone(live._anchored_surface(ref,view,(20,20,80,80)))
        view[:,:72]=225
        self.assertIsNone(live._anchored_surface(ref,view,(20,20,80,80)))
        ref[:]=(20,80,34)
        self.assertIsNone(live._anchored_surface(ref,ref,(20,20,80,80)))

    def test_detachment_requires_exact_unique_reference_exposure_and_front_low_target(self):
        self.assertIsNone(self.make_pull([(20,40,80,100),(25,42,82,102)]))
        self.assertIsNone(self.store.arm_detachment('rear',self.target))
        self.target.captured=100.251
        self.assertIsNone(self.store.arm_detachment(self.serial,self.target))
        self.target.captured=100.25
        self.target.mark=1
        self.assertIsNone(self.store.arm_detachment(self.serial,self.target))

    def test_release_qualification_is_scoped_to_serial_and_low_mark(self):
        import json
        profile=Mock()
        with patch.dict(sys.modules,detachment=SimpleNamespace(MODEL=profile)):
            for serial,mark,qualified,expected in ((self.serial,2,True,True),('rear',2,True,False),
                                                    (self.serial,1,True,False),(self.serial,2,False,False)):
                profile.read_text.return_value=json.dumps(dict(camera_serial=serial,fruit_mark=mark,
                                                               enabled_for_control=qualified))
                self.assertEqual(live.detachment_profile_validated(self.serial),expected)

    def test_detachment_can_be_rechecked_only_while_current_after_pull_ack(self):
        token=self.make_pull()
        cls=Mock()
        with patch.dict(sys.modules,detachment=SimpleNamespace(DetachmentTracker=cls)):
            self.observe_pull(100.32)
            self.store.begin_pull(token,100.35)
            self.observe_pull(100.34)
            cls.assert_not_called()
            cls.return_value.observe.side_effect=lambda im,ts,g,j:SimpleNamespace(
                status='DETACHED',epoch=ts,reason='test',features={})
            cls.return_value.enabled_for_control=False
            self.observe_pull(100.36,jaws=[])
            self.assertIsNone(self.store.detach_event(token))
            self.observe_pull(100.37)
            cls.assert_called_once_with(self.reference,self.box)
            cls.return_value.start_pull.assert_called_once_with(100.35)
            self.assertIsNone(self.store.detach_event(token+1))
            self.assertFalse(self.store.detachment_motion_validated)
            self.assertEqual(self.store.detach_event(token)['captured'],100.37)
            self.assertEqual(self.store.detach_event(token)['captured'],100.37)
            self.observe_pull(100.38,jaws=[])
            self.assertIsNone(self.store.detach_event(token))

    def test_missing_recent_target_and_reconnect_revoke_detachment(self):
        token=self.make_pull()
        self.epoch+=1
        self.store.begin_pull(token,self.epoch)
        cls=Mock()
        with patch.dict(sys.modules,detachment=SimpleNamespace(DetachmentTracker=cls)):
            self.observe_pull(self.epoch+.01)
            self.assertIsNone(self.store.detach_event(token))
            cls.assert_not_called()
            self.gen=self.store.start(self.serial)
            self.store.begin_pull(token,self.epoch)
            self.observe_pull(self.epoch)
            self.assertIsNone(self.store.detach_event(token))

    def test_model_failure_and_expired_or_revoked_event_fall_back(self):
        token=self.make_pull()
        cls=Mock()
        with patch.dict(sys.modules,detachment=SimpleNamespace(DetachmentTracker=cls)):
            cls.return_value.observe.side_effect=lambda im,ts,g,j:SimpleNamespace(
                status='DETACHED',epoch=ts,reason='test',features={})
            self.store.begin_pull(token,100.31)
            self.observe_pull(100.39)
            self.epoch=100.699
            self.assertIsNone(self.store.detach_event(token))
            cls.side_effect=ValueError('invalid model')
            token=self.store.arm_detachment(self.serial,self.target)
            self.store.begin_pull(token,100.68)
            self.observe_pull(100.695)
            self.assertEqual(cls.call_count,2)
            self.assertIsNone(self.store.detach_event(token))

    def test_reconnect_revokes_evaluation_and_old_writer(self):
        self.frame(100.1, 1)
        self.frame(100.2, 2)
        inside, release = Event(), Event()
        def busy(report):
            inside.set()
            release.wait(1)
            return report
        with ThreadPoolExecutor(max_workers=1) as pool:
            result = pool.submit(self.store.wait, self.serial, busy)
            self.assertTrue(inside.wait(1))
            old = self.gen
            self.store.invalidate(old)
            self.gen = self.store.start(self.serial)
            self.store.invalidate(old)
            self.assertFalse(self.store.push(self.serial, {'rgb_epoch': 100.4}, old))
            self.assertFalse(self.frame(100.3, 3))
            release.set()
            with self.assertRaises(live.LiveSightUnavailable):
                result.result(1)
        self.epoch += .2
        self.frame(100.45, 4)
        self.frame(100.48, 5)
        self.assertEqual(len(self.snapshot()['frames']), 2)

    def test_cancelled_wait_never_returns_a_measurement(self):
        cancel = Event()
        with ThreadPoolExecutor(max_workers=1) as pool:
            result = pool.submit(self.store.wait, self.serial, lambda report: report, cancel=cancel)
            cancel.set()
            with self.assertRaises(InterruptedError):
                result.result(1)


if __name__ == '__main__':
    unittest.main()

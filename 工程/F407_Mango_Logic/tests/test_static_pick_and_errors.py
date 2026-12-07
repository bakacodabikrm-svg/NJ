"""Tests for static pick tab backend, upper-axis CAN2 inspection, and unified error syncing."""
from collections import deque
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "x5"))
from field_workbench import (
    UPPER_AXES_META,
    Workbench,
    _decode_upper_flags,
    _estimate_stroke_from_depth,
    _run_x5_pick_stdin,
)


class DummyDynamicPicker:
    def __init__(self, phase="IDLE", last_message=""):
        self._phase = phase
        self._msg = last_message

    def is_active(self):
        return self._phase not in {"IDLE", "DONE", "ABORTED", "ERROR"}

    def abort(self, reason):
        self._phase = "ABORTED"
        self._msg = reason

    def snapshot(self):
        return {"phase": self._phase, "last_message": self._msg}


class FakeChassisForWorkbench:
    def __init__(self):
        self.snap = {
            "connected": True,
            "port_open": True,
            "connection_epoch": 1,
            "route": {"fresh": True, "kind": "jog", "state": "READY", "s_mm": 0, "reason": "IDLE"},
            "arm": {"fresh": True, "phase": "IDLE", "job": 0, "bench": "OFF"},
            "fault": {"fresh": True, "cause": None},
            "row_fault": {"fresh": False},
            "error": "",
            "last_action": "",
            "upper_read_supported": True,
            "can_read_upper": True,
        }
        self.upper_results = {
            1: {"q": 1000.0, "target": 1000.0, "rpm": 0.0, "mA": 180, "bus_mV": 24100, "flags": 0x03, "home": 0x01, "firmware": "0x2410"},
            2: RuntimeError("CAN2_NO_ACK"),
            3: {"q": 0.0, "target": 0.0, "rpm": 0.0, "mA": 120, "bus_mV": 24050, "flags": 0x03, "home": 0x01, "firmware": "0x2410"},
            4: RuntimeError("CAN2_NO_ACK"),
            5: {"q": 3500.0, "target": 3500.0, "rpm": 0.0, "mA": 90, "bus_mV": 24120, "flags": 0x03, "home": 0x01, "firmware": "0x2410"},
            6: RuntimeError("CAN2_NO_ACK"),
        }
        self.read_calls = []

    def snapshot(self):
        return dict(self.snap)

    def read_upper(self, node):
        self.read_calls.append(node)
        res = self.upper_results[node]
        if isinstance(res, Exception):
            raise res
        return dict(res)


def _bare_workbench(chassis=None):
    wb = Workbench.__new__(Workbench)
    wb.lock = threading.RLock()
    wb.closed = threading.Event()
    wb.chassis = chassis or FakeChassisForWorkbench()
    wb.dynamic_picker = DummyDynamicPicker()
    wb._error_log = deque(maxlen=50)
    wb._error_seq = 0
    wb._seen_error_keys = {}
    wb.static_pick = {
        "busy": False,
        "state": "idle",
        "mark": None,
        "stroke_mm": None,
        "message": "待机",
        "at": None,
        "events": deque(maxlen=20),
    }
    wb._static_thread = None
    wb.upper_axes = {}
    wb.upper_scan = {"running": False, "current_node": None, "message": "", "at": None}
    wb._upper_thread = None
    wb.capture = None
    wb.static_pick_dir = Path(tempfile.gettempdir()) / "mango_static_pick_unit_tests"
    wb.last_link = time.monotonic()
    wb.last_vision = wb.last_link
    wb.vision = {
        "state": "detected",
        "targets": [{"mark": 2, "depth_mm": 306.0, "stroke_mm": 191.7}],
    }
    wb._pick_runner = lambda mark, stroke: {"ok": True, "status": "done", "message": f"果{mark} 伸出 {stroke:.1f} mm -> done"}
    return wb


class StaticPickUpperAndErrorsTests(unittest.TestCase):
    def test_run_x5_pick_stdin_avoids_c_quoting_and_parses_json(self):
        seen = {}

        def fake_run(cmd, **kwargs):
            seen["cmd"] = cmd
            seen["kwargs"] = kwargs

            class Proc:
                stdout = 'log line\n{"ok": true, "status": "done", "message": "果2 伸出 185.3 mm -> done"}\n'
                stderr = ""

            return Proc()

        with tempfile.TemporaryDirectory() as td:
            script = Path(td) / "pick.py"
            script.write_text("print('ok')\n", encoding="utf-8")
            res = _run_x5_pick_stdin(2, 185.3, runner=fake_run, script_path=script)

        self.assertTrue(res["ok"])
        self.assertEqual(res["status"], "done")
        self.assertEqual(seen["cmd"][-1], "python3 -u - --mark 2 --stroke 185.3")
        self.assertNotIn("-c", seen["cmd"])
        self.assertEqual(seen["kwargs"]["input"], "print('ok')\n")

    def test_depth_estimation_and_flag_decoder(self):
        out = _estimate_stroke_from_depth(2, 306.0)
        self.assertTrue(out["in_range"])
        self.assertAlmostEqual(out["reach_mm"], out["stroke_mm"] + 240.0, places=1)
        self.assertIn("已使能", _decode_upper_flags(0x03))
        self.assertIn("堵转保护", _decode_upper_flags(0x0D))

    def test_static_pick_auto_vision_manual_guards_and_error_sync(self):
        wb = _bare_workbench()
        # Reject when chassis is moving
        wb.chassis.snap["route"] = {"fresh": True, "kind": "jog", "state": "RUN", "s_mm": 50}
        with self.assertRaisesRegex(RuntimeError, "静止"):
            wb.action("static-pick", {"mark": 2})

        wb.chassis.snap["route"] = {"fresh": True, "kind": "jog", "state": "READY", "s_mm": 0}
        # Reject out-of-range stroke
        with self.assertRaisesRegex(ValueError, "安全范围"):
            wb.action("static-pick", {"mark": 1, "stroke_mm": 215.0})

        # Vision-based stroke auto-resolution
        res = wb.action("static-pick", {"mark": 2})
        self.assertIn("191.7", res["message"])
        wb._static_thread.join(timeout=2.0)
        snap = wb._static_snapshot()
        self.assertFalse(snap["busy"])
        self.assertEqual(snap["state"], "done")

        # Failure syncs into unified error log
        wb._pick_runner = lambda m, st: {"ok": False, "status": "error", "message": "X5 抓取下发失败: eth0_offline"}
        wb.action("static-pick", {"mark": 1, "stroke_mm": 120.0})
        wb._static_thread.join(timeout=2.0)
        errs = wb._sync_runtime_errors(wb.chassis.snapshot(), time.monotonic())
        self.assertTrue(any(e["source"] == "静态抓取" for e in errs["active"]))
        self.assertTrue(any("eth0_offline" in e["message"] for e in errs["recent"]))

    def test_upper_read_all_and_failure_sync(self):
        wb = _bare_workbench()
        wb.action("upper-read", {"all": True})
        wb._upper_thread.join(timeout=3.0)
        self.assertEqual(wb.chassis.read_calls, [1, 2, 3, 4, 5])
        self.assertTrue(wb.upper_axes["1"]["ok"])
        self.assertEqual(wb.upper_axes["1"]["q"], 1000.0)
        self.assertIn("已到位", wb.upper_axes["1"]["flags_text"])
        self.assertFalse(wb.upper_axes["2"]["ok"])
        self.assertIn("CAN2_NO_ACK", wb.upper_axes["2"]["error"])
        errs = wb._sync_runtime_errors(wb.chassis.snapshot(), time.monotonic())
        self.assertTrue(any("CAN2 ID2" in e["message"] for e in errs["recent"]))

    def test_voltage_latch_blocks_pick_and_motion_but_keeps_upper_read(self):
        from wireless_chassis import WirelessChassis

        chassis = WirelessChassis(clock=lambda: 100.0)
        chassis._port_open = True
        chassis._line("ROW220 READY run=0 phase=0 dir=-1 s=0 goal=2200 target=0 why=IDLE mode=RIDGES rev=R31.33")
        chassis._line("ROWREMOTE start=1 stop=1 jog_min_mm=20 jog_max_mm=1000 upper_read=1")
        chassis._line("BASEWHEELS ms=200 flags=03/03/03/03 rpm=0/0/0/0")
        status = ("X5 rev=R31.33 eth=100M-full peer=1 bench=OFF job=0 flags=6 wheel_age=40 "
                  "vFL=0/0 yaw10=0 rate10=0 arm=BUS_VOLTAGE last=12 result=2")
        chassis._line(status)
        snap = chassis.snapshot()
        self.assertFalse(snap['can_start'] or snap['can_jog'])
        self.assertTrue(snap['can_read_upper'])
        self.assertIn('BUS_VOLTAGE', snap['upper_fault'])
        with self.assertRaisesRegex(RuntimeError, 'BUS_VOLTAGE'):
            chassis.jog('right', 100)

        chassis._line('UPPERFAULT BUS_VOLTAGE id=5 mv=9620')
        wb = _bare_workbench(chassis)
        res = wb.action('static-pick', {'mark': 1, 'stroke_mm': 190.0})
        self.assertIn('190.0', res['message'])
        wb._static_thread.join(timeout=2.0)
        errors = wb._sync_runtime_errors(chassis.snapshot(), time.monotonic())
        self.assertTrue(any(e['code'] == 'BUS_VOLTAGE' for e in errors['active']))

        chassis._line(status.replace('BUS_VOLTAGE last=12 result=2', 'IDLE last=0 result=0'))
        self.assertTrue(chassis.snapshot()['can_jog'])

    def test_runtime_fault_sync_dedup_and_clear(self):
        wb = _bare_workbench()
        wb.chassis.snap["fault"] = {
            "fresh": True, "cause": "ACK_REJECTED", "id": 2, "op": "F6",
            "frame": "02 F6", "run_id": 99, "board_ms": 1234,
            "drive_sample": {"flags": 0x09, "rpm": 0},
        }
        wb.chassis.snap["row_fault"] = {"fresh": True, "run_id": 99, "phase": 4, "arm": "EXTEND", "reason": "TIMEOUT"}
        wb.chassis.snap["route"] = {"fresh": True, "kind": "jog", "state": "STOPPED", "s_mm": 450, "jog_run_id": 99, "reason": "RIDGE CLEARANCE"}

        e1 = wb._sync_runtime_errors(wb.chassis.snapshot(), time.monotonic())
        e2 = wb._sync_runtime_errors(wb.chassis.snapshot(), time.monotonic())
        self.assertGreaterEqual(e1["count"], 3)
        self.assertEqual(len(e1["recent"]), len(e2["recent"]))
        self.assertTrue(all(item["count"] >= 2 for item in e2["recent"]))

        wb.action("clear-errors", {})
        self.assertEqual(len(wb._error_log), 0)

    def test_live_load_lean_and_rolling_pick(self):
        from wireless_chassis import WirelessChassis

        chassis = WirelessChassis(clock=lambda: 100.0)
        chassis._port_open = True
        chassis._line("ROW220 READY run=0 phase=0 dir=-1 s=0 goal=2200 target=0 why=IDLE mode=RIDGES rev=R31.34")
        chassis._line(
            "ROWREMOTE start=1 stop=1 jog_min_mm=20 jog_max_mm=1000 jog_forward=1 power=1 "
            "jog_right2200=1 ridge_jog=1 ridge_bidir=1 train=1 score5=1 jog_speed_max_mm_s=650 "
            "jog_torque_max_ma=5000 train_adaptive_mm=3000 train_adaptive_speed_max_mm_s=550 "
            "jog_long=1 jog_auto_pick=1 upper_read=1 lean=1 rolling_pick=1"
        )
        chassis._line("JOGLOAD run=7 start_ms=100 req_ms=200 ms=204 id=1 goal_raw=80 s=120 phase_mA=2450")
        chassis._line("JOGLOAD run=7 start_ms=100 req_ms=220 ms=224 id=1 goal_raw=80 s=140 bus_mV=23800")
        chassis._line("JOGLOAD run=7 start_ms=100 req_ms=240 ms=244 id=1 goal_raw=80 s=160 phase_mA=1900")
        chassis._line("JOGLOAD run=7 start_ms=100 req_ms=260 ms=264 id=1 goal_raw=80 s=180 bus_mV=20500")
        snap = chassis.snapshot()
        self.assertTrue(snap["lean_supported"])
        self.assertTrue(snap["rolling_pick_supported"])
        w1 = snap["live_load"]["wheels"]["1"]
        self.assertEqual(w1["phase_mA"], 1900)
        self.assertEqual(w1["peak_mA"], 2450)
        self.assertEqual(w1["bus_mV"], 20500)
        self.assertEqual(w1["min_mV"], 20500)

        dispatched = []
        chassis._dispatch = lambda cmd: dispatched.append(cmd) or None
        chassis.set_lean(35)
        chassis.set_rolling_pick(True)
        self.assertEqual(dispatched, ["row220 lean 35", "row220 rolling on"])
        chassis._line("ROWLEAN target=35 offset=20")
        chassis._line("ROWROLLING on")
        self.assertTrue(chassis.snapshot()["rolling_pick_enabled"])
        self.assertEqual(chassis.snapshot()["lean_target_mm"], 35)

    def test_lowered_green_mango_and_no_unknown_height(self):
        import numpy as np
        from field_stream import surface_range_green, load_scout_green_fallback
        from row_scout import front_geometry

        bgr = np.zeros((100, 100, 3), dtype=np.uint8)
        # Mild muted green (BGR for HSV ~ H=60, S=45%, V=35%)
        bgr[20:80, 20:80] = (45, 90, 45)
        depth = np.full((100, 100), 255.0, dtype=np.float32)
        sr = surface_range_green((20, 20, 80, 80), 0.07, bgr, depth, 359.6, 359.6, 50.0, 50.0)
        self.assertEqual(sr["range_status"], "measured")

        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "latest.json"
            p.write_text(json.dumps({
                "captured_at": 1000.0,
                "targets": [{"class_name": "green_mango", "confidence": 0.22, "bbox": [10, 10, 40, 40]}],
            }), encoding="utf8")
            items = load_scout_green_fallback(td, now_epoch=1000.1)
            self.assertEqual(len(items), 1)
            self.assertAlmostEqual(items[0]["score"], 0.22)

        # Intermediate height between high (462) and low (369) no longer yields 'unknown_height'
        mark, value, _, reason = front_geometry((0.0, 0.0, 255.0), 255.0)
        self.assertIn(mark, (1, 2))
        self.assertNotEqual(reason, "unknown_height")

        # Continuous jaw-plane window removes depth dead zones at 209 / 221 / 250 mm
        import math
        from row_scout import grasp_error, jaw_x_for_depth
        for z_test in (209.0, 221.0, 250.0):
            x_center = jaw_x_for_depth(1, z_test)
            self.assertTrue(math.isfinite(grasp_error(1, z_test, x_center)))
            self.assertTrue(math.isfinite(grasp_error(1, z_test, x_center - 10.0)))

    def test_overreach_trial_pick_and_shortfall_log(self):
        from dynamic_jog_pick import DynamicJogPicker
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from test_dynamic_jog_pick import SimChassis

        now = [100.0]
        hw = SimChassis()
        hw.s_mm = 0.0
        # Inject laser + lean_supported via wrapping SimChassis.snapshot cleanly
        orig_snapshot = hw.snapshot
        def snap_with_laser():
            out = orig_snapshot()
            out["lean_supported"] = True
            out["laser"] = {"distance_mm": [75, 78, 300, 300], "fresh": True, "valid": [True] * 4}
            return out
        hw.snapshot = snap_with_laser
        leans = []
        hw.set_lean = lambda mm: leans.append(mm)

        picks = []
        vision = lambda: {
            "capture_monotonic_s": now[0],
            "pc_capture_monotonic_s": now[0],
            "motor_ref": {"motor_x_mm": -79.4, "jaw_x_mm": 120.6},
            "targets": [{
                "bbox": [400, 100, 450, 150],
                "u_center_px": 425.0,
                "v_center_px": 125.0,
                "dx_jaw_mm": 4.0,
                "depth_mm": 300.0,
                "mark": 1,
                "stroke_mm": 266.7,
                "confidence": 0.65,
            }],
        }
        picker = DynamicJogPicker(
            hw, vision,
            lambda m, st, ts: picks.append((m, st)) or {"status": "done", "message": "ok"},
            clock=lambda: now[0],
        )
        picker.start(direction="right", total_mm=1000, guide="auto", rear_mm=10, speed_mm_s=300, mode="pick")
        picker._session["phase"] = "SETTLING"
        picker._session["stopped_at"] = now[0] - 0.5
        picker._session["phase_since"] = now[0] - 0.5
        for _ in range(3):
            now[0] += 0.2
            picker.step()
        self.assertEqual(picks, [(1, 200.0)])
        self.assertEqual(leans, [55])
        event_msgs = [e["msg"] for e in picker.snapshot()["events"]]
        self.assertTrue(any("差 66.7 mm" in m for m in event_msgs), event_msgs)

    def test_static_pick_saves_before_after_photos_and_record(self):
        from collections import OrderedDict
        with tempfile.TemporaryDirectory() as td:
            wb = _bare_workbench()
            wb.static_pick_dir = Path(td)
            wb.chassis.snap["laser"] = {"distance_mm": [72.0, 74.0, 290.0, 295.0], "valid": [True, True, True, True], "fresh": True}
            wb.chassis.snap["imu"] = {"yaw_deg": -0.85, "valid": True, "fresh": True}
            vision_before = {
                "state": "detected",
                "targets": [{
                    "mark": 2,
                    "depth_mm": 308.0,
                    "outward_mm": 235.2,
                    "height_mm": 370.0,
                    "stroke_mm": 193.2,
                    "confidence": 0.84,
                }],
            }
            vision_after = {"state": "no_target", "targets": []}
            wb.vision = vision_before
            wb.frames = OrderedDict([("f1", (b"\xff\xd8BEFORE_JPEG", vision_before, b"\x89PNG_BEFORE"))])
            wb.frame_id = "f1"

            def fake_pick(mark, stroke):
                with wb.lock:
                    wb.frames["f2"] = (b"\xff\xd8AFTER_JPEG", vision_after, b"\x89PNG_AFTER")
                    wb.frame_id = "f2"
                    wb.vision = vision_after
                return {"ok": True, "status": "done", "message": f"果{mark} 伸出 {stroke:.1f} mm -> done"}

            wb._pick_runner = fake_pick
            wb.action("static-pick", {"mark": 2})
            wb._static_thread.join(timeout=2.0)

            snap = wb._static_snapshot()
            self.assertEqual(snap["saved_count"], 1)
            self.assertIsNotNone(snap["last_record_dir"])
            rec_dir = Path(snap["last_record_dir"])
            self.assertEqual((rec_dir / "before_rgb.jpg").read_bytes(), b"\xff\xd8BEFORE_JPEG")
            self.assertEqual((rec_dir / "before_depth.png").read_bytes(), b"\x89PNG_BEFORE")
            self.assertEqual((rec_dir / "after_rgb.jpg").read_bytes(), b"\xff\xd8AFTER_JPEG")
            self.assertEqual((rec_dir / "after_depth.png").read_bytes(), b"\x89PNG_AFTER")

            record = json.loads((rec_dir / "record.json").read_text(encoding="utf-8"))
            self.assertEqual(record["mark"], 2)
            self.assertAlmostEqual(record["resolved_stroke_mm"], 193.2)
            self.assertAlmostEqual(record["depth_mm"], 308.0)
            self.assertAlmostEqual(record["outward_mm"], 235.2)
            self.assertAlmostEqual(record["height_mm"], 370.0)
            self.assertAlmostEqual(record["front_laser_mm"], 72.0)
            self.assertAlmostEqual(record["yaw_deg"], -0.85)
            self.assertTrue(record["ok"])
            self.assertEqual(record["status"], "done")
            self.assertIn("chassis_before", record)
            self.assertIn("chassis_after", record)

            index_lines = (Path(td) / "index.jsonl").read_text(encoding="utf-8").strip().splitlines()
            self.assertEqual(len(index_lines), 1)
            idx_item = json.loads(index_lines[0])
            self.assertEqual(idx_item["pick_id"], record["pick_id"])
            self.assertEqual(idx_item["status"], "done")


if __name__ == "__main__":
    unittest.main()

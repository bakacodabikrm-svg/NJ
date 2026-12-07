import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"x5"))
from ridge_training_trace import TraceCollector, archive_leg, decode_endmeta
from wireless_chassis import ChassisTelemetry


def trace(run,ms,*,bits=7,age="24/70"):
    return (f"ROWTRACE run={run} ms={ms} s=35 yaw100=-38 peak100=41 "
            f"gap=64/72 age={age} cmd=120 vel=93 valid={bits}")


class TraceTests(unittest.TestCase):
    def test_wrap_order_filter_dedup_and_independent_directions(self):
        collector=TraceCollector()
        self.assertTrue(collector.feed("ROWCAND run=19 dir=RIGHT slip_milli=114 trim100=-28"))
        for stamp in (31,0xfffffff0,50,0xffffffdf,31):
            self.assertTrue(collector.feed(trace(19,stamp)))
        collector.feed(trace(20,31))
        data=collector.capture(19,0xfffffff0,50)
        self.assertEqual([s["t_ms"] for s in data["samples"]],[0,47])
        sample=data["samples"][1]
        self.assertEqual((sample["yaw_deg"],sample["yaw_peak_deg"]),(-.38,.41))
        self.assertEqual((sample["front_gap_mm"],sample["rear_age_ms"],sample["speed_mm_s"]),(64,70,93))
        self.assertEqual(data["candidate"],dict(direction="RIGHT",slip_milli=114,trim_cdeg_s=-28))
        data["samples"][0]["yaw_deg"]=12
        self.assertEqual(collector.capture(19,0xfffffff0)["samples"][0]["yaw_deg"],-.38)
        self.assertIsNone(collector.capture(20,0)["candidate"])
        self.assertFalse(collector.capture(19,None)["samples"])

    def test_partial_coverage_and_malformed_packets(self):
        c=TraceCollector()
        for bits in (0,1,4,7):
            self.assertTrue(c.feed(trace(43,bits,bits=bits)))
        samples=c.capture(43,0)["samples"]
        self.assertIsNone(samples[0]["yaw_deg"])
        self.assertIsNone(samples[1]["front_gap_mm"])
        self.assertIsNone(samples[1]["speed_mm_s"])
        self.assertIsNotNone(samples[2]["speed_mm_s"])
        for line in (trace(43,9,age="0/141"),trace(0,8),trace(43,0x100000000),trace(43,11)+" extra",
                     trace(43,12,bits=2),"ROWCAND run=19 dir=RIGHT slip_milli=112 trim100=-350"):
            self.assertFalse(c.feed(line))
        self.assertTrue(c.feed("ROWCAND run=43 dir=LEFT slip_milli=100 trim100=110"))
        self.assertTrue(c.feed("ROWCAND run=43 dir=RIGHT slip_milli=100 trim100=110"))
        self.assertIsNone(c.capture(43,0)["candidate"])

    def test_archive_keeps_run_source_and_grade_separate(self):
        c=TraceCollector()
        c.feed(trace(22,40))
        payload=c.capture(22,40,100)
        with tempfile.TemporaryDirectory() as tmp:
            p=archive_leg(tmp,"demo-01",payload,{"eligible":False})
            result=json.loads(p.read_text(encoding="utf8"))
            self.assertEqual(result["capture"],payload)
            self.assertFalse(result["score"]["eligible"])
            with self.assertRaises(ValueError):
                archive_leg(tmp,"../escape",payload)

    def test_independent_front_and_rear_in_live_and_recovered_terminal_frames(self):
        for flags,ages,expected in (
            (5,"0/0",(None,None)),          # Legacy zero placeholders.
            (13,"180/500",(0,None)),        # A measured zero is real.
            (21,"-1/180",(None,-3)),        # Signed net bumper clearance.
            (29,"0/150",(0,-3)),            # Independent exposures on each side.
            (7,"12/42",(0,-3)),             # Original paired frame.
            (15,"12/42",(0,-3)), (23,"12/42",(0,-3)), (31,"12/42",(0,-3)),
        ):
            with self.subTest(flags=flags):
                c=TraceCollector()
                wire=trace(31,111,bits=flags,age=ages).replace("gap=64/72","gap=0/-3")
                self.assertTrue(c.feed(wire))
                tel=ChassisTelemetry()
                endmeta=f"200/-14/119/-38/41/-38/41/0/-3/{ages}/93/{flags}"
                line=(f"ROWJOG DONE dir=RIGHT s=2200 goal=2200 run=31 ms=190 start_ms=100 "
                      f"end_ms=120 endmeta={endmeta} why=END rev=R31.27")
                self.assertTrue(tel.read(line,.19))
                c.restore_terminal(tel.groups["route"][1])
                samples=c.capture(31,100,20)["samples"]
                self.assertEqual(len(samples),2)
                for sample in samples:
                    self.assertEqual((sample["front_gap_mm"],sample["rear_gap_mm"]),expected)
                    self.assertEqual(sample["valid_mask"],flags)

    def test_contradictory_sensor_flags_rejected_on_both_paths(self):
        for flags,ages in ((8,"0/5"),(16,"0/5"),(28,"0/5"),(9,"181/5"),
                           (17,"5/-1"),(25,"-1/1"),(31,"5/115"),(7,"181/182"),
                           (32,"1/1"),(255,"1/1")):
            with self.subTest(flags=flags,ages=ages):
                c=TraceCollector()
                self.assertFalse(c.feed(trace(20,100,bits=flags,age=ages)))
                self.assertIsNone(decode_endmeta(f"0/0/99/0/0/0/0/10/20/{ages}/0/{flags}"))

    def test_fault_terminal_recovers_real_peaks_and_candidate_after_packet_loss(self):
        c=TraceCollector()
        c.feed(trace(52910,2100))
        # Recovery from a later status poll after losing both launch candidate and final trace.
        # ms=2900 is the time of the poll; the frozen frame was acquired at end_ms=2480.
        line=("ROWJOG STOPPED dir=RIGHT s=35 goal=2200 run=52910 ms=2900 start_ms=0 end_ms=2480 "
              "endmeta=200/-14/2130/-210/213/-84/249/52/59/34/45/0/7 why=YAW LIMIT rev=R31.23")
        telemetry=ChassisTelemetry()
        self.assertTrue(telemetry.read(line,2.9))
        route=telemetry.groups["route"][1]
        c.restore_terminal(route)
        saved=c.capture(52910,0,2480)
        self.assertEqual(saved["candidate"],dict(direction="RIGHT",slip_milli=200,trim_cdeg_s=-14))
        self.assertEqual(saved["stop_observation"],dict(board_ms=2130,yaw_deg=-2.1,yaw_peak_deg=2.13))
        self.assertEqual((saved["samples"][-1]["t_ms"],saved["samples"][-1]["yaw_peak_deg"]),(2480,2.49))
        c.restore_terminal(route)
        self.assertEqual(saved,c.capture(52910,0,2480))
        self.assertFalse(telemetry.read(line.replace("213/-84/249","213/-84/100"),3))


if __name__=="__main__":
    unittest.main()

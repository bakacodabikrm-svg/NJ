"""PC-side wireless DAP console for the R31 patrol. The X5 owns its Ethernet socket."""
import copy
from collections import deque
from concurrent.futures import Future, TimeoutError as ReceiptTimeout
import numbers
import re
import threading
import time

from field_shuttle_score import ADAPTIVE_TARGET_MS


START = "row220 start right"
PICK_JOG = "row220 jog pick"
STOP = "stop"
POWER = "row220 power"
TORQUE = "row220 torque "
MOTION_PREFIXES = ("row220 jog ", "row220 train left ", "row220 train right ")
MOTION_REFUSALS = ("ROWREMOTE REFUSED", "ROW220 REFUSED", "ROWJOG REFUSED", "ROWTRAIN REFUSED",
                   "ROWREMOTE ALREADY ACTIVE", "ROW220 KEY FIRST FEEDBACK TIMEOUT",
                   "ROW220 KEY FIRST FEEDBACK CANCELLED", "ROW220 KEY CANCEL FIRST FEEDBACK")
JOG_SPEED_MIN_MM_S = 80
JOG_SHORT_SPEED_MM_S = 100
FRESH_S = 6.0
GROUPS = ("route", "drive", "can1", "arm", "imu", "laser", "ethernet", "fault", "row_fault",
          "arm_step", "arm_end", "scale", "power", "wheel_status", "torque", "fw_sync")
REST = {"READY", "DONE", "STOPPED"}
UPPER_PHASES = {
    "IDLE", "STOW_CHECK", "PREFLIGHT", "APPROACH", "LIFT_PREEXTEND", "LIFT_OPEN",
    "OPEN", "OPEN_PARK", "EXTEND", "GRIP", "PULL", "RETRACT", "UNLOAD", "RELEASE",
    "PARK", "EMPTY_RETRACT", "DONE", "STOPPING",
}


def upper_fault_message(arm):
    if not arm.get("fresh"):
        return ""
    phase = arm.get("phase")
    node = arm.get("voltage_id")
    if node:
        return f"上层 CAN2 ID{node} 母线电压保护（BUS_VOLTAGE，触发时 {arm['voltage_mv'] / 1000:.2f} V）"
    if not phase or phase in UPPER_PHASES:
        return ""
    if phase == "BUS_VOLTAGE":
        return "上层 CAN2 母线电压保护（BUS_VOLTAGE）"
    return f"上层 CAN2 故障（{phase}）"

def _wheels_still(wheels, *, allow_missing=False):
    rpm = wheels.get("rpm", [])
    if not wheels.get("fresh") or len(rpm) != 4:
        return False
    if allow_missing:
        return any(value is not None for value in rpm) and all(value is None or abs(value) <= 1 for value in rpm)
    return all(value is not None and abs(value) <= 1 for value in rpm)


def chassis_ports():
    """Enumerate the known wireless DAP USB interface without opening it."""
    from serial.tools import list_ports
    return [p.device for p in list_ports.comports() if (p.vid, p.pid) == (0xef1a, 0x74e5)]


def _ints(value, length):
    parts = value.split("/")
    if len(parts) != length or any(not re.fullmatch(r"-?\d+", p) for p in parts):
        raise ValueError("invalid numeric field")
    return [int(p) for p in parts]


def _fields(line):
    return dict(part.split("=", 1) for part in line.split() if "=" in part)

def _jog_load_sample(line):
    match=re.fullmatch(r"JOGLOAD run=(\d{1,10}) start_ms=(\d{1,10}) req_ms=(\d{1,10}) ms=(\d{1,10}) "
                       r"id=([1-4]) goal_raw=(-?\d{1,4}) s=(-?\d+) (phase_mA|bus_mV)=(\d{1,5})",line)
    if not match:
        return None
    run,start,request,stamp,wheel,goal,travel=map(int,match.groups()[:7])
    value=int(match[9])
    if (not run or max(run,start,request,stamp)>0xffffffff or not goal or value>65535 or
            (request-start)%2**32>=2**31 or (stamp-request)%2**32>=10):
        return None
    return dict(run_id=run,start_board_ms=start,request_board_ms=request,board_ms=stamp,
                wheel_id=wheel,goal_raw=goal,s_mm=travel,**{match[8]:value})


class ChassisTelemetry:
    """Decode complete firmware lines. All receive times use the PC monotonic clock."""

    def __init__(self):
        self.groups = {}
        self.revision = self.mode = self.last_rx = None
        self.remote = False
        self.power_supported = False
        self.jog_range = None
        self.jog_forward = False
        self.jog_right2200 = False
        self.jog_right_max_mm = None
        self.jog_long = self.jog_auto_pick = False
        self.upper_read = False
        self.lean_supported = self.rolling_pick_supported = False
        self.rolling_pick_enabled = False
        self.lean_target_mm = 0
        self.lean_offset_mm = 0
        self.jog_speed_max_mm_s = None
        self.jog_torque_max_ma = None
        self.train_adaptive_mm = self.train_adaptive_speed_max_mm_s = None
        self.ridge_jog = False
        self.ridge_bidir = self.train_supported = False
        self.score_five = False
        self.slip_milli = None
        self.training_heading = self.last_fit = None
        self.uptime = None
        self.can_rescue = {}
        self.fw_ready = None
        self.fw_verified_mask = None
        self.fw_active = 0
        self.fw_target = None

    def _set(self, name, at, **data):
        self.groups[name] = (at, data)

    def _revision(self, revision):
        if self.revision and self.revision != revision:
            self.__init__()
        self.revision = revision

    def _range(self, name, at, values):
        # Distance, frame age and raw status can arrive in different replies.
        self.groups[name] = (at, values)

    def power_state(self, at, state, *, reset=False):
        previous = self.groups.get("power")
        wheels = {} if reset or not previous else previous[1]["wheels"]
        self._set("power", at, state=state, wheels=wheels)

    def _fw_line(self, line, at):
        previous = (self.groups.get("fw_sync") or (None, {}))[1]
        target_m = re.fullmatch(r"ROWFW TARGET (X|EMM)(?: id=([1-4]))?", line)
        if target_m:
            self._set("fw_sync", at, state="switching", target=target_m[1],
                      target_id=(int(target_m[2]) if target_m[2] else None),
                      verified_mask=None, wheels={}, last_line=line)
            return True
        if line.startswith("ROWFW REFUSED "):
            self._set("fw_sync", at, state="refused", target=previous.get("target"),
                      target_id=previous.get("target_id"), verified_mask=previous.get("verified_mask"),
                      wheels=dict(previous.get("wheels") or {}), last_line=line)
            return True
        done_m = re.fullmatch(r"ROWFW DONE target=(X|EMM) verified=0x([0-9A-Fa-f]+)", line)
        if done_m:
            mask = int(done_m[2], 16)
            tid = previous.get("target_id")
            expected = (1 << (tid - 1)) if tid else 0xF
            self._set("fw_sync", at, state=("done" if (mask & expected) == expected else "partial"),
                      target=done_m[1], target_id=tid, verified_mask=mask,
                      wheels=dict(previous.get("wheels") or {}), last_line=line)
            return True
        wheel_m = re.fullmatch(r"ROWFW id=([1-4]) (.+)", line)
        if wheel_m:
            wheels = dict(previous.get("wheels") or {})
            wheels[wheel_m[1]] = wheel_m[2]
            state = previous.get("state")
            if state in (None, "done", "partial", "refused"):
                state = "syncing"
            self._set("fw_sync", at, state=state, target=previous.get("target"),
                      target_id=previous.get("target_id"), verified_mask=previous.get("verified_mask"),
                      wheels=wheels, last_line=line)
            return True
        return False

    def _power_line(self, line, at):
        if line=="ROWPOWER READ ID1..4":
            self.power_state(at,"reading",reset=True)
            return True
        if line=="ROWPOWER BUSY":
            self.power_state(at,"busy",reset=True)
            return True
        item = self.groups.get("power")
        if not item or item[1]["state"]!="reading":
            return False
        wheels=item[1]["wheels"]
        if line=="ROWPOWER DONE":
            complete=all(all(k in wheels.get(str(i),{}) for k in ("bus_mV","phase_mA","closed_stall_max_mA","flags"))
                         for i in range(1,5))
            self.power_state(at,"done" if complete else "partial")
            return True
        if line=="ROWPOWER CANCEL ACTIVE":
            self.power_state(at,"cancelled")
            return True
        m=re.fullmatch(r"ROWPOWER id=([1-4]) ((?:bus_mV|phase_mA)=\d{1,5}|open_mA=\d{1,5} "
                       r"closed_stall_max_mA=\d{1,5}(?: (?:max_output_mV|output_limit_raw)=\d{1,5})?|flags=0x[0-9A-F]{2} enabled=[01] "
                       r"stall=[01] protected=[01]|fw=(?:EMM loop=[01] raw_per_rpm=(?:1|10)|X loop=[01] raw_per_rpm=0)|"
                       r"stall_guard=[012] stall_rpm=\d{1,5} "
                       r"stall_mA=\d{1,5} stall_ms=\d{1,5}|op=(?:1A|24|27|3A|42) (?:TIMEOUT|UNRECOGNIZED_REPLY))",line)
        if not m:
            return False
        if m[2].startswith("op="):
            op,reason=m[2].split()
            wheels.setdefault(m[1],{}).setdefault("errors",{})[op[3:]]=reason
        else:
            values={k:(v if k=="fw" else int(v,16 if k=="flags" else 10)) for k,v in _fields(m[2]).items()}
            if "max_output_mV" in values:   # Legacy firmware named this raw setting as a voltage.
                values["output_limit_raw"]=values.pop("max_output_mV")
            if any(isinstance(v,int) and v>65535 for v in values.values()):
                return False
            if "flags" in values and any(values[name]!=(values["flags"]>>b)&1
                                         for name,b in (("enabled",0),("stall",2),("protected",3))):
                return False
            wheels.setdefault(m[1],{}).update(values)
        self.power_state(at,"reading")
        return True

    def read(self, line, at):
        try:
            valid = self._decode(line, at)
        except (ValueError, KeyError, IndexError):
            return False
        if valid:
            self.last_rx = at
        return valid

    def _decode(self, line, at):
        # A lossy radio can splice two responses. Match critical state/command
        # messages in full and never search for embedded command echoes.
        cap = re.fullmatch(r"ROWREMOTE start=1 stop=1(?: jog_min_mm=(\d+) jog_max_mm=(\d+))?"
                           r"(?: jog_forward=([01]))?(?: power=([01]))?(?: jog_right2200=([01]))?(?: ridge_jog=([01]))?"
                           r"(?: ridge_bidir=([01]))?(?: train=([01]))?(?: score5=([01]))?"
                           r"(?: jog_right_max_mm=(\d{1,4}))?"
                           r"(?: jog_speed_max_mm_s=(\d{1,4}))?"
                           r"(?: jog_torque_max_ma=(\d{1,4}))?"
                           r"(?: train_adaptive_mm=(\d{1,4}) train_adaptive_speed_max_mm_s=(\d{1,4}))?"
                           r"(?: jog_long=([01]))?(?: jog_auto_pick=([01]))?(?: upper_read=([01]))?"
                           r"(?: lean=([01]))?(?: rolling_pick=([01]))?",line)
        if cap:
            self.remote = True
            self.jog_range = None
            if cap[1] is not None and 0 < int(cap[1]) <= int(cap[2]):
                self.jog_range = (int(cap[1]), int(cap[2]))
            self.jog_forward = cap[3] == "1"
            self.power_supported = cap[4] == "1"
            self.jog_right2200 = cap[5] == "1"
            self.ridge_jog = cap[6] == "1"
            self.ridge_bidir = cap[7] == "1"
            self.train_supported = cap[8] == "1"
            self.score_five = cap[9] == "1"
            right_max = int(cap[10]) if cap[10] is not None else 0
            self.jog_right_max_mm = right_max if self.jog_range and self.jog_range[1] < right_max <= 4000 else None
            self.jog_long = cap[15] == "1"
            self.jog_auto_pick = cap[16] == "1"
            self.upper_read = cap[17] == "1"
            self.lean_supported = cap[18] == "1"
            self.rolling_pick_supported = cap[19] == "1"
            speed_max = int(cap[11]) if cap[11] is not None else 0
            self.jog_speed_max_mm_s = speed_max if JOG_SPEED_MIN_MM_S <= speed_max <= 650 else None
            torque_max = int(cap[12]) if cap[12] is not None else 0
            self.jog_torque_max_ma = torque_max if 0 < torque_max <= 5000 else None
            self.train_adaptive_mm = self.train_adaptive_speed_max_mm_s = None
            if cap[13] == "3000" and 470 <= int(cap[14]) <= 550 and 3000 <= torque_max <= 5000:
                self.train_adaptive_mm = int(cap[13])
                self.train_adaptive_speed_max_mm_s = int(cap[14])
            return True
        lean = re.fullmatch(r"ROWLEAN target=(\d+) offset=(-?\d+)", line)
        if lean:
            self.lean_target_mm = int(lean[1])
            self.lean_offset_mm = int(lean[2])
            return True
        rolling = re.fullmatch(r"ROWROLLING (on|off)", line)
        if rolling:
            self.rolling_pick_enabled = rolling[1] == "on"
            return True
        learned = re.fullmatch(r"ROWLEARN left_milli=(-?\d+) right_milli=(-?\d+)",line)
        if learned:
            self.slip_milli = [int(v) for v in learned.groups()]
            return True
        fit = re.fullmatch(r"ROWFIT run=(\d+) dir=(LEFT|RIGHT) samples=(\d+) coverage_mm=(\d+) fit_milli=(-?\d+)",line)
        if fit:
            self.last_fit = dict(run=int(fit[1]),direction=fit[2],samples=int(fit[3]),coverage_mm=int(fit[4]),fit_milli=int(fit[5]))
            return True
        heading = re.fullmatch(r"ROWTRAIN active=([01]) next=(LEFT|RIGHT) yaw0_cdeg=(-?\d+) trim10=(-?\d+)/(-?\d+)",line)
        if heading:
            self.training_heading = dict(active=heading[1]=="1",yaw_deg=int(heading[3])/100,
                                         right_trim=int(heading[4])/10,left_trim=int(heading[5])/10)
            return True
        if line.startswith("ROWPOWER "):
            return self._power_line(line,at)
        if line.startswith("ROWFW "):
            return self._fw_line(line,at)
        rescue = re.fullmatch(r"CANRESCUE id=([1-4]) (X|EMM)->1M", line)
        if rescue:
            self.can_rescue[int(rescue[1])] = f"{rescue[2]}->1M"
            return True
        fws = re.fullmatch(r"ROWFWSYNC ready=([01]) target=(X|EMM) active=([0-4]) verified=0x([0-9A-Fa-f]+)", line)
        if fws:
            self.fw_ready = fws[1] == "1"
            self.fw_target = fws[2]
            self.fw_active = int(fws[3])
            self.fw_verified_mask = int(fws[4], 16)
            return True
        if line.startswith("ROWJOG "):
            m = re.fullmatch(r"ROWJOG (RUN|STOPPING|STOPPED|DONE) dir=(LEFT|RIGHT|FORWARD) "
                             r"s=(-?\d+) goal=(\d+)(.*?) why=([\w /.-]+) rev=(\S+)",line)
            if not m:
                return False
            extra = _fields(m[5])
            terminal_meta=extra.pop("endmeta",None)
            optional = {"raw_mm":"raw_mm", "scale_milli":"scale_milli", "run":"jog_run_id",
                        "ms":"board_ms", "start_ms":"start_board_ms", "end_ms":"end_board_ms"}
            if any(k not in optional for k in extra):
                return False
            values = {optional[k]:int(v) for k,v in extra.items()}
            if terminal_meta is not None:
                from ridge_training_trace import decode_endmeta
                meta=decode_endmeta(terminal_meta)
                if m[1] not in ("DONE","STOPPED") or meta is None or "end_board_ms" not in values:
                    return False
                values["train_endmeta"]=meta
            self._revision(m[7])
            if all(k in values for k in ("board_ms","start_board_ms","jog_run_id")):
                start=values["start_board_ms"]
                terminal=m[1] in ("DONE","STOPPED")
                if terminal and "end_board_ms" not in values:
                    old=self.groups.get("route",(None,{}))[1]
                    if (old.get("jog_run_id"),old.get("start_board_ms"))==(values["jog_run_id"],start):
                        if old.get("end_board_ms") is not None:
                            values["end_board_ms"]=old["end_board_ms"]
                        elif old.get("state") in ("RUN","STOPPING"):
                            values["end_board_ms"]=values["board_ms"]
                tick=values.get("end_board_ms") if terminal else values["board_ms"]
                if tick is not None:
                    values["duration_ms"]=(tick-start)&0xffffffff
            self._set("route",at,kind="jog",state=m[1],direction=m[2],run_id=None,phase=None,
                      s_mm=int(m[3]),goal_mm=int(m[4]),reason=m[6],target_id=None,**values)
            return True
        if line.startswith("X5 rev="):
            m = re.fullmatch(r"X5 rev=(\S+) eth=(\S+) peer=([01]) bench=(\w+) job=(\d+) "
                             r"flags=(\d+) wheel_age=(\d+) vFL=(-?\d+/-?\d+) yaw10=(-?\d+) "
                             r"rate10=(-?\d+) arm=(\S+) last=(\d+) result=(\d+)", line)
            if not m:
                return False
            self._revision(m[1])
            flags, age = int(m[6]), int(m[7])
            self._set("can1", at, wheel_age_ms=age, valid=bool(flags & 2),
                      velocity_mm_s=_ints(m[8], 2) if flags & 2 else None)
            previous_arm = (self.groups.get("arm") or (None, {}))[1]
            voltage = {k: previous_arm[k] for k in ("voltage_id", "voltage_mv") if k in previous_arm}
            if m[11] not in ("BUS_VOLTAGE", "STOPPING", "STOW_CHECK"):
                voltage.clear()
            self._set("arm", at, phase=m[11], job=int(m[5]), last_job=int(m[12]),
                      last_result=int(m[13]), bench=m[4], **voltage)
            self._set("ethernet", at, link=m[2], peer=bool(int(m[3])))
            return True
        if line.startswith("UPPERFAULT "):
            m = re.fullmatch(r"UPPERFAULT BUS_VOLTAGE id=([135]) mv=(\d{1,5})", line)
            sample = self.groups.get("arm")
            if m and sample and at-sample[0] < 1.0 and int(m[2]) <= 65535:
                sample[1].update(voltage_id=int(m[1]), voltage_mv=int(m[2]))
                return True
            return False
        if line.startswith("ROW220 "):
            m = re.fullmatch(r"ROW220 FAULT run=(\d+) phase=(\d+) why=([\w /.-]+) "
                             r"arm=(\w+) mode=(RIDGES|OPEN) s=(-?\d+) target=(-?\d+)", line)
            if m:
                self._set("row_fault", at, run_id=int(m[1]), phase=int(m[2]), reason=m[3],
                          arm=m[4], mode=m[5], s_mm=int(m[6]), target_mm=int(m[7]))
                return True
            m = re.fullmatch(r"ROW220 (RUN|STOPPING|STOPPED|DONE|READY) run=(\d+) phase=(\d+) "
                             r"dir=(-?\d+) s=(-?\d+) goal=(-?\d+) target=(\d+) "
                             r"why=([\w /.-]+) mode=(RIDGES|OPEN) rev=(\S+)"
                             r"(?: raw_mm=(-?\d+) scale_milli=(\d+))?", line)
            if m:
                self._revision(m[10])
                self.mode = m[9]
                self._set("route", at, kind="patrol", state=m[1], run_id=int(m[2]), phase=int(m[3]),
                          direction=int(m[4]), s_mm=int(m[5]), goal_mm=int(m[6]),
                          target_id=int(m[7]), reason=m[8],
                          raw_mm=int(m[11]) if m[11] is not None else None,
                          scale_milli=int(m[12]) if m[12] is not None else None)
                return True
            m = re.fullmatch(r"ROW220 KEYS DEFAULT RIGHT mode=(OPEN|RIDGES)", line)
            if m:
                self.mode = m[1]
                self._set("route", at, state="READY", run_id=None, phase=None, s_mm=None,
                          goal_mm=None, target_id=None, reason=None)
                return True
            m = re.fullmatch(r"ROW220 KEY MODE (OPEN|RIDGES)", line)
            if m:
                self.mode = m[1]
                return True
            if line == "ROW220 OTHER TASK ACTIVE":
                self._set("route", at, state="OTHER_ACTIVE", run_id=None, phase=None,
                          s_mm=None, goal_mm=None, target_id=None, reason=line)
                return True
            if line.startswith("ROW220 KEY WAIT FIRST FEEDBACK "):
                self._set("route", at, state="WAIT", run_id=None, phase=None, s_mm=None,
                          goal_mm=None, target_id=None, reason=line)
                return True
            return False
        v = _fields(line)
        if line.startswith("ARC110 "):
            if not re.fullmatch(r"ARC110 (READY|RUN|STOPPING|STOPPED|DONE) [\w /.-]+ phase=\d+ "
                                r"mm=-?\d+ cmdF=-?\d+ cmdR=-?\d+ peakF=-?\d+ peakR=-?\d+ "
                                r"exitF=-?\d+ yaw_cdeg=-?\d+ F/B/L/R=[-\d/]+ encF/R=[-\d/]+ "
                                r"exitR=-?\d+ center=-?\d+ t=\d+ rev=\S+", line):
                return False
            self._revision(v["rev"])
            self._range("ranges", at, _ints(v["F/B/L/R"], 4))
            if line.startswith("ARC110 READY IDLE "):
                self._set("route", at, state="READY", run_id=None, phase=None, s_mm=None,
                          goal_mm=None, target_id=None, reason="IDLE")
            return True
        if line.startswith("ROWDRV "):
            if not line.endswith("rpm="+v.get("rpm", "?")):
                return False
            self._set("drive", at, run_id=int(v["run"]), s_mm=int(v["s"]), x_mm=int(v["x"]),
                      line_x_mm=int(v["line"]) if "line" in v else None,
                      board_ms=int(v["t"]),phase=int(v["ph"]),yaw_deg=int(v["yaw10"])/10.,
                      yaw_rate_dps=int(v["rate10"])/10. if "rate10" in v else None,
                      turn_command_dps=int(v["turn10"])/10. if "turn10" in v else None,
                      wheel_goal=_ints(v["wheelGoal"], 4), rpm=_ints(v["rpm"], 4),
                      cmd_mm_s=_ints(v["cmdFL"], 2), feedback_mm_s=_ints(v["velFL"], 2),
                      pose_valid=bool(int(v["pose"])))
            return True
        if line.startswith("ROWLINE "):
            if not line.endswith("imuFresh="+v.get("imuFresh","?")):
                return False
            self._set("ridge", at, distance_mm=_ints(v["F/B"], 2), age_ms=_ints(v["age_ms"], 2),
                      have_line=bool(int(v["haveLine"])), wheel_mask=int(v["wheelMask"], 16))
            return True
        if line.startswith("ROWLASER "):
            self._range("ranges", at, _ints(v["F/B/L/R"], 4))
            return True
        m = re.fullmatch(r"ROWSCALE left_milli=(\d+) right_milli=(\d+) forward_milli=(\d+)",line)
        if m:
            self._set("scale",at,left_milli=int(m[1]),right_milli=int(m[2]),forward_milli=int(m[3]))
            return True
        if line.startswith("TOF bits F/B/L/R "):
            if not line.endswith("recoveries="+v.get("recoveries","?")):
                return False
            self._set("range_health", at, age_ms=_ints(v["frame_age_ms"], 4),
                      raw_status=_ints(v["raw_status"], 4), idle_mask=int(v["idle"], 16),
                      weak_mask=int(v["weak"], 16))
            return True
        if line.startswith("IMU "):
            if not line.endswith("wheel_backup="+v.get("wheel_backup","?")):
                return False
            age = int(v["age_ms"])
            counts={key:int(v[key]) for key in ("frames","gyro_frames","board_ms","baud","probe","drops","ore","bad",
                                               "dma_idle","dma_errors","line_errors") if key in v}
            self._set("imu", at, yaw_deg=int(v["yaw_cdeg"])/100, sample_age_ms=age,
                      valid=age<=200 and int(v["frames"])>0, **counts)
            return True
        if line.startswith("BASEWHEELS "):
            match=re.fullmatch(r"BASEWHEELS ms=(\d{1,10}) flags=((?:[\da-fA-F]{2}|-)(?:/(?:[\da-fA-F]{2}|-)){3}) "
                               r"rpm=((?:-?\d{1,5}|-)(?:/(?:-?\d{1,5}|-)){3})",line)
            if not match or int(match[1])>0xffffffff:
                return False
            flags=[None if value=="-" else int(value,16) for value in match[2].split("/")]
            rpm=[None if value=="-" else int(value) for value in match[3].split("/")]
            if any(abs(v)>65535 for v in rpm if v is not None):
                return False
            self._set("wheel_status",at,board_ms=int(match[1]),flags=flags,rpm=rpm)
            return True
        if line == "BASEFAULT none":
            self._set("fault", at, cause=None, id=None, op=None, frame=None, run_id=None)
            self.groups.pop("fault_drive",None)
            return True
        if line.startswith("BASEFAULTDRIVE "):
            m=re.fullmatch(r"BASEFAULTDRIVE run=(\d+) id=([1-4]) fault_ms=(\d+) flags=(0x[0-9A-F]{2}|NA) "
                           r"flags_ms=(\d+) rpm=(-?\d+|NA) rpm_ms=(\d+) bus_mV=(\d+|NA) bus_ms=(\d+)",line)
            if not m:
                return False
            sample=dict(run_id=int(m[1]),id=int(m[2]),fault_ms=int(m[3]))
            for key,value,stamp in (("flags",m[4],m[5]),("rpm",m[6],m[7]),("bus_mV",m[8],m[9])):
                if value=="NA":
                    if int(stamp)!=0:
                        return False
                    sample[key]=None
                else:
                    sample[key]=int(value,16 if key=="flags" else 10)
                sample[key+"_ms"]=int(stamp)
            self._set("fault_drive", at, **sample)
            return True
        if line.startswith("BASEFAULT cause="):
            if not line.endswith("limit_mm10="+v.get("limit_mm10","?")):
                return False
            self._set("fault", at, cause=v["cause"], id=int(v["id"]), op=v["op"],
                      frame=v["data"], run_id=int(v["run"]), board_ms=int(v["ms"]),
                      elapsed_ms=int(v["elapsed_ms"]), raw=line)
            return True
        if line.startswith("HEALTH uptime="):
            stamp = int(v["uptime"])
            if self.uptime is not None and stamp < self.uptime:
                self.__init__()
            self.uptime = stamp
            return True
        return False

    def snapshot(self, at, port_open):
        online = port_open and self.last_rx is not None and at-self.last_rx <= FRESH_S
        def group(name):
            item = self.groups.get(name)
            if item is None:
                return None
            stamp, value = item
            elapsed = max(0., at-stamp)
            return dict(copy.deepcopy(value), age_s=round(elapsed, 3), fresh=online and elapsed<=FRESH_S)
        out = {key: group(key) for key in GROUPS if key != "laser"}
        route = out["route"] or {}
        run = route.get("jog_run_id") if route.get("kind")=="jog" else route.get("run_id")
        wheels=out["wheel_status"]
        if wheels and route.get("kind")=="jog":
            moving=route["state"] in ("RUN","STOPPING")
            boundary=route.get("start_board_ms" if moving else "end_board_ms")
            if boundary is not None and ((wheels["board_ms"]-boundary)&0xffffffff)>=0x80000000:
                wheels["fresh"]=False
            if moving and wheels["age_s"]>.6:
                wheels["fresh"]=False
        drive = out["drive"]
        if drive and (not run or drive["run_id"] != run):
            out["drive"] = None
        elif drive and route.get("kind") == "jog":
            # Older boards only emitted ROWDRV for patrols. Require a jog-capable
            # firmware and a board timestamp belonging to this movement.
            version = re.search(r"R(\d+)\.(\d+)", self.revision or "")
            start = route.get("start_board_ms")
            if (not version or tuple(map(int,version.groups())) < (31,15) or start is None
                    or (drive["board_ms"] - start) % 2**32 >= 2**31):
                out["drive"] = None
            elif not drive["pose_valid"] and route.get("state") in ("STOPPED", "DONE"):
                # After a jog, R31.15 keeps the last moving body vectors while
                # it continues reporting the four wheel orders and readings.
                if drive["wheel_goal"] == [0,0,0,0]:
                    drive["cmd_mm_s"] = [0,0]
                if drive["rpm"] == [0,0,0,0]:
                    drive["feedback_mm_s"] = [0,0]
        first = out["fault"]
        if first and first["cause"] and (not run or first["run_id"]!=run):
            out["fault"] = None
        elif first and first["cause"]:
            sample=group("fault_drive")
            if sample and (sample["run_id"],sample["id"],sample["fault_ms"])==(run,first["id"],first["board_ms"]):
                first["drive_sample"]=sample
        ranges = self.groups.get("ranges")
        ridge, health = group("ridge"), group("range_health")
        if not (ranges or ridge or health):
            out["laser"] = None
        else:
            distance = [None]*4
            stamps = [None]*4
            if ranges:
                stamps = [ranges[0]]*4
                distance = list(ranges[1])
            if ridge and (not ranges or self.groups["ridge"][0] >= ranges[0]):
                distance[:2] = ridge["distance_mm"]
                stamps[:2] = [self.groups["ridge"][0]]*2
            distance = [v if v is not None and v>=0 and online and at-st<=FRESH_S else None
                        for v,st in zip(distance,stamps)]
            age = list(health["age_ms"]) if health else [None]*4
            raw = list(health["raw_status"]) if health else [None]*4
            valid = [None if not health or not health["fresh"] or mm is None else
                     raw[i]==9 and age[i]<=180 and not health["idle_mask"]&(1<<i)
                     for i,mm in enumerate(distance)]
            out["laser"] = dict(distance_mm=distance, age_ms=age, raw_status=raw, valid=valid,
                                age_s=health["age_s"] if health else None,
                                fresh=bool(health and health["fresh"]),
                                have_line=ridge["have_line"] if ridge and ridge["fresh"] else None)
        out.update(connected=bool(online), revision=self.revision, mode=self.mode,
                   can_rescue=dict(self.can_rescue),
                   fw_ready=self.fw_ready if online else None,
                   fw_verified_mask=self.fw_verified_mask if online else None,
                   fw_active=self.fw_active if online else 0,
                   fw_target=self.fw_target if online else None)
        return out


def _serial_port(name):
    import serial
    port = serial.Serial(port=None, baudrate=115200, timeout=.04, write_timeout=.35)
    port.dtr = port.rts = False
    port.port = name
    port.open()
    return port


class WriteReceipt(Future):
    """A local UART write receipt. Board and wheel feedback is reported separately."""

    def result(self, timeout=1.):
        try:
            return super().result(timeout)
        except ReceiptTimeout as exc:
            raise RuntimeError("未取得串口写入结果，请查看底盘反馈") from exc


class WirelessChassis:
    """One wakeable UART writer, with receive processing independent of command dispatch."""

    POLL = ("row220 remote", "row220 status", "x5status", "row220 drive", "tofdiag",
            "imu", "row220 can", "row220 status", "x5status", "status", "health", "row220 scale")

    def __init__(self, port="COM18", *, serial_factory=None, clock=time.monotonic, capture_event=None, auto_discover=False):
        self.port = port
        self._open = serial_factory or _serial_port
        self._clock = clock
        self._capture_event = capture_event
        self._auto_discover = bool(auto_discover)
        self._lock = threading.RLock()
        self._exit = threading.Event()
        self._wake = threading.Event()
        self._thread = None
        self._arm_records = deque(maxlen=512)
        self._load_samples = deque(maxlen=256)
        self._trial_archives = deque()
        self._trial = None
        self._upper_ticket = 0
        self._reset()

    def _reset(self):
        self._connection_epoch = getattr(self, '_connection_epoch', 0) + 1
        self._telemetry = ChassisTelemetry()
        self._capture_refusal = None
        self._port_open = False
        self._pending = None
        self._pending_receipt = None
        self._writing = self._writing_receipt = None
        self._pending_until = None
        self._power_queued = self._power_deadline = None
        self._torque_deadline = None
        self._start_sent = None
        self._previous_run = None
        self._motion_command = None
        self._stop_sent = None
        self._action = ""
        self._error = ""
        self._training = None
        self._training_message = ""
        self._scale_requested = False
        self._priority_poll = None
        self._upper_pending = self._upper_command = None
        self._live_load = {}
        self._live_load_run = None

    def connect(self):
        with self._lock:
            previous=self._thread
            if previous and previous.is_alive() and not self._exit.is_set():
                return
        if previous and previous.is_alive():
            previous.join(1.5)
        with self._lock:
            if self._thread and self._thread.is_alive():
                return
            self._reset()
            self._exit.clear()
            self._thread = threading.Thread(target=self._worker, name="wireless-f407", daemon=True)
            self._thread.start()

    def disconnect(self):
        with self._lock:
            self._exit.set()
            self._cancel_dispatch("无线串口已关闭，指令未发送")
            self._cancel_upper("无线串口已关闭")
            self._wake.set()
            thread = self._thread
        if thread and thread is not threading.current_thread():
            thread.join(1.5)

    def snapshot(self):
        with self._lock:
            at = self._clock()
            out = self._telemetry.snapshot(at, self._port_open)
            route = out["route"] or {}
            fresh_route = out["connected"] and route.get("fresh")
            at_rest = fresh_route and route.get("state") in REST
            pending_start = self._start_sent is not None or self._pending not in (None,STOP)
            arm = out["arm"] or {}
            job_active = bool(arm.get("fresh") and arm.get("job"))
            stop_requested = self._pending == STOP or self._writing == STOP or self._stop_sent is not None
            missing_stop_ack = (self._stop_sent is not None and at-self._stop_sent>3.
                                and not (fresh_route and route.get("state")=="STOPPING"))
            action_message=self._action
            if self._pending==STOP or self._writing==STOP:
                action_message="正在写入停车指令"
            elif fresh_route and route.get("state")=="STOPPING":
                action_message="F407 正在执行停车，四轮反馈见下方"
            elif missing_stop_ack:
                action_message="停车指令已写入，尚无新的底盘停车回报"
            elif self._start_sent is not None and at-self._start_sent>3. and self._stop_sent is None:
                action_message="未收到本次启动确认，执行结果未知"
            elif fresh_route and route.get("kind")=="jog" and route.get("state")=="RUN":
                action_message={"START FOLLOW":"低速起步，等待四轮跟随",
                                "START RAMP":"四轮已跟随，正在平滑提速",
                                "RECOVERY UNLOAD":"横移卡滞，正在卸载",
                                "RECOVERY PROBE":"横移卡滞后低速试走",
                                "RECOVERY HOLD":"恢复条件不足，零速等待",
                                "RECOVERY RESUMED":"四轮跟随已恢复，继续本趟横移"}.get(route.get("reason"),action_message)
            idle = bool(at_rest and self._telemetry.remote and not pending_start and self._torque_deadline is None
                        and not stop_requested and not job_active)
            upper_fault = upper_fault_message(arm)
            can_start = idle and self._telemetry.fw_ready is not False and not (arm.get("fresh") and arm.get("phase") == "BUS_VOLTAGE")
            wheels = out["can1"] or {}
            can_jog = bool(can_start and wheels.get("fresh") and wheels.get("valid")
                           and wheels.get("velocity_mm_s")==[0,0] and arm.get("fresh"))
            jog_range = self._telemetry.jog_range
            fault_stop=bool(fresh_route and route.get("state")=="STOPPED" and
                            (out["fault"] or {}).get("cause") and "CAN" in (route.get("reason") or ""))
            can_power=bool(idle and not fault_stop and self._telemetry.power_supported and self._power_queued is None and
                           self._power_deadline is None and arm.get("fresh") and arm.get("bench")=="OFF")
            power_busy=self._power_queued is not None or self._power_deadline is not None
            wheel_status=out["wheel_status"] or {}
            stationary=_wheels_still(wheel_status)
            stationary_known=_wheels_still(wheel_status, allow_missing=True)
            ready_arm=arm.get("fresh") and arm.get("phase")=="IDLE" and arm.get("bench")=="OFF"
            can_torque=bool(can_start and not self._training and self._telemetry.jog_torque_max_ma
                            and stationary and not power_busy and ready_arm)
            can_switch_fw=bool(idle and not self._training and not power_busy and ready_arm and stationary_known)
            if self._training:
                torque_wait="正在往返调试"
            elif power_busy:
                torque_wait="正在读取四轮电参"
            elif not at_rest:
                torque_wait="等待 F407 回报待机"
            elif pending_start or stop_requested or self._torque_deadline is not None:
                torque_wait="上一条指令还在回读"
            elif not wheel_status.get("fresh") or any(rpm is None for rpm in wheel_status.get("rpm", [])):
                torque_wait="正在刷新四轮转速回报"
            elif not stationary:
                torque_wait="至少一轮转速仍超过 1 rpm"
            elif not ready_arm:
                torque_wait="等待机械臂空闲回报"
            else:
                torque_wait=""
            live_wheels = {
                wid: dict(phase_mA=e["phase_mA"], peak_mA=e["peak_mA"],
                          bus_mV=e["bus_mV"], min_mV=e["min_mV"], s_mm=e["s_mm"],
                          age_s=round(max(0.0, at - e["updated_at"]), 2),
                          fresh=bool(out["connected"] and (at - e["updated_at"]) <= 2.5))
                for wid, e in self._live_load.items()
            }
            live_fresh = any(w["fresh"] for w in live_wheels.values())
            live_load = dict(run_id=self._live_load_run, fresh=live_fresh, wheels=live_wheels) if live_wheels else None
            out.update(port=self.port, port_open=self._port_open, connection_epoch=self._connection_epoch, last_action=action_message,
                       error=self._error, upper_fault=upper_fault, remote_supported=self._telemetry.remote,
                       can_start=can_start and not self._training, can_jog=bool(can_jog and jog_range and not self._training),
                       train_supported=self._telemetry.train_supported,
                       scored_training_supported=self._telemetry.score_five,
                       trials=self._trial.summary() if self._trial else None,
                       training_active=bool(self._training),training_message=self._training_message,
                       slip_milli=self._telemetry.slip_milli,training_heading=self._telemetry.training_heading,
                       last_training_fit=self._telemetry.last_fit,
                       jog_right2200_supported=self._telemetry.jog_right2200,
                       jog_right_max_mm=self._telemetry.jog_right_max_mm,
                       jog_long=self._telemetry.jog_long,jog_auto_pick=self._telemetry.jog_auto_pick,
                       jog_speed_max_mm_s=self._telemetry.jog_speed_max_mm_s,
                       jog_torque_max_ma=self._telemetry.jog_torque_max_ma,
                       train_adaptive_mm=self._telemetry.train_adaptive_mm,
                       train_adaptive_speed_max_mm_s=self._telemetry.train_adaptive_speed_max_mm_s,
                       train_adaptive_target_ms=ADAPTIVE_TARGET_MS if self._telemetry.train_adaptive_mm else None,
                       ridge_jog_supported=self._telemetry.ridge_jog,
                       lean_supported=self._telemetry.lean_supported,
                       lean_target_mm=self._telemetry.lean_target_mm,
                       rolling_pick_supported=self._telemetry.rolling_pick_supported,
                       rolling_pick_enabled=self._telemetry.rolling_pick_enabled,
                       live_load=live_load,
                       can_read_power=can_power and not self._training,power_supported=self._telemetry.power_supported,power_fault_stop=fault_stop,
                       can_set_torque=can_torque, torque_wait=torque_wait,
                       can_switch_fw=can_switch_fw, can_switch_fw_all=bool(can_switch_fw and stationary),
                       upper_read_supported=self._telemetry.upper_read,
                       can_read_upper=bool(self._telemetry.upper_read and idle and not self._training and
                                           stationary and not power_busy and arm.get("fresh") and
                                           arm.get("bench")=="OFF"),
                       can_calibrate_forward=bool(can_jog and not self._training and self._telemetry.jog_forward and
                                                  jog_range and jog_range[0]<=1000<=jog_range[1]),
                       jog_range_mm=list(jog_range) if jog_range else None,
                       can_stop=bool(self._port_open and not self._exit.is_set()))
            return out

    def read_upper(self, node):
        if type(node) is not int or not 1 <= node <= 6:
            raise ValueError("请选择上层 ID1～6")
        with self._lock:
            hw=self.snapshot()
            if not hw["upper_read_supported"]:
                raise RuntimeError("当前 F407 固件未报告 CAN2 单轴回读能力")
            if not hw["can_read_upper"] or self._upper_pending is not None:
                raise RuntimeError("等待 F407 待机、四轮静止及 CAN2 空闲")
            self._upper_ticket=self._upper_ticket % 2147483647 + 1
            future=Future()
            self._upper_pending=(node,self._upper_ticket,future)
            self._upper_command=f"row220 upper {node} {self._upper_ticket}"
            self._wake.set()
        try:
            return future.result(timeout=1.8)
        except ReceiptTimeout:
            raise RuntimeError(f"CAN2 ID{node} 回读超时") from None
        finally:
            with self._lock:
                if self._upper_pending and self._upper_pending[2] is future:
                    self._upper_pending=self._upper_command=None

    def _upper_reply(self,line):
        pending=self._upper_pending
        m=re.fullmatch(r"ROWUPPER id=([1-6]) ticket=(\d+) result=([A-Z0-9_]+)(?: (.+))?",line)
        if not pending or not m or (int(m[1]),int(m[2]))!=pending[:2]:
            return
        result=m[3]
        tail=m[4] or ""
        data=re.fullmatch(r"q10=(-?\d+) target10=(-?\d+) rpm10=(-?\d+) ma=(\d+) mv=(\d+) "
                          r"flags=([\dA-F]{2}) home=([\dA-F]{2}) fw=([\dA-F]+)",tail)
        if result=="OK" and data:
            pending[2].set_result(dict(q=int(data[1])/10, target=int(data[2])/10,
                                       rpm=int(data[3])/10, mA=int(data[4]), bus_mV=int(data[5]),
                                       flags=int(data[6],16), home=int(data[7],16), firmware="0x"+data[8]))
        elif result!="OK":
            pending[2].set_exception(RuntimeError(result+(" · "+tail if tail else "")))
        else:
            return
        self._upper_pending=self._upper_command=None

    def _cancel_upper(self, reason):
        if self._upper_pending is not None:
            self._upper_pending[2].set_exception(InterruptedError(reason))
            self._upper_pending=self._upper_command=None

    def read_power(self):
        with self._lock:
            if not self.snapshot()["can_read_power"]:
                raise RuntimeError("四轮读电参需要支持 power=1 的固件、底盘待机及新的上层空闲回报")
            now=self._clock()
            self._power_queued=now
            self._telemetry.power_state(now,"queued",reset=True)
            self._wake.set()

    def _cancel_power(self,now):
        if self._power_queued is not None:
            self._power_queued=None
            self._telemetry.power_state(now,"cancelled")

    def switch_fw_x(self, node=None):
        if node is not None and (type(node) is not int or not 1 <= node <= 4):
            raise ValueError("单轮切换仅支持 ID 1～4")
        with self._lock:
            snap = self.snapshot()
            if not snap["connected"] or not snap["can_switch_fw"]:
                raise RuntimeError(snap["upper_fault"] or "等待 F407 待机、机械臂空闲且已知车轮静止")
            if node is None and not snap["can_switch_fw_all"]:
                raise RuntimeError("全部四轮切换需四轮全部在线并静止；离线单轮可选择对应 ID 单独尝试")
            cmd = f"row220 fw x {node}" if node is not None else "row220 fw x"
            return self._dispatch(cmd)

    def set_torque_current(self, ma):
        with self._lock:
            limit = self._telemetry.jog_torque_max_ma
            if not limit or type(ma) is not int or not 1000 <= ma <= limit:
                raise ValueError(f"请输入 1000～{limit or 3000} mA 的整数，且固件须支持电流调节")
            status=self.snapshot()
            if not status["can_set_torque"]:
                raise RuntimeError(status["torque_wait"] or "底盘还无法设置闭环电流")
            return self._dispatch(f"{TORQUE}{ma}")

    def set_lean(self, mm):
        if isinstance(mm, bool) or not isinstance(mm, numbers.Integral) or not 0 <= int(mm) <= 80:
            raise ValueError("靠垄偏置须为 0～80 mm 的整数")
        with self._lock:
            snap = self.snapshot()
            if not snap["connected"] or not self._telemetry.lean_supported:
                raise RuntimeError("当前底盘未连接或固件不支持靠垄偏置")
            self._telemetry.lean_target_mm = int(mm)
            return self._dispatch(f"row220 lean {int(mm)}")

    def set_rolling_pick(self, enabled):
        if not isinstance(enabled, bool):
            raise ValueError("Rolling Pick 开关须为布尔值")
        with self._lock:
            snap = self.snapshot()
            if not snap["can_start"] or not self._telemetry.rolling_pick_supported:
                raise RuntimeError("当前底盘忙或固件不支持移动中连续采摘")
            self._telemetry.rolling_pick_enabled = enabled
            return self._dispatch("row220 rolling " + ("on" if enabled else "off"))

    def _torque_status(self, now, **changes):
        prior = self._telemetry.groups.get("torque", (None, {}))[1]
        self._telemetry._set("torque", now, **dict(prior, **changes))

    def _torque_line(self, line, now):
        active = self._telemetry.groups.get("torque")
        if self._torque_deadline is None or not active:
            return
        data = active[1]
        wanted = data["requested_ma"]
        reading = re.fullmatch(r"ROWTORQUE READ ma=(\d{1,4})", line)
        wheel = re.fullmatch(r"ROWTORQUE id=([1-4]) mA=(\d{1,5}) result=([A-Z_]+)", line)
        done = re.fullmatch(r"ROWTORQUE DONE ma=(\d{1,4}) ok=([01])", line)
        refused = re.fullmatch(r"ROWTORQUE REFUSED ([A-Za-z_ 0-9.-]+)", line)
        if reading and int(reading[1]) == wanted:
            self._torque_status(now, state="reading")
        elif wheel:
            data["wheels"][wheel[1]] = dict(ma=int(wheel[2]), result=wheel[3])
            self._torque_status(now, state="reading")
        elif done and int(done[1]) == wanted:
            board_verified = done[2] == "1" and all(
                result["ma"] == wanted and result["result"] in ("VERIFIED","ALREADY")
                for result in data["wheels"].values())
            settled = board_verified and len(data["wheels"]) == 4
            self._torque_status(now, state="done" if settled else "partial", board_verified=board_verified)
            self._action = f"四轮闭环电流已回读为 {wanted} mA" if settled else "四轮闭环电流未全部确认，查看分轮回读"
            self._torque_deadline = None
        elif refused:
            self._torque_status(now, state="refused", reason=refused[1])
            self._action = "F407 拒绝调整闭环电流"
            self._torque_deadline = None

    def _cancel_dispatch(self, reason):
        if self._pending_receipt is not None:
            self._pending_receipt.set_exception(RuntimeError(reason))
        self._pending=self._pending_receipt=self._pending_until=None

    def _dispatch(self, command):
        if self._exit.is_set() or not self._port_open:
            raise RuntimeError("无线串口未连接，指令未发送")
        if command==STOP:
            if self._pending==STOP:
                return self._pending_receipt
            if self._writing==STOP:
                return self._writing_receipt
            self._cancel_dispatch("动作在串口写入前已被停车取消")
        elif self._writing is not None or self._pending is not None:
            raise RuntimeError("串口正在写入，本次动作未发送")
        self._cancel_power(self._clock())
        self._pending=command
        self._pending_receipt=WriteReceipt()
        # A late dispatch may never turn an old click into a new movement.
        self._pending_until=None if command==STOP else self._clock()+.12
        self._action=("正在写入停车指令" if command==STOP else
                      "正在写入闭环电流设置" if command.startswith(TORQUE) else
                      "正在切换驱动为 X 固件并写入 5A 参数" if command.startswith("row220 fw ") else
                      "正在写入横移比例标定" if command.startswith("row220 scale ") else
                      "正在写入靠垄偏置" if command.startswith("row220 lean ") else
                      "正在切换移动抓取模式" if command.startswith("row220 rolling ") else "正在写入运动指令")
        self._wake.set()
        return self._pending_receipt

    def start(self):
        with self._lock:
            snap = self.snapshot()
            if not snap["can_start"]:
                raise RuntimeError(snap["upper_fault"] or "请检查无线串口、固件远程启动能力和当前巡采状态")
            self._previous_run = (self._telemetry.groups.get("route") or (None, {}))[1].get("run_id")
            return self._dispatch(START)

    def jog(self, direction, mm=100, guide="auto", rear_mm=None, *, speed_mm_s=None, auto_pick=False):
        if direction not in ("left","right"):
            raise ValueError("请选择横移方向 left 或 right")
        if isinstance(mm,bool) or not isinstance(mm,numbers.Integral):
            raise ValueError("横移距离须为整数毫米")
        if guide not in ("auto", "ridge"):
            raise ValueError("横移引导方式无效")
        if rear_mm is not None and (type(rear_mm) is not int or not 0<=rear_mm<=200):
            raise ValueError("车尾突出量须为 0～200 的整数毫米")
        with self._lock:
            if auto_pick and not self._telemetry.jog_auto_pick:
                raise RuntimeError("当前固件未报告 X5 横移自动抓取能力")
            if guide=="ridge" and not self._telemetry.ridge_jog:
                raise RuntimeError("当前固件未报告沿垄居中横移能力")
            snap = self.snapshot()
            if not snap["can_jog"]:
                raise RuntimeError(snap["upper_fault"] or "当前未收到可执行横移的固件能力或待机状态")
            speed_max = self._telemetry.jog_speed_max_mm_s
            if speed_mm_s is not None:
                if speed_max is None:
                    raise RuntimeError("当前固件未报告手动横移调速能力")
                if type(speed_mm_s) is not int or not JOG_SPEED_MIN_MM_S<=speed_mm_s<=speed_max:
                    raise ValueError(f"横移速度须为 {JOG_SPEED_MIN_MM_S}～{speed_max} 的整数毫米/秒")
            low,high = self._telemetry.jog_range
            short_max = min(high,1000)
            right_max = self._telemetry.jog_right_max_mm
            extended_max = 0x7fffffff if self._telemetry.jog_long else right_max
            extended_manual = extended_max is not None and short_max < mm <= extended_max
            limit = extended_max if extended_max is not None else short_max
            fixed_right=direction=="right" and mm==2200 and self._telemetry.jog_right2200
            fixed_left=direction=="left" and guide=="ridge" and mm==2200 and self._telemetry.ridge_bidir
            fast = speed_mm_s is not None and speed_mm_s > JOG_SHORT_SPEED_MM_S
            if rear_mm is not None and not (extended_manual or fast or guide=="ridge"):
                if guide!="ridge" or mm!=2200:
                    raise ValueError("车尾突出量适用于沿垄 2.2 米、长程右移或快速横移")
                if not self._telemetry.train_supported:
                    raise RuntimeError("当前固件不支持设置车尾突出量")
            if not (fixed_right or fixed_left) and not low <= mm <= limit:
                raise ValueError(f"横移距离范围为 {low}～{limit} mm")
            prefix=PICK_JOG if auto_pick else "row220 jog"
            if guide=="ridge":
                prefix+=" ridge"
            extent="" if rear_mm is None else f" rearover {rear_mm}"
            speed="" if speed_mm_s is None else f" speed {speed_mm_s}"
            if auto_pick:
                self._previous_run = (self._telemetry.groups.get("route") or (None, {}))[1].get("run_id")
            return self._dispatch(f"{prefix} {direction} {int(mm)}{extent}{speed}")

    def calibrate_forward(self):
        """One explicit forward 1 m measurement. The operator supplies the ground truth."""
        with self._lock:
            if not self.snapshot()["can_calibrate_forward"]:
                raise RuntimeError("当前未收到一米车头正前直行能力或底盘未待机")
            return self._dispatch("row220 jog forward 1000")

    def calibrate_lateral(self, direction, raw_mm, ground_mm):
        """Write measured lateral displacement ratio (ground / raw) into F407 ROWSCALE flash."""
        if direction not in ("left", "right"):
            raise ValueError("横移比例标定方向须为 left 或 right")
        if (isinstance(raw_mm, bool) or not isinstance(raw_mm, numbers.Integral)
                or isinstance(ground_mm, bool) or not isinstance(ground_mm, numbers.Integral)):
            raise ValueError("轮里程与地面实测须为整数毫米")
        raw_i, ground_i = int(raw_mm), int(ground_mm)
        if not (1 <= raw_i <= 100000 and 1 <= ground_i <= 100000):
            raise ValueError("里程与地面实测须在 1～100000 mm")
        factor = (ground_i * 1000 + raw_i // 2) // raw_i
        if not 250 <= factor <= 2000:
            raise ValueError("实测与轮里程比值应在 0.25～2.00 之间")
        with self._lock:
            snap = self.snapshot()
            if not snap["can_jog"]:
                raise RuntimeError("写入横移标定需要底盘静止待机")
            if not self._telemetry.jog_forward:
                raise RuntimeError("当前固件未报告支持 ROWSCALE 横移标定")
            self._scale_requested = True
            return self._dispatch(f"row220 scale {direction} {raw_i} {ground_i}")

    def stop(self):
        with self._lock:
            self._cancel_upper("已停止上层回读")
            if self._training:
                self._end_trial("operator_stop")
                self._training = None
                self._training_message = "操作员已结束往返训练"
            return self._dispatch(STOP)

    def train(self, rear_mm, *, scored=False, yaw_cdeg=None, adaptive=False, prior=None):
        with self._lock:
            if type(rear_mm) is not int or not 0 <= rear_mm <= 200:
                raise ValueError("请输入已实测的车尾突出量（0～200 mm）")
            if not self._telemetry.train_supported or (not adaptive and not self.snapshot()["can_jog"]):
                raise RuntimeError("往返训练需要支持训练的固件和静止底盘")
            if scored and not self._telemetry.score_five:
                raise RuntimeError("五轮评分训练需要支持 score5 的底盘固件")
            if adaptive and (not scored or not self._telemetry.train_adaptive_mm):
                raise RuntimeError("一键调试需要支持 3 米逐趟限速的底盘固件")
            if yaw_cdeg is not None and (type(yaw_cdeg) is not int or abs(yaw_cdeg)>18000):
                raise ValueError("共同航向须为 ±18000 以内的整数（0.01°）")
            if scored:
                from shuttle_trials import ShuttleTrials
                if adaptive:
                    recent = self._trial.summary() if self._trial else None
                    if recent and recent.get("adaptive") and len(recent.get("reports", [])) == 10:
                        prior = recent
                    trial=ShuttleTrials(rear_mm, adaptive=True, prior=prior,
                                        speed_max_mm_s=self._telemetry.train_adaptive_speed_max_mm_s,
                                        current_ma=3000)
                else:
                    trial=ShuttleTrials(rear_mm)
            reference="" if yaw_cdeg is None else f" yaw {yaw_cdeg}"
            mode=" adaptive" if adaptive else ""
            begin=f"row220 train begin {rear_mm}{reference}{mode}"
            receipt=self.set_torque_current(trial.current_ma) if adaptive else self._dispatch(begin)
            self._trial=trial if scored else None
            self._telemetry.training_heading=None
            route=self._telemetry.groups.get("route",(None,{}))[1]
            self._training=dict(phase="setup_current" if adaptive else "begin", direction="right",
                                previous=route.get("jog_run_id"), legs=0, deadline=self._clock()+(12. if adaptive else 4.),
                                adaptive=adaptive, begin=begin, goal_mm=self._telemetry.train_adaptive_mm if adaptive else 2200)
            self._training_message="正在核对四轮闭环电流" if adaptive else "正在记录本次往返的起步航向"
            return receipt

    def _cancel_training(self, message):
        self._end_trial(message)
        self._training=None
        self._training_message=message
        self._dispatch(STOP)

    def _end_trial(self, result):
        if self._trial and self._trial.result=="training":
            self._trial.result=result
            self._trial_archives.append((self._trial.summary(),None,None))

    def drain_trials(self):
        with self._lock:
            events=list(self._trial_archives)
            self._trial_archives.clear()
            return events

    def _trial_reply(self, line, now):
        """Profile acknowledgements cannot dispatch motion from the serial reader."""
        t=self._training
        if self._trial.trace.feed(line):
            return True
        pose=re.fullmatch(r"ROWPOSE valid=([01]) ready=([01]) yaw_cdeg=(-?\d+) gapdiff_mm=(-?\d+) ref_mm=(-?\d+)",line)
        if pose:
            self._trial.pose=dict(valid=pose[1]=="1",ready=pose[2]=="1",yaw_deg=int(pose[3])/100,
                                  gap_diff_mm=int(pose[4]),reference_mm=int(pose[5]))
            return True
        if line=="ROWTRAIN END" and t["phase"]=="ending":
            if t.get("adaptive"):
                outcome="complete"
                limit=self._trial.target_ms//1000
                if self._trial.ranking.get("target_met"):
                    message=f"五轮调试已结束，左右复测均达到 {limit} 秒和 ±2° 偏航目标"
                else:
                    message=f"五轮调试已结束，逐趟结果已记录。尚未证实左右均能重复达到 {limit} 秒和 ±2° 偏航目标"
            elif self._trial.applied:
                outcome,message="complete","五轮往返已结束，两侧达标参数已回读"
            elif self._trial.ranking.get("complete"):
                outcome,message="target_unconfirmed","五轮往返已结束，两侧均在 8 秒内重复达标的条件尚未满足"
            else:
                outcome,message="insufficient_evidence","五轮往返已结束，有效证据不足以选出两侧最优参数"
            self._end_trial(outcome)
            self._training=None
            self._start_sent=None
            self._training_message=message
            return True
        if not line.startswith("ROWPROFILE "):
            return False
        from shuttle_trials import parse_profile
        profile=parse_profile(line)
        if profile is None:
            self._cancel_training("参数回读无效，训练已结束")
        elif t["phase"]=="profile_read":
            side=t["direction"].upper()
            idx=0 if side=="RIGHT" else 2
            if t.get("adaptive"):
                plan=self._trial.plan_leg(side,profile[idx:idx+2])
                t["candidate"]=plan
                best=(plan["slip_milli"],plan["trim_cdeg_s"])
            else:
                best=self._trial.best_profile(side)
                if best is None:
                    return True
            t["profile"]=profile[:idx]+best+profile[idx+2:]
            t.update(phase="set_profile",deadline=now+5.)
        elif t["phase"]=="profile_ack":
            if profile!=t["profile"]:
                if t.get("adaptive"):
                    t["profile_mismatch"]=True
                    return True
                self._cancel_training("写入参数与实板回读不一致，往返训练已结束")
            elif t["legs"]==10:
                self._trial.applied=list(profile)
                t.update(phase="end",deadline=now+5.)
            else:
                t.update(phase="turn",validated=t["legs"],deadline=now+6.)
        self._wake.set()
        return True

    def _training_tick(self, now):
        t=self._training
        if not t:
            return
        if now >= t["deadline"]:
            reason={"refresh_wheels":"等待新的四轮停稳回报超时",
                    "begin":"未收到 F407 的训练就绪回报",
                    "profile_read":"读取训练参数超时",
                    "profile_ack":"写入参数与实板回读不一致" if t.get("profile_mismatch") else "等待训练参数回读超时"}
            self._cancel_training("往返训练已结束，"+reason.get(t["phase"],"本趟反馈超时"))
            return
        if self._pending or self._writing:
            return
        if t["phase"]=="setup_current":
            torque_at,torque=self._telemetry.groups.get("torque", (None, {}))
            if not torque:
                return
            if self._torque_deadline is not None:
                wheels=torque["wheels"]
                if now-torque_at<.25 or len(wheels)!=4 or not all(
                        w["ma"]==self._trial.current_ma and w["result"] in ("VERIFIED","ALREADY")
                        for w in wheels.values()):
                    return
                self._torque_deadline=None
                self._torque_status(now, state="done", board_verified=True)
                torque_at,torque=self._telemetry.groups["torque"]
            if not torque.get("board_verified") or torque.get("requested_ma")!=self._trial.current_ma:
                self._end_trial("current_unverified")
                self._training=None
                self._training_message="四轮闭环电流未全部回读确认，本批调试未启动"
                return
            t.update(phase="refresh_wheels",wheel_after=torque_at,deadline=now+7.)
            self._training_message="电流已确认，正在刷新四轮停稳回报"
            return
        if t["phase"]=="refresh_wheels":
            snap=self._telemetry.snapshot(now,self._port_open)
            route=snap.get("route") or {}
            arm=snap.get("arm") or {}
            wheel_at=self._telemetry.groups.get("wheel_status", (0., {}))[0]
            if not (snap["connected"] and route.get("fresh") and route.get("state") in REST and
                    arm.get("fresh") and arm.get("phase")=="IDLE" and arm.get("bench")=="OFF" and
                    wheel_at>t["wheel_after"] and _wheels_still(snap.get("wheel_status") or {})):
                return
            self._dispatch(t["begin"])
            t.update(phase="begin",deadline=now+6.,probe_after=now+.55)
            self._training_message="四轮闭环电流已确认，正在记录起步航向"
            return
        if t["phase"] in ("end","set_profile"):
            if t["phase"]=="end":
                self._dispatch("row220 train end")
                t["phase"]="ending"
            else:
                self._dispatch("row220 train profile "+" ".join(map(str,t["profile"])))
                t["phase"]="profile_ack"
                t["probe_after"]=now+.55
                t["profile_mismatch"]=False
            t["deadline"]=now+5.
            return
        if t["phase"]!="turn":
            return
        snap=self._telemetry.snapshot(now,self._port_open)
        route=snap.get("route") or {}
        wheels=snap.get("can1") or {}
        arm=snap.get("arm") or {}
        if t["legs"] and (route.get("jog_run_id")!=t["previous"] or
                          route.get("state")!="DONE" or route.get("reason")!="END"):
            self._cancel_training("上趟终点状态已改变，往返训练已结束")
            return
        if t.get("adaptive"):
            wheel_group="wheel_status"
            still=_wheels_still(snap.get(wheel_group) or {})
        else:
            wheel_group="can1"
            still=wheels.get("fresh") and wheels.get("valid") and wheels.get("velocity_mm_s")==[0,0]
        if not (snap["connected"] and route.get("fresh") and route.get("state") in REST and still
                and arm.get("fresh") and arm.get("phase")=="IDLE" and not arm.get("job")):
            return
        if t["legs"] and self._telemetry.groups[wheel_group][0]<=t["finished_at"]:
            return
        if t["legs"]==10:
            right=self._trial.best_profile("RIGHT",True) if self._trial and not t.get("adaptive") else None
            left=self._trial.best_profile("LEFT",True) if self._trial and not t.get("adaptive") else None
            if right and left:
                t.update(phase="set_profile",profile=right+left)
            else:
                t["phase"]="end"
            self._wake.set()
            return
        exploring = t.get("adaptive") or (self._trial and t["legs"] in (8,9) and
                                           self._trial.best_profile(t["direction"].upper()))
        if exploring and t.get("validated")!=t["legs"]:
            self._dispatch("row220 train profile")
            t.update(phase="profile_read", deadline=now+5.,probe_after=now+.55)
            return
        candidate=t.get("candidate") if t.get("adaptive") else None
        speed=f" speed {candidate['speed_mm_s']}" if candidate else ""
        self._dispatch(f"row220 train {t['direction']} {t['goal_mm']}"+speed)
        t.update(phase="sent", deadline=now+4.)
        self._training_message=(f"第 {t['legs']//2+1}/5 轮 · "+("右移" if t["direction"]=="right" else "左移")
                                +(f" · 限速 {candidate['speed_mm_s']} mm/s" if candidate else ""))

    def _training_probe(self, now):
        t=self._training
        if not t or not t.get("adaptive") or now<t.get("probe_after",0.):
            return None
        phase=t["phase"]
        if phase in ("refresh_wheels","turn"):
            probes=("row220 can","x5status","row220 status")
            step=t.get("wheel_probe",0)
            t["wheel_probe"]=step+1
            return probes[step%len(probes)]
        if phase in ("begin","profile_read","profile_ack"):
            t["probe_after"]=now+.72
            if phase=="begin":
                t["ready_probe"]=True
                return "row220 train status"
            return "row220 train profile"
        return None

    def _training_route(self, r, now):
        t=self._training
        if not t or t["phase"] not in ("sent","run"):
            return
        ident=r.get("jog_run_id")
        if ident is None or ident==t["previous"]:
            return
        if r.get("goal_mm")!=t["goal_mm"] or r.get("direction")!=t["direction"].upper():
            self._cancel_training("任务编号或方向不符，往返训练已停止")
        elif t["phase"]=="sent" and r["state"]=="RUN":
            t.update(phase="run", run=ident,deadline=now+5.)
        elif t["phase"]=="run" and ident==t["run"] and r["state"]=="RUN":
            t["deadline"]=now+5.
        elif t["phase"]=="run" and ident==t["run"] and r["state"]=="DONE" and r.get("reason")=="END":
            if self._trial:
                capture,report=self._trial.complete_leg(r,planned=t.get("candidate"))
                self._trial_archives.append((self._trial.summary(),capture,report))
            t.update(phase="turn", previous=ident, legs=t["legs"]+1,finished_at=now,
                     direction="left" if t["direction"]=="right" else "right",deadline=now+6.)
        elif r["state"] in ("STOPPED","DONE"):
            if self._trial and t.get("run")==ident:
                capture,report=self._trial.complete_leg(r,planned=t.get("candidate"))
                self._trial_archives.append((self._trial.summary(),capture,report))
            self._cancel_training("往返训练结束，底盘回报 "+r.get("reason",""))

    def drain_arm_steps(self):
        with self._lock:
            result=list(self._arm_records)
            self._arm_records.clear()
            return result

    def _record_live_load(self, sample, now):
        if self._live_load_run != sample["run_id"]:
            self._live_load.clear()
            self._live_load_run = sample["run_id"]
        wid = str(sample["wheel_id"])
        entry = self._live_load.setdefault(
            wid,
            dict(
                wheel_id=sample["wheel_id"],
                phase_mA=None,
                peak_mA=0,
                bus_mV=None,
                min_mV=None,
                s_mm=0,
                updated_at=now,
                run_id=sample["run_id"],
            ),
        )
        entry["updated_at"] = now
        entry["s_mm"] = sample["s_mm"]
        if "phase_mA" in sample:
            ma = int(sample["phase_mA"])
            entry["phase_mA"] = ma
            if ma > entry["peak_mA"]:
                entry["peak_mA"] = ma
        if "bus_mV" in sample:
            mv = int(sample["bus_mV"])
            entry["bus_mV"] = mv
            if entry["min_mV"] is None or mv < entry["min_mV"]:
                entry["min_mV"] = mv

    def drain_jog_load(self):
        with self._lock:
            samples=list(self._load_samples)
            self._load_samples.clear()
            return samples

    def _line(self, line):
        now = self._clock()
        with self._lock:
            if self._capture_event and line.startswith(MOTION_REFUSALS):
                self._capture_refusal = (now, line)
                self._capture_event('end', reason='board_refused', detail=line)
            if line.startswith("ROWTORQUE "):
                self._torque_line(line, now)
                return
            if line.startswith("ROWUPPER "):
                self._upper_reply(line)
                return
            if self._training and self._trial and self._trial_reply(line,now):
                return
            if self._training and line=="ROWTRAIN END" and self._training["phase"]=="ending":
                self._training=None
                self._start_sent=None
                self._training_message="五轮往返已结束"
                return
            if line.startswith("JOGLOAD "):
                sample=_jog_load_sample(line)
                if sample:
                    self._load_samples.append(sample)
                    self._record_live_load(sample, now)
                return
            if line.startswith(("ARMSTEP ", "ARMEND ")):
                from field_control_learning import parse_record
                record=parse_record(line)
                if record is not None:
                    self._arm_records.append(record)
                    key="arm_end" if record["kind"]=="end" else "arm_step"
                    self._telemetry._set(key,now,**record)
                return
            prev_uptime = self._telemetry.uptime
            if self._training and line=="ROWTRAIN READY" and self._training["phase"]=="begin":
                self._start_sent=None
                self._training.update(phase="turn", deadline=now+5.)
                self._wake.set()
                return
            if self._training and line.startswith(("ROWTRAIN REFUSED","ROWJOG REFUSED","ROWTRAIN END")):
                reason=line.partition("REFUSED ")[2]
                detail={"measured rearover required":"需要填写实测车尾突出量",
                        "paired ridge clearance":"前、后激光暂未同时确认垄间净距",
                        "departure heading":"车头已偏离本次起步航向",
                        "require idle, stationary wheels and fresh IMU":"等待底盘待机、四轮静止和新的航向反馈"}.get(reason,reason)
                message="往返训练已结束"+("，"+detail if detail else "")
                if self._training["phase"]=="begin" or line=="ROWTRAIN END":
                    self._end_trial(message)
                    self._training=None
                    self._training_message=message
                    self._start_sent=None
                else:
                    self._cancel_training(message)
                return
            prev_route = self._telemetry.groups.get("route")
            prev_scale = (self._telemetry.groups.get("scale") or (None, {}))[1]
            parsed = self._telemetry.read(line, now)
            if line.startswith("ROWSCALE REFUSED"):
                self._scale_requested = False
                self._action = f"F407 拒绝写入横移标定 ({line.partition('REFUSED ')[2]})"
                return
            if parsed and line.startswith("ROWSCALE "):
                sc = (self._telemetry.groups.get("scale") or (None, {}))[1]
                changed = bool(prev_scale) and (
                    sc.get("left_milli") != prev_scale.get("left_milli")
                    or sc.get("right_milli") != prev_scale.get("right_milli")
                )
                if self._scale_requested or changed:
                    self._scale_requested = False
                    self._action = f"ROWSCALE 已更新: 左 {sc.get('left_milli')}‰ / 右 {sc.get('right_milli')}‰"
            if (parsed and self._training and self._training["phase"]=="begin" and
                    self._training.get("ready_probe") and line.startswith("ROWTRAIN active=1 next=RIGHT ")):
                self._start_sent=None
                self._training.update(phase="turn", deadline=now+5.)
                self._wake.set()
                return
            if parsed and line.startswith("ROWPOWER ") and line in ("ROWPOWER BUSY","ROWPOWER CANCEL ACTIVE","ROWPOWER DONE"):
                self._power_deadline=None
            if parsed and self._telemetry.uptime is not None and prev_uptime is not None and self._telemetry.uptime<prev_uptime:
                if self._capture_event:
                    self._capture_event('end', reason='board_reset')
                self._connection_epoch += 1
                if self._training:
                    self._end_trial("board_reset")
                    self._training_message="底盘已重启，往返训练已结束"
                self._training=None
                self._cancel_dispatch("F407 已重启，本次指令未发送")
                self._cancel_upper("F407 已重启")
                self._start_sent = self._stop_sent = None
                self._power_queued = self._power_deadline = None
                if self._torque_deadline is not None:
                    self._torque_status(now, state="disconnected")
                    self._torque_deadline = None
                self._action = "检测到 F407 重启，等待新的巡采状态"
                return
            if line.startswith(("ROWREMOTE REFUSED", "ROW220 REFUSED", "ROWJOG REFUSED", "ROWTRAIN REFUSED",
                                "ROW220 KEY FIRST FEEDBACK TIMEOUT",
                                "ROW220 KEY FIRST FEEDBACK CANCELLED", "ROW220 KEY CANCEL FIRST FEEDBACK")):
                if self._start_sent is not None:
                    self._start_sent = None
                    if line in ("ROWJOG REFUSED firmware sync", "ROWTRAIN REFUSED firmware sync"):
                        self._action = "底层四轮 X 固件参数尚未同步完成，请等待或点击切换同步"
                    else:
                        self._action = line
                return
            if line == "ROWREMOTE ALREADY ACTIVE":
                self._action = "F407 已有任务在运行"
                return
            if line == "ROWREMOTE STARTED" and self._start_sent is not None:
                self._action = "F407 已接受启动，等待本趟编号"
                return
            route = self._telemetry.groups.get("route")
            if not parsed or route is None or route is prev_route:
                return
            if self._capture_event:
                self._capture_event('route', route=route[1])
            state, run = route[1]["state"], route[1]["run_id"]
            current = route[1]
            patrol_command = self._motion_command==START or (self._motion_command or '').startswith(PICK_JOG+' ')
            self._training_route(current,now)
            if current.get("kind")=="jog" and state in ("DONE","STOPPED"):
                previous = prev_route[1] if prev_route else {}
                if previous.get("state") in ("RUN","STOPPING"):
                    self._priority_poll = "x5status"
                    self._wake.set()
                # A repeated report from the last jog must not acknowledge a new click.
                changed = any(current.get(k)!=previous.get(k)
                              for k in ("kind","state","jog_run_id","direction","reason"))
                if changed or self._stop_sent is not None:
                    direction = {"LEFT":"左移","RIGHT":"右移","FORWARD":"前进"}[current["direction"]]
                    reason = {"UART":"操作员停车","KEY STOP":"按键停车","CAN":"底盘驱动故障",
                              "IMU":"航向反馈异常","ODOM":"里程反馈异常","DIRECTION":"里程方向相反",
                              "YAW LIMIT":"航向超限","YAW RECOVERY":"行进纠偏未恢复",
                              "ALIGN YAW LIMIT":"对正时航向超限","RIDGE CLEARANCE":"垄边净距不足",
                              "TIMEOUT":"运行超时","OVERSHOOT":"越过目标",
                              "NO PROGRESS":"横移持续无进展",
                              "SIDE OBSTACLE":"行进方向激光障碍物",
                              "WHEEL STALL":"轮电机疑似堵转"}.get(current["reason"],current["reason"])
                    result = "已完成" if state=="DONE" else f"已停止（{reason}）"
                    self._action = f"{direction}{result}，轮里程 {current['s_mm']} / {current['goal_mm']} mm"
                    if self._stop_sent is not None or not patrol_command:
                        self._start_sent = None
                    self._stop_sent = None
                    return
            if self._stop_sent is not None:
                if state=="STOPPING":
                    self._action = "F407 正在停车"
                elif state in REST:
                    self._stop_sent = self._start_sent = None
                    self._action = "已收到 F407 待机状态" if state=="READY" else "F407 已结束本次运行"
                return
            if self._start_sent is not None:
                if not patrol_command and route[1].get("kind")=="jog" and state=="RUN":
                    self._start_sent = None
                    self._action = "F407 已开始正前直行" if route[1]["direction"]=="FORWARD" else "F407 已开始横移"
                elif patrol_command and run and run!=self._previous_run:
                    self._start_sent = None
                    self._action = f"F407 本趟编号 {run}"
                elif state in REST and now-self._start_sent>FRESH_S:
                    self._start_sent = None
                    self._action = "尚未确认启动，已收到新待机状态"

    def _read_loop(self, conn, closed):
        buf = bytearray()
        try:
            while not closed.is_set() and not self._exit.is_set():
                buf.extend(conn.read(min(4096,max(1,conn.in_waiting))))
                while b"\n" in buf:
                    i=buf.index(10)
                    packet=bytes(buf[:i]).rstrip(b"\r")
                    del buf[:i+1]
                    if packet.isascii() and len(packet)<=600:
                        with self._lock:
                            if closed.is_set() or self._exit.is_set():
                                return
                            self._line(packet.decode("ascii"))
                if len(buf)>4096:
                    buf.clear()
        except (OSError, ValueError, RuntimeError) as exc:
            with self._lock:
                if not closed.is_set() and not self._exit.is_set():
                    self._error=str(exc)
                    self._exit.set()
                    self._wake.set()

    def _worker(self):
        conn = reader = None
        closed = threading.Event()
        try:
            if self._auto_discover:
                try:
                    ports = chassis_ports()
                except Exception:
                    ports = []
                if len(ports) == 1 or (len(ports) > 1 and self.port not in ports):
                    with self._lock:
                        self.port = ports[0]
            conn = self._open(self.port)
            with self._lock:
                self._port_open = True
            reader=threading.Thread(target=self._read_loop,args=(conn,closed),name="wireless-f407-rx",daemon=True)
            reader.start()
            poll = 0
            next_poll = 0
            while not self._exit.is_set():
                with self._lock:
                    self._wake.clear()
                    if self._exit.is_set():
                        break
                    now = self._clock()
                    self._training_tick(now)
                    if self._power_deadline is not None and now>=self._power_deadline:
                        self._power_deadline=None
                        self._telemetry.power_state(now,"timeout")
                    if self._torque_deadline is not None and now>=self._torque_deadline:
                        self._torque_deadline=None
                        self._torque_status(now, state="timeout")
                        self._action="闭环电流设置回读超时"
                    command = self._pending
                    if self._pending_until is not None and now>=self._pending_until:
                        self._action="动作未能及时写入，已取消"
                        self._cancel_dispatch(self._action)
                        command=None
                    receipt=self._pending_receipt
                    if command is not None:
                        self._pending=self._pending_until=self._pending_receipt=None
                        if command.startswith(TORQUE):
                            self._torque_deadline=now+8.
                            self._telemetry._set("torque",now,state="awaiting",
                                                 requested_ma=int(command[len(TORQUE):]),wheels={})
                        elif command.startswith(("row220 scale ", "row220 fw ")):
                            pass
                        elif command!=STOP:
                            self._start_sent = now
                            self._motion_command = command
                    elif self._upper_command is not None:
                        command=self._upper_command
                        self._upper_command=None
                    elif self._power_queued is not None:
                        queued=self._power_queued
                        self._power_queued=None
                        if now-queued<=1 and self.snapshot()["can_read_power"]:
                            command=POWER
                            self._power_deadline=now+8.
                            self._telemetry.power_state(now,"awaiting")
                        else:
                            self._telemetry.power_state(now,"cancelled")
                    elif self._priority_poll is not None:
                        command = self._priority_poll
                        self._priority_poll = None
                    elif now>=next_poll:
                        command=self._training_probe(now)
                        if command is None:
                            if self._stop_sent is not None and now - self._stop_sent < 5.0:
                                command = "row220 status"
                            else:
                                command = self.POLL[poll % len(self.POLL)]
                                poll += 1
                        if command=="row220 remote" and self._telemetry.remote:
                            command = "row220 lasers"
                        if command=="status" and self._training:
                            command = "row220 train status"
                        if command=="tofdiag" and self._training and self._trial:
                            command = "row220 train pose"
                        if command=="row220 scale" and not self._telemetry.jog_forward:
                            command = "row220 status"
                        elif command=="row220 scale" and self._training:
                            command = "row220 learn"
                    self._writing,self._writing_receipt=command,receipt
                    capture_start = bool(self._capture_event and receipt is not None and
                                         (command==START or command.startswith(MOTION_PREFIXES)))
                    previous_route = self._telemetry.groups.get('route') if capture_start else None
                if command is None:
                    self._wake.wait(max(0.,next_poll-self._clock()))
                    continue
                # This is the only writer. An in-flight frame must finish before
                # STOP can follow it. Telemetry reads use their own thread.
                payload=(command+"\r\n").encode("ascii")
                if conn.write(payload)!=len(payload):
                    raise OSError("无线串口未写完整，指令是否送达未知")
                with self._lock:
                    self._writing=self._writing_receipt=None
                    if receipt is not None:
                        if capture_start:
                            self._capture_event('start', command=command,
                                                previous_route=previous_route[1] if previous_route else {})
                            route = self._telemetry.groups.get('route')
                            if route is not None and route is not previous_route:
                                self._capture_event('route', route=route[1])
                            refusal = self._capture_refusal
                            if refusal and refusal[0] >= now:
                                self._capture_event('end', reason='board_refused', detail=refusal[1])
                        elif self._capture_event and command==STOP:
                            self._capture_event('stop', command=command)
                        if command==STOP:
                            self._stop_sent=self._clock()
                            self._start_sent=None
                        message=("停车指令已写入无线串口" if command==STOP else
                                 "巡采启动指令已写入无线串口" if command==START else
                                 "闭环电流设置已发送，等待四轮回读" if command.startswith(TORQUE) else
                                 "切 X 固件与写参指令已发送，等待 F407 执行" if command.startswith("row220 fw ") else
                                 "横移比例标定已发送，等待 F407 回读" if command.startswith("row220 scale ") else
                                 "往返训练请求已写入无线串口" if command.startswith("row220 train begin") else "位移指令已写入无线串口")
                        receipt.set_result(message)
                        if self._pending!=STOP and (command==STOP or self._start_sent is not None or command.startswith(("row220 scale ", "row220 fw "))):
                            self._action=message
                    stop_waiting = self._stop_sent is not None
                # Request the board state straight after writing stop. The next
                # operator click always takes priority over this read-only query.
                if command==STOP:
                    poll=self.POLL.index("row220 status")
                    next_poll=0
                elif command=="x5status":
                    next_poll=self._clock()+.14
                elif command=="row220 status" and stop_waiting:
                    next_poll=self._clock()+.20
                else:
                    next_poll=self._clock()+.34
        except (ImportError, OSError, ValueError, RuntimeError) as exc:
            with self._lock:
                self._error = str(exc)
                if self._start_sent is not None or self._stop_sent is not None:
                    self._action = "串口中断，动作结果未知"
        finally:
            with self._lock:
                if self._capture_event:
                    self._capture_event('end', reason='uart_disconnected')
                closed.set()
                self._exit.set()
                self._port_open = False
                if self._training:
                    self._end_trial("disconnected")
                    self._training_message="无线串口中断，后续往返已取消"
                self._training=None
                self._cancel_dispatch("无线串口中断，指令未写入")
                self._cancel_upper("无线串口中断")
                if self._writing_receipt is not None:
                    self._writing_receipt.set_exception(RuntimeError("串口写入中断，指令是否送达未知"))
                self._writing=self._writing_receipt=None
                self._start_sent = self._stop_sent = None
                if self._power_queued is not None or self._power_deadline is not None:
                    self._telemetry.power_state(self._clock(),"disconnected")
                self._power_queued=self._power_deadline=None
                if self._torque_deadline is not None:
                    self._torque_status(self._clock(), state="disconnected")
                self._torque_deadline=None
            if conn is not None:
                conn.close()
                if reader is not None:
                    reader.join(.4)

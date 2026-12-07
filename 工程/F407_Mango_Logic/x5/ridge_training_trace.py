"""Run-scoped F407 ridge training observations. Timestamps are milliseconds on the board."""
from collections import OrderedDict
from pathlib import Path
import re

from field_learning import save


_UINT32 = 0xFFFFFFFF
_FRONT_GAP = 0x08
_REAR_GAP = 0x10
_PAIRED = 0x02
_MAX_LASER_AGE_MS = 180
_CANDIDATE = re.compile(
    r"ROWCAND run=(\d{1,10}) dir=(LEFT|RIGHT) slip_milli=(-?\d{1,3}) trim100=(-?\d{1,3})"
    r"(?: speed_mm_s=(\d{2,3}))?",re.ASCII)
_TRACE = re.compile(
    r"ROWTRACE run=(\d{1,10}) ms=(\d{1,10}) s=(-?\d{1,5}) yaw100=(-?\d{1,5}) peak100=(\d{1,5}) "
    r"gap=(-?\d{1,5})/(-?\d{1,5}) age=(-?\d{1,10})/(-?\d{1,10}) "
    r"cmd=(-?\d{1,5}) vel=(-?\d{1,5}) valid=(\d{1,2})",re.ASCII)

def _valid_sensor_flags(bits, front_age, rear_age):
    if not (0 <= bits <= 0x1F and -1 <= min(front_age,rear_age) <= max(front_age,rear_age) <= _UINT32):
        return False
    for flag, age in ((_FRONT_GAP,front_age),(_REAR_GAP,rear_age)):
        if bits & (_PAIRED | flag) and not (bits & 1 and 0 <= age <= _MAX_LASER_AGE_MS):
            return False
    return not bits & _PAIRED or abs(front_age-rear_age) <= 100

def decode_endmeta(text):
    """Validate the frozen final sensor frame embedded in a retrievable ROWJOG result."""
    if not re.fullmatch(r"-?[0-9]{1,10}(?:/-?[0-9]{1,10}){12}(?:/[0-9]{2,3})?",text):
        return None
    slip,trim,stop_ms,trip,trip_peak,yaw,peak,front,rear,af,ar,vel,bits,*speed=map(int,text.split("/"))
    if not (abs(slip)<=300 and abs(trim)<=300 and 0<=stop_ms<=_UINT32 and
            0<=trip_peak<=peak<=18000 and (trip==32767 or abs(trip)<=trip_peak) and
            abs(yaw)<=18000 and (not bits&1 or abs(yaw)<=peak) and _valid_sensor_flags(bits,af,ar) and
            (not speed or 80<=speed[0]<=550)):
        return None
    return dict(slip_milli=slip,trim_cdeg_s=trim,stop_ms=stop_ms,
                stop_yaw_deg=None if trip==32767 else trip/100,stop_peak_deg=trip_peak/100,
                yaw_deg=yaw/100 if bits&1 else None,yaw_peak_deg=peak/100,
                front_gap_mm=front if bits & (_PAIRED | _FRONT_GAP) else None,
                rear_gap_mm=rear if bits & (_PAIRED | _REAR_GAP) else None,
                front_age_ms=af if af>=0 else None,rear_age_ms=ar if ar>=0 else None,
                cmd_mm_s=0,speed_mm_s=vel if bits&4 else None,valid_mask=bits,
                **({"profile_speed_mm_s":speed[0]} if speed else {}))


class TraceCollector:
    """Use from the serial receiver's lock. Retains one complete ten-leg experiment in memory."""

    def __init__(self, source="hardware"):
        if source not in ("hardware","simulation"):
            raise ValueError("训练数据来源须为 hardware 或 simulation")
        self.source = source
        self._runs = OrderedDict()

    def _run(self, ident):
        if ident not in self._runs:
            if len(self._runs)>=12:
                self._runs.popitem(last=False)
            self._runs[ident] = dict(samples={}, candidate=None, candidate_conflict=False)
        return self._runs[ident]

    @staticmethod
    def _candidate(run,candidate):
        if run["candidate"] is not None and run["candidate"]!=candidate:
            run["candidate_conflict"] = True
        run["candidate"] = candidate

    def feed(self, line):
        """Consume complete telemetry lines; malformed and non-training replies have no effect."""
        if line.startswith("ROWCAND "):
            match = _CANDIDATE.fullmatch(line)
            if not match:
                return False
            ident, slip, trim = int(match[1]), int(match[3]), int(match[4])
            speed = int(match[5]) if match[5] else None
            if not (0<ident<=_UINT32 and abs(slip)<=300 and abs(trim)<=300 and
                    (speed is None or 80<=speed<=550)):
                return False
            run = self._run(ident)
            candidate = dict(direction=match[2], slip_milli=slip, trim_cdeg_s=trim)
            if speed is not None:
                candidate["speed_mm_s"] = speed
            self._candidate(run,candidate)
            return True

        match = _TRACE.fullmatch(line)
        if not match:
            return False
        ident, ms, s, yaw, peak, front, rear, age_f, age_r, cmd, vel, valid = map(int,match.groups())
        if not (0<ident<=_UINT32 and ms<=_UINT32 and abs(yaw)<=18000 and peak<=18000):
            return False
        if not _valid_sensor_flags(valid,age_f,age_r):
            return False
        samples = self._run(ident)["samples"]
        if ms not in samples:
            # A real leg times out after 90 seconds. Keep head and tail complete at 10 Hz.
            if len(samples)>=2048:
                return False
            samples[ms] = dict(run_id=ident,board_ms=ms,s_mm=s,yaw_deg=yaw/100 if valid&1 else None,
                               yaw_peak_deg=peak/100,front_gap_mm=front if valid & (_PAIRED | _FRONT_GAP) else None,
                               rear_gap_mm=rear if valid & (_PAIRED | _REAR_GAP) else None,
                               front_age_ms=age_f if age_f>=0 else None,rear_age_ms=age_r if age_r>=0 else None,
                               cmd_mm_s=cmd,speed_mm_s=vel if valid&4 else None,valid_mask=valid)
        return True

    def restore_terminal(self, route):
        meta=route.get("train_endmeta")
        if not meta or route.get("state") not in ("STOPPED","DONE"):
            return
        run_id, start, end=route.get("jog_run_id"),route.get("start_board_ms"),route.get("end_board_ms")
        if any(type(v) is not int or not 0<=v<=_UINT32 for v in (run_id,start,end)) or not run_id:
            return
        length=(end-start)&_UINT32
        if length>=0x80000000 or (meta["stop_ms"]-start)&_UINT32>length:
            return
        run=self._run(run_id)
        candidate = dict(direction=route["direction"],slip_milli=meta["slip_milli"],trim_cdeg_s=meta["trim_cdeg_s"])
        if "profile_speed_mm_s" in meta:
            candidate["speed_mm_s"] = meta["profile_speed_mm_s"]
        self._candidate(run,candidate)
        run["stop_observation"]=dict(board_ms=meta["stop_ms"],yaw_deg=meta["stop_yaw_deg"],yaw_peak_deg=meta["stop_peak_deg"])
        sample={k:meta[k] for k in ("yaw_deg","yaw_peak_deg","front_gap_mm","rear_gap_mm","front_age_ms",
                                    "rear_age_ms","cmd_mm_s","speed_mm_s","valid_mask")}
        run["samples"][end]=dict(sample,run_id=run_id,board_ms=end,s_mm=route["s_mm"])

    def capture(self, run_id, start_ms, duration_ms=None):
        """Create a detached snapshot; exclude prelaunch packets even across clock rollover."""
        run = self._runs.get(run_id,{})
        candidate = None if run.get("candidate_conflict") else run.get("candidate")
        rows = []
        if type(start_ms) is int and 0<=start_ms<=_UINT32:
            for sample in run.get("samples",{}).values():
                elapsed = (sample["board_ms"]-start_ms)&_UINT32
                if elapsed<0x80000000 and (duration_ms is None or elapsed<=duration_ms):
                    rows.append(dict(sample,t_ms=elapsed))
        rows.sort(key=lambda r:r["t_ms"])
        return dict(run_id=run_id,start_ms=start_ms,duration_ms=duration_ms,
                    candidate=dict(candidate) if candidate else None,
                    stop_observation=dict(run["stop_observation"]) if "stop_observation" in run else None,
                    source=self.source,protocol="F407 ROWTRACE/ROWCAND",samples=rows)


def archive_leg(root, session_id, capture, score=None):
    """Persist post-leg observations and optional evaluation under the workbench data directory."""
    if not re.fullmatch(r"[a-zA-Z0-9_-]{1,80}",str(session_id),re.ASCII):
        raise ValueError("无效的训练会话编号")
    run = capture["run_id"]
    if type(run) is not int or not 0<run<=_UINT32:
        raise ValueError("无效的 F407 趟号")
    path = Path(root)/"ridge_training"/str(session_id)/f"{run}.json"
    save(path,dict(schema=1,session_id=str(session_id),capture=capture,score=score))
    return path

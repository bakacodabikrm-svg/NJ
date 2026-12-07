"""Score one traverse from timestamped F407 observations."""
import math
from statistics import mean

from field_drive_rl import finite


GOAL_MM = 2200
ADAPTIVE_GOAL_MM = 3000
TARGET_MS = 8000
ADAPTIVE_TARGET_MS = 10000
ADAPTIVE_YAW_TARGET_DEG = 2.0
TRACE_GAP_MS = 350        # Three missed frames on the nominal 10 Hz trace.
WEIGHTS = {"time":25, "yaw":25, "ridge":25, "smooth":15, "continuity":10}


def training_target_ms(goal_mm):
    if goal_mm == ADAPTIVE_GOAL_MM:
        return ADAPTIVE_TARGET_MS
    if goal_mm == GOAL_MM:
        return TARGET_MS
    raise ValueError("training goal must be 2200 or 3000 mm")


def _time_points(duration_ms, target_ms):
    return round(WEIGHTS["time"]/(1+(duration_ms/target_ms)**2),3)


def _adaptive_overtime(goal_mm, duration_ms, target_ms):
    return (goal_mm==ADAPTIVE_GOAL_MM and target_ms==ADAPTIVE_TARGET_MS and
            finite(duration_ms) and duration_ms>target_ms)


def _within_adaptive_yaw(peak_deg):
    return 0<=peak_deg<=ADAPTIVE_YAW_TARGET_DEG if finite(peak_deg) else None


def _yaw_evaluation(goal_mm, peak_deg):
    if goal_mm!=ADAPTIVE_GOAL_MM:
        return {}
    return dict(yaw_target_deg=ADAPTIVE_YAW_TARGET_DEG,
                within_yaw_target=_within_adaptive_yaw(peak_deg))


def _clearance_mm(row, side, overhang, valid_bit):
    age = row.get(side+"_age_ms")
    if not finite(age) or not 0 <= age <= 180:
        return None
    # Original ROWTRACE uses bit 1 for a valid pair and sends two zero
    # placeholders on a miss. A per-face bit can independently certify a hit.
    bits = row.get("valid_mask")
    if "valid_mask" in row and (type(bits) is not int or not 0 <= bits <= 31 or
                                not bits & 1 or not bits & (2 | valid_bit)):
        return None
    if not row.get(side+"_valid",True):
        return None
    if side+"_gap_mm" in row:
        gap = row[side+"_gap_mm"]
        return gap if finite(gap) else None
    raw = row.get(side+"_mm")
    yaw = row.get("yaw_deg")
    if not (finite(raw) and raw > 0 and finite(overhang) and overhang >= 0 and finite(yaw)):
        return None
    angle = math.radians(yaw)
    corner = 140*abs(math.sin(angle))  # Half of the configured 280 mm chassis width.
    return (raw-overhang)*math.cos(angle)-corner


def score_leg(samples, *, run_id, direction, duration_ms, final_mm, reason, params, goal_mm=GOAL_MM,
              source="vehicle", rear_overhang_mm=None, front_overhang_mm=10, contact_observed=False,
              profile_matches=None):
    """Use one board run with t_ms relative to RUN and positive speed along this leg.

    Caller retains the start-of-leg params and supplies END only for a confirmed DONE.
    Set contact_observed for a witnessed collision even when optical estimates stayed positive.
    Ground travel cannot be inferred from identical wheel motion if all wheels slip.
    """
    direction = str(direction).upper()
    target_ms = training_target_ms(goal_mm)
    # Planned take-off and braking do not count against cruise smoothness.
    cruise_start,cruise_end = (.25*goal_mm,.65*goal_mm)
    excluded = []
    if direction not in ("RIGHT","LEFT") or not run_id:
        excluded.append("invalid_run")
    if not finite(duration_ms) or duration_ms <= 0:
        excluded.append("missing_elapsed")
    if _adaptive_overtime(goal_mm,duration_ms,target_ms):
        excluded.append("overtime")
    if reason != "END" or not finite(final_mm) or abs(final_mm-goal_mm) > 6:
        excluded.append("incomplete_traverse")
    if not params:
        excluded.append("missing_start_parameters")
    if profile_matches is False:
        excluded.append("unverified_training_profile")
    unique = {}
    for row in samples:
        t = row.get("t_ms")
        if row.get("run_id") == run_id and finite(t) and finite(duration_ms) and 0 <= t <= duration_ms:
            unique.setdefault(t,row)
            contact_observed = contact_observed or row.get("contact_observed") is True
    if contact_observed:
        excluded.append("observed_ridge_contact")
    trace = []
    previous_exposure = None
    peak_yaw = min_gap = max_diff = None
    for t,row in sorted(unique.items()):
        yaw,v,s = (row.get(k) for k in ("yaw_deg","speed_mm_s","s_mm"))
        raw_peak=row.get("yaw_peak_deg")
        if finite(raw_peak) and raw_peak>=0:
            peak_yaw=max(peak_yaw or 0,raw_peak)
        if finite(yaw):
            peak_yaw = max(peak_yaw or 0,abs(yaw))
        front = _clearance_mm(row,"front",front_overhang_mm,8)
        rear = _clearance_mm(row,"rear",rear_overhang_mm,16)
        for gap in (front,rear):
            if gap is not None:
                min_gap = gap if min_gap is None else min(min_gap,gap)
        difference = None
        if (front is not None and rear is not None and row.get("valid_mask",2) & 2 and
                abs(row["front_age_ms"]-row["rear_age_ms"]) <= 100):
            exposure = (t-row["front_age_ms"], t-row["rear_age_ms"])
            # Count independent pairs. Repeated lasers queried with advancing
            # frame ages must not fabricate a measured centre or clearance.
            if previous_exposure is None or all(a>b for a,b in zip(exposure,previous_exposure)):
                previous_exposure = exposure
                difference = front-rear
                max_diff = max(max_diff or 0,abs(difference))
        trace.append((t,yaw,v,s,difference))

    def coverage(duration):
        return round(duration/duration_ms,4) if finite(duration_ms) and duration_ms > 0 else 0.

    motion_ms = laser_ms = mid_ms = squared_yaw = squared_gap = 0.
    squared_accel = loss = crawl_ms = 0.
    # Keep the last *independent* optical observation across one repeated
    # 10 Hz frame. Larger gaps never contribute to the RMS or coverage.
    last_optical = None
    for t,yaw,v,s,diff in trace:
        if diff is not None:
            if last_optical is not None:
                pt,pd = last_optical
                dt = t-pt
                if dt<=TRACE_GAP_MS:
                    squared_gap += dt*(diff*diff+pd*pd)/2
                    laser_ms += dt
            last_optical = (t,diff)
    for (pt,py,pv,ps,_),(t,y,v,s,_) in zip(trace,trace[1:]):
        dt = t-pt
        if dt > TRACE_GAP_MS or not all(finite(n) for n in (py,pv,ps,y,v,s)):
            continue
        motion_ms += dt
        squared_yaw += dt*(py*py+y*y)/2
        if not all(cruise_start <= x <= cruise_end for x in (s,ps)):
            continue
        mid_ms += dt
        squared_accel += dt*((v-pv)*1000/dt)**2
        loss += max(0.,pv-v)  # Cumulative loss penalises repeated brake/reaccelerate cycles.
        crawl_ms += dt*(int(pv<30)+int(v<30))/2
    endpoints = bool(trace and trace[0][0]<=TRACE_GAP_MS and duration_ms-trace[-1][0]<=TRACE_GAP_MS)
    mid_positions = [r[3] for r in trace if finite(r[3]) and cruise_start<=r[3]<=cruise_end and finite(r[2])]
    mid_span = max(mid_positions)-min(mid_positions) if mid_positions else 0.
    if not endpoints or coverage(motion_ms)<.80:
        excluded.append("incomplete_motion_trace")
    if coverage(laser_ms)<.80:
        excluded.append("incomplete_laser_pairs")
    if mid_span<.65*(cruise_end-cruise_start) or mid_ms<400:
        excluded.append("incomplete_cruise")
    if min_gap is not None and min_gap<=0:
        excluded.append("nonpositive_measured_clearance")
    complete_travel=reason=="END" and finite(final_mm) and abs(final_mm-goal_mm)<=6
    within_target=bool(duration_ms<=target_ms) if complete_travel and finite(duration_ms) and duration_ms>0 else None
    yaw_evaluation = _yaw_evaluation(goal_mm,peak_yaw)
    metrics = dict(duration_ms=duration_ms,target_ms=target_ms,within_target=within_target,goal_mm=goal_mm,
                   wheel_travel_mm=final_mm, samples=len(trace),
                   yaw_peak_deg=peak_yaw,yaw_rms_deg=math.sqrt(squared_yaw/motion_ms) if motion_ms else None,
                   gap_diff_rms_mm=math.sqrt(squared_gap/laser_ms) if laser_ms else None,
                   gap_diff_peak_mm=max_diff,min_gap_mm=min_gap,
                   cruise_rms_accel_mm_s2=math.sqrt(squared_accel/mid_ms) if mid_ms else None,
                   cruise_speed_loss_mm_s=loss if mid_ms else None,cruise_crawl_ms=crawl_ms if mid_ms else None,
                   cruise_ms=mid_ms,motion_coverage=coverage(motion_ms),laser_coverage=coverage(laser_ms),
                   **yaw_evaluation)
    components = {}
    if not excluded:
        # Each ratio equals half credit at its stated reference; all five
        # terms are monotone, including faster trips already below the target.
        ratios = dict(yaw=peak_yaw/1.,
                      ridge=metrics["gap_diff_rms_mm"]/15.,
                      smooth=metrics["cruise_rms_accel_mm_s2"]/500.,
                      continuity=loss/300.+crawl_ms/250.)
        components = dict(time=_time_points(duration_ms,target_ms),
                          **{k:round(WEIGHTS[k]/(1+v),3) for k,v in ratios.items()})
    return dict(run_id=run_id,direction=direction,source=source,params=params,reason=reason,
                eligible=not excluded,excluded=excluded,contact_observed=contact_observed,
                target_ms=target_ms,within_target=within_target,
                score=round(sum(components.values()),2) if components else None,
                metrics=metrics,components=components,**yaw_evaluation)


def retarget_prior_score(report, target_ms):
    """Re-evaluate a scored or overtime-diagnostic historical leg for the new batch."""
    metrics = report["metrics"]
    duration_ms = metrics["duration_ms"]
    goal_mm = metrics.get("goal_mm")
    overtime = _adaptive_overtime(goal_mm,duration_ms,target_ms)
    yaw_evaluation = _yaw_evaluation(goal_mm,metrics.get("yaw_peak_deg"))
    if report["target_ms"] == target_ms and (not overtime or not report["eligible"]):
        return dict(report,metrics=dict(metrics,**yaw_evaluation),**yaw_evaluation) if yaw_evaluation else report
    within_target = 0 < duration_ms <= target_ms
    metrics = dict(metrics,target_ms=target_ms,within_target=within_target,**yaw_evaluation)
    if overtime:
        excluded = list(dict.fromkeys([*report["excluded"],"overtime"]))
        return dict(report,target_ms=target_ms,within_target=False,metrics=metrics,
                    eligible=False,excluded=excluded,components={},score=None,**yaw_evaluation)
    components = dict(report["components"],time=_time_points(duration_ms,target_ms))
    return dict(report,target_ms=target_ms,within_target=within_target,metrics=metrics,
                components=components,score=round(sum(components.values()),2),**yaw_evaluation)


def _representative(candidate):
    if candidate is None:
        return None
    observed=min(candidate["trials"],key=lambda r:abs(r["score"]-candidate["mean_score"]))
    return dict(observed,mean_score=candidate["mean_score"],replicates=candidate["count"],
                score_range=candidate["score_range"],repeat_delta=candidate["repeat_delta"],
                run_ids=candidate["run_ids"],on_target_runs=candidate["on_target_runs"],
                slowest_ms=candidate["slowest_ms"],minimum_clearance_mm=candidate["minimum_clearance_mm"])


def rank_legs(reports, *, source="vehicle"):
    """Rank only observed parameters, independently for matched directions in this session."""
    report_targets = {row.get("target_ms",TARGET_MS) for row in reports if row["source"]==source}
    if len(report_targets)>1:
        raise ValueError("cannot rank legs with different time targets")
    target_ms = next(iter(report_targets),TARGET_MS)
    adaptive = any(row["source"]==source and row["metrics"].get("goal_mm")==ADAPTIVE_GOAL_MM for row in reports)
    best, groups, next_test = {}, {}, {}
    complete = True
    attempts_complete = True
    for direction in ("RIGHT","LEFT"):
        seen = {}
        for row in reports:
            if row["direction"]==direction and row["source"]==source:
                if row["run_id"] not in seen or row.get("contact_observed"):
                    seen[row["run_id"]]=row
        legs = list(seen.values())
        overtime = [r for r in legs if _adaptive_overtime(r["metrics"].get("goal_mm"),
                     r["metrics"]["duration_ms"],target_ms)]
        yaw_outside = [r for r in legs if adaptive and _within_adaptive_yaw(r["metrics"].get("yaw_peak_deg")) is False]
        valid = [r for r in legs if r["eligible"] and not r.get("contact_observed")
                 and finite(r["score"]) and r not in overtime]
        candidates = []
        for row in valid:
            candidate=next((g for g in candidates if g["params"]==row["params"]),None)
            if candidate is None:
                candidate=dict(params=row["params"],trials=[])
                candidates.append(candidate)
            candidate["trials"].append(row)
        for candidate in candidates:
            trials=candidate["trials"]
            scores=[r["score"] for r in trials]
            durations=[r["metrics"]["duration_ms"] for r in trials]
            gaps=[r["metrics"]["min_gap_mm"] for r in trials]
            on_target=sum(0 < ms <= target_ms and finite(gap) and gap>0 and
                          (not adaptive or _within_adaptive_yaw(r["metrics"].get("yaw_peak_deg")) is True)
                          for ms,gap,r in zip(durations,gaps,trials))
            candidate.update(mean_score=round(mean(scores),2),count=len(scores),score_range=[min(scores),max(scores)],
                             on_target_runs=on_target,slowest_ms=max(durations),minimum_clearance_mm=min(gaps),
                             run_ids=[r["run_id"] for r in trials],
                             repeat_delta=round(scores[-1]-scores[0],2) if len(scores)>1 else None)
        candidates.sort(key=lambda c:(-c["mean_score"],-c["count"],
                        mean(r["metrics"]["yaw_peak_deg"] for r in c["trials"]),
                        mean(r["metrics"]["duration_ms"] for r in c["trials"])))
        best_scored=_representative(candidates[0]) if candidates else None
        consistent=[c for c in candidates if c["on_target_runs"]==c["count"] and
                    not any(r["params"]==c["params"] for r in overtime+yaw_outside)]
        confirmed=_representative(next((c for c in consistent if c["count"]>=2),None))
        # The legacy score kept late legs in its independent score ranking.
        # Adaptive overtime legs contribute diagnostics but no ranked score.
        nomination=consistent[0] if consistent else None
        if not adaptive and nomination is None:
            nomination=min(candidates,key=lambda c:(c["slowest_ms"],-c["mean_score"]),default=None)
        winner=_representative(nomination)
        for candidate in candidates:
            del candidate["trials"]
        groups[direction] = dict(attempted=len(legs),qualified=len(valid),best_so_far=winner,
                                 overtime=len(overtime),**({"yaw_outside":len(yaw_outside)} if adaptive else {}),
                                 best_scored=best_scored,confirmed=confirmed,candidates=candidates,
                                 on_target=sum(c["on_target_runs"] for c in candidates))
        if winner:
            # Nominate an actual setting to repeat. Ten directional legs with
            # adaptive settings cannot establish a global optimum or causality.
            weak = min(WEIGHTS,key=lambda k:winner["components"][k]/WEIGHTS[k])
            next_test[direction]=dict(params=winner["params"],reference_run=winner["run_id"],
                                      lowest_component=weak,criterion="repeat_best_on_target" if consistent else "repeat_closest_to_deadline")
        else:
            next_test[direction]=None
        complete &= len(valid)==5 and len(legs)==5
        attempts_complete &= len(legs)==5
    for direction,group in groups.items():
        best[direction]=group["confirmed"] if complete else None
    return dict(source=source,complete=complete,attempts_complete=attempts_complete,target_ms=target_ms,target_met=all(best.values()),
                best=best,directions=groups,next_test=next_test,
                **({"yaw_target_deg":ADAPTIVE_YAW_TARGET_DEG} if adaptive else {}))

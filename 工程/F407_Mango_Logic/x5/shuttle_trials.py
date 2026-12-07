"""One ten-leg campaign. Feedback and applied profiles are recorded for each leg."""
from datetime import datetime
from itertools import combinations
import re
from uuid import uuid4

from field_shuttle_score import (ADAPTIVE_GOAL_MM, ADAPTIVE_YAW_TARGET_DEG, GOAL_MM, rank_legs,
                                 retarget_prior_score, score_leg, training_target_ms)
from ridge_training_trace import TraceCollector


_PARAMETERS = ("slip_milli", "trim_cdeg_s", "speed_mm_s")
_EXPLORATION_BOUNDS = (45, 30)
_SPEED_MIN, _SPEED_MAX = 530, 550


def _pair(params):
    if not isinstance(params,dict):
        return None
    pair = tuple(params.get(k) for k in _PARAMETERS[:2])
    return pair if all(type(v) is int and abs(v)<=300 for v in pair) else None


def _point(params):
    pair = _pair(params)
    speed = params.get("speed_mm_s") if pair else None
    return pair+(speed,) if pair and type(speed) is int and _SPEED_MIN<=speed<=_SPEED_MAX else None


def _qualifies(report):
    return (report.get("source")=="vehicle" and report.get("eligible") is True and
            not report.get("contact_observed") and _point(report.get("params") or {}) is not None)


def _overtime_diagnostic(report):
    return (report.get("source")=="vehicle" and report.get("excluded")==["overtime"] and
            not report.get("contact_observed") and _point(report.get("params") or {}) is not None)


def _usable_for_prediction(report):
    return _qualifies(report) or _overtime_diagnostic(report)


def _heading_diagnostic(report):
    return _usable_for_prediction(report) and report.get("within_yaw_target") is False


def _distance(a,b):
    return sum(abs(x-y)/scale for x,y,scale in zip(a,b,(*_EXPLORATION_BOUNDS,_SPEED_MAX-_SPEED_MIN)))


def _predict(point,reports):
    """Predict time and peak heading, using eligible legs for the score."""
    if len(reports)<2 or len({_point(r["params"]) for r in reports})<2:
        return None
    weights = [1/(.5+_distance(point,_point(r["params"])))**2 for r in reports]
    total = sum(weights)
    duration = sum(w*r["metrics"]["duration_ms"] for w,r in zip(weights,reports))/total
    yaw_peak = sum(w*r["metrics"]["yaw_peak_deg"] for w,r in zip(weights,reports))/total
    scored = [(w,r["score"]) for w,r in zip(weights,reports) if _qualifies(r)]
    score = sum(w*s for w,s in scored)/sum(w for w,_ in scored) if scored else None
    return dict(score=round(score,2) if score is not None else None,duration_ms=round(duration),
                yaw_peak_deg=round(yaw_peak,3),
                reference_run_ids=[r["run_id"] for r in reports])


def _trim_to_baseline(current,baseline):
    return tuple(max(-300, origin-limit, min(300, origin+limit, estimate))
                 for estimate,origin,limit in zip(current,baseline,_EXPLORATION_BOUNDS))


def _smaller_compensation(pair):
    return tuple(value-max(-step,min(step,value)) for value,step in zip(pair,(35,25)))


def _untried_adjustment(anchor, baseline, proposed_pair, used):
    slip,trim,speed = anchor
    neighbours = (proposed_pair,_smaller_compensation(anchor[:2]),
                  (slip-15,trim),(slip+15,trim),(slip,trim-10),(slip,trim+10))
    for pair in neighbours:
        point = _trim_to_baseline(pair,baseline)+(speed,)
        if point not in used:
            return point
    return None


class ShuttleTrials:
    def __init__(self, rear_mm, *, adaptive=False, prior=None, speed_max_mm_s=_SPEED_MAX, current_ma=3000):
        self.session = datetime.now().strftime("%Y%m%d-%H%M%S") + "-" + uuid4().hex[:8]
        self.rear_mm = rear_mm
        self.adaptive = adaptive
        self.goal_mm = ADAPTIVE_GOAL_MM if adaptive else GOAL_MM
        self.target_ms = training_target_ms(self.goal_mm)
        self.yaw_target_deg = ADAPTIVE_YAW_TARGET_DEG if adaptive else None
        self.speed_max_mm_s = speed_max_mm_s if adaptive else None
        self.current_ma = current_ma if adaptive else None
        if adaptive and (type(speed_max_mm_s) is not int or not _SPEED_MIN<=speed_max_mm_s<=_SPEED_MAX):
            raise ValueError("invalid adaptive training speed range")
        self.trace = TraceCollector()
        self.reports = []
        self.ranking = {}
        self.applied = None
        self.result = "training"
        self.pose = None
        self.plans = []
        self._baseline = {}
        self._prior = self._prior_reports(prior)

    def _prior_reports(self, prior):
        if (not self.adaptive or not isinstance(prior,dict) or prior.get("source")!="vehicle" or
                prior.get("rear_mm")!=self.rear_mm or not prior.get("adaptive") or
                prior.get("goal_mm")!=self.goal_mm or prior.get("current_ma")!=self.current_ma or
                prior.get("result")!="complete" or not isinstance(prior.get("reports"),list)):
            return []
        reports = prior["reports"]
        if not all(isinstance(r,dict) for r in reports) or any(
                sum(r.get("direction")==side for r in reports)!=5 for side in ("RIGHT","LEFT")):
            return []
        return [retarget_prior_score(r,self.target_ms) for r in reports
                if _usable_for_prediction(r) and r["params"]["speed_mm_s"]<=self.speed_max_mm_s]

    def plan_leg(self,direction,current_pair):
        """Select a bounded profile once per direction and leg, while the base is idle."""
        if not self.adaptive or direction not in ("RIGHT","LEFT"):
            raise ValueError("adaptive profile requires a lateral direction")
        completed = [r for r in self.reports if r["direction"]==direction]
        round_number = len(completed)+1
        if round_number>5:
            raise ValueError("all five legs in this direction are complete")
        for plan in self.plans:
            if (plan["direction"],plan["round"])==(direction,round_number):
                return plan
        prior = [r for r in self._prior if r["direction"]==direction]
        prior_ranking = rank_legs(prior)["directions"][direction] if prior else {}
        prior_best = prior_ranking.get("confirmed") or prior_ranking.get("best_so_far")
        if direction not in self._baseline:
            self._baseline[direction] = (_point(prior_best["params"]) if prior_best else
                                         tuple(current_pair)+(self.speed_max_mm_s,))
        baseline = self._baseline[direction]
        winner = self.best_candidate(direction)
        observed = _point(winner) if winner else baseline

        def target_ratios(metrics):
            duration = metrics["duration_ms"]/self.target_ms
            heading = metrics["yaw_peak_deg"]/self.yaw_target_deg
            return max(duration,heading),duration+heading

        diagnostic = min((r for r in completed if _overtime_diagnostic(r) or _heading_diagnostic(r)),
                         key=lambda r:target_ratios(r["metrics"]),default=None)
        nearby = _point(diagnostic["params"]) if diagnostic else baseline
        diagnostic_method = ("explore_heading_diagnostics" if diagnostic and _heading_diagnostic(diagnostic)
                             else "explore_overtime_diagnostics")
        used = {_point(p) for p in self.plans if p["direction"]==direction}
        predicted = None
        if round_number==1:
            point,method = baseline,"previous_session_baseline" if prior_best else "baseline"
        elif round_number==2:
            comparison_speed = _SPEED_MIN if baseline[2]>_SPEED_MIN else self.speed_max_mm_s
            point,method = baseline[:2]+(comparison_speed,),"speed_comparison"
            if _heading_diagnostic(completed[0]):
                adjustment = _untried_adjustment(nearby,baseline,current_pair,used)
                if adjustment:
                    point,method = adjustment,"explore_heading_diagnostics"
            elif _overtime_diagnostic(completed[0]):
                reduced = _smaller_compensation(baseline[:2])
                if reduced!=baseline[:2]:
                    point,method = reduced+(self.speed_max_mm_s,),"reduce_tracking_compensation"
                else:
                    adjustment = _untried_adjustment(baseline[:2]+(self.speed_max_mm_s,),baseline,current_pair,used)
                    if adjustment:
                        point,method = adjustment,"explore_overtime_diagnostics"
        elif round_number==3:
            adjusted = _trim_to_baseline(current_pair,baseline)
            if adjusted==baseline[:2] and winner:
                adjusted = (baseline[0]+(25 if baseline[0]<=275 else -25),baseline[1])
            search_speed = self.speed_max_mm_s if diagnostic and not winner and _overtime_diagnostic(diagnostic) else observed[2]
            point,method = adjusted+(search_speed,),"bounded_tracking_adjustment"
            if diagnostic and not winner and point in used:
                point = _untried_adjustment(nearby,baseline,current_pair,used) or point
        elif round_number==4:
            evidence = [r for r in completed+prior if _usable_for_prediction(r)]
            tried = used | {_point(r["params"]) for r in evidence}
            available = {_point(r["params"]) for r in completed if _usable_for_prediction(r)}
            # Only interpolate between current-session profiles. Prior data can
            # inform the estimate of a nearby current-session candidate.
            choices = {tuple(round((a+b)/2) for a,b in zip(p,q))
                       for p,q in combinations(sorted(available),2)}-tried
            estimates = [(p,_predict(p,evidence)) for p in sorted(choices)]
            if estimates:
                on_target = [item for item in estimates if target_ratios(item[1])[0]<=1 and item[1]["score"] is not None]
                if on_target:
                    point,predicted = min(on_target,key=lambda item:(
                        -item[1]["score"],item[1]["duration_ms"],_distance(item[0],observed)))
                else:
                    point,predicted = min(estimates,key=lambda item:(
                        *target_ratios(item[1]),_distance(item[0],nearby)))
                method = "interpolate_measured_profiles"
            else:
                exploration = _untried_adjustment(nearby,baseline,current_pair,used) if diagnostic and not winner else None
                point,method = (exploration,diagnostic_method) if exploration else (observed,"repeat_with_insufficient_data")
        else:
            exploration = _untried_adjustment(nearby,baseline,current_pair,used) if diagnostic and not winner else None
            if exploration:
                point,method = exploration,diagnostic_method
            else:
                point,method = observed,"validate_best_measured" if winner else "repeat_with_insufficient_data"
        plan = dict(zip(_PARAMETERS,point),direction=direction,round=round_number,method=method,
                    prediction=predicted,goal_mm=self.goal_mm,target_ms=self.target_ms,
                    yaw_target_deg=self.yaw_target_deg,current_ma=self.current_ma)
        self.plans.append(plan)
        return plan

    def complete_leg(self, route, planned=None):
        run = route["jog_run_id"]
        self.trace.restore_terminal(route)
        trace = self.trace.capture(run, route.get("start_board_ms"), route.get("duration_ms"))
        candidate = trace.get("candidate") or {}
        if candidate.get("direction")!=route["direction"]:
            candidate={}
        params = {k:candidate[k] for k in _PARAMETERS if k in candidate}
        verified = None
        if self.adaptive:
            actual = _point(params)
            expected = _point(planned or {})
            verified = actual is not None and actual==expected
        report = score_leg(trace["samples"], run_id=run, direction=route["direction"],
                           duration_ms=route.get("duration_ms"), final_mm=route.get("s_mm"),
                           reason=route["reason"], params=params, rear_overhang_mm=self.rear_mm,goal_mm=self.goal_mm,
                           profile_matches=verified)
        if self.adaptive:
            report["planned"] = dict(planned) if planned else None
        self.reports.append(report)
        self.ranking = rank_legs(self.reports)
        return trace, report

    def best_candidate(self,direction,final=False):
        if final:
            item = (self.ranking.get("best") or {}).get(direction)
        else:
            row = self.ranking.get("directions",{}).get(direction) or {}
            item = row.get("best_so_far")
        if not item:
            return None
        return item.get("params") or None

    def best_profile(self, direction, final=False):
        return _pair(self.best_candidate(direction,final) or {})

    def summary(self):
        return dict(session=self.session, source="vehicle", rear_mm=self.rear_mm,adaptive=self.adaptive,
                    goal_mm=self.goal_mm,target_ms=self.target_ms,current_ma=self.current_ma,
                    **({"yaw_target_deg":self.yaw_target_deg} if self.adaptive else {}),
                    reports=self.reports.copy(), ranking=self.ranking, result=self.result,
                    applied=self.applied, pose=self.pose, plans=self.plans.copy(),
                    completed_pairs=min(sum(r["direction"]==d for r in self.reports) for d in ("RIGHT","LEFT")),
                    prior_qualified_legs=sum(_qualifies(r) for r in self._prior),
                    prior_overtime_legs=sum(_overtime_diagnostic(r) for r in self._prior))


def parse_profile(line):
    match = re.fullmatch(r"ROWPROFILE right=(-?\d+)/(-?\d+) left=(-?\d+)/(-?\d+)",line)
    if match:
        values = tuple(map(int,match.groups()))
        if all(abs(value)<=300 for value in values):
            return values
    return None

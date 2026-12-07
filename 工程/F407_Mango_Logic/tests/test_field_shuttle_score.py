from copy import deepcopy
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"x5"))
from field_shuttle_score import rank_legs,retarget_prior_score,score_leg
from ridge_training_trace import decode_endmeta
from shuttle_trials import ShuttleTrials


def trace(ms=5000,run=42,goal=2200):
    return [dict(run_id=run,t_ms=t,s_mm=goal*t/ms,yaw_deg=.15,speed_mm_s=1000*goal/ms,
                 front_age_ms=40,rear_age_ms=45,front_gap_mm=75,rear_gap_mm=73)
            for t in range(0,ms+1,100)]


def score(rows=None,**kwargs):
    config=dict(run_id=42,direction="right",duration_ms=5000,final_mm=2195,reason="END",params={"slip":100})
    return score_leg(trace() if rows is None else rows,**dict(config,**kwargs))


class ShuttleScoreTests(unittest.TestCase):
    def test_elapsed_smoothness_peak_and_independent_gaps(self):
        rows=trace()
        r=score(rows)
        self.assertTrue(r["eligible"],r["excluded"])
        self.assertEqual(r["metrics"]["gap_diff_rms_mm"],2)
        self.assertEqual(r["metrics"]["laser_coverage"],1)
        self.assertEqual(r["target_ms"],8000)
        self.assertTrue(score(trace(8000),duration_ms=8000)["within_target"])
        self.assertFalse(score(trace(8100),duration_ms=8100)["within_target"])
        self.assertIsNone(score(reason="UART")["within_target"])
        self.assertGreater(score(trace(4800), duration_ms=4800)["score"],r["score"])
        changes=deepcopy(rows)
        changes[20]["yaw_peak_deg"]=1.75
        changes[21]["speed_mm_s"]=0
        changes[25]["front_gap_mm"]+=24
        bad=score(changes)
        self.assertTrue(bad["eligible"])
        for part in ["smooth","yaw","ridge","continuity"]:
            self.assertLess(bad["components"][part],r["components"][part])
        self.assertEqual(bad["components"]["time"],r["components"]["time"])
        self.assertEqual(bad["metrics"]["yaw_peak_deg"],1.75)

    def test_takeoff_and_braking_not_charged_as_cruise_stops(self):
        rows=trace()
        near=[r for r in rows if r["s_mm"]<350 or r["s_mm"]>1900]
        for r in near:r["speed_mm_s"]=10
        rated=score(rows)
        self.assertEqual(rated["metrics"]["cruise_crawl_ms"],0)
        self.assertEqual(rated["metrics"]["cruise_rms_accel_mm_s2"],0)

    def test_stale_conflicting_or_repeated_samples_cannot_win(self):
        cases=[]
        cases.append((trace()[::5],"incomplete_motion_trace"))
        cases.append((trace()[10:],"incomplete_motion_trace"))
        cases.append(([dict(r,front_age_ms=250) for r in trace()],"incomplete_laser_pairs"))
        cases.append(([dict(r,rear_age_ms=175,front_age_ms=20) for r in trace()],"incomplete_laser_pairs"))
        cases.append(([dict(r,speed_mm_s=float("nan")) for r in trace()],"incomplete_motion_trace"))
        cases.append(([dict(r,front_gap_mm=None) for r in trace()],"incomplete_laser_pairs"))
        cases.append(([dict(r,rear_gap_mm=0) if r["t_ms"]==2500 else r for r in trace()],"nonpositive_measured_clearance"))
        for rows,why in cases:
            with self.subTest(why=why):
                r=score(rows)
                self.assertIsNone(r["score"])
                self.assertIn(why,r["excluded"])
        repeated=[dict(r) for r in trace()]
        for row in repeated[1::2]:
            row["front_age_ms"]+=100
            row["rear_age_ms"]+=100
            row["front_gap_mm"]=999    # Duplicate exposure; altered payload must be ignored.
        self.assertEqual(score(repeated)["metrics"]["gap_diff_peak_mm"],2)
        rows=trace()
        r=score(rows+rows+trace(run=123))
        self.assertEqual(r["metrics"]["samples"],len(rows))

    def test_independent_raw_coverage_and_endpoint(self):
        rows=trace()
        for r in rows:
            del r["front_gap_mm"],r["rear_gap_mm"]
            r.update(front_mm=85,rear_mm=98,yaw_deg=0)
        self.assertIn("incomplete_laser_pairs",score(rows)["excluded"])
        rated=score(rows,rear_overhang_mm=23)
        self.assertEqual(rated["metrics"]["gap_diff_rms_mm"],0)
        self.assertEqual(rated["metrics"]["min_gap_mm"],75)
        self.assertIsNone(score(rows,reason="UART",rear_overhang_mm=23)["score"])
        self.assertIsNone(score(final_mm=1900)["score"])

    def test_unpaired_fresh_face_can_veto_a_high_score(self):
        for side,bit,gap in (("front",8,0),("rear",16,-3)):
            with self.subTest(side=side):
                rows=trace()
                rows[25].update(valid_mask=1|4|bit,front_age_ms=30,rear_age_ms=150,
                                front_gap_mm=0,rear_gap_mm=0)
                rows[25][side+"_gap_mm"]=gap
                report=score(rows)
                self.assertEqual(report["metrics"]["min_gap_mm"],gap)
                self.assertEqual(report["metrics"]["gap_diff_rms_mm"],2)
                self.assertIn("nonpositive_measured_clearance",report["excluded"])
                self.assertIsNone(report["score"])

        rows=trace()
        for r in rows:
            r.update(valid_mask=1|4|8|16,front_age_ms=40,rear_age_ms=45)
        report=score(rows)
        self.assertEqual(report["metrics"]["min_gap_mm"],73)
        self.assertEqual(report["metrics"]["laser_coverage"],0)
        self.assertIsNone(report["metrics"]["gap_diff_rms_mm"])
        self.assertIn("incomplete_laser_pairs",report["excluded"])

    def test_old_placeholders_and_stale_faces_do_not_report_contact(self):
        for update in (
                dict(valid_mask=5,front_gap_mm=0,rear_gap_mm=0),
                dict(valid_mask=1|4|8,front_gap_mm=76,rear_gap_mm=0),
                dict(valid_mask=1|4|16,front_gap_mm=0,rear_gap_mm=76),
                dict(valid_mask=1|4|8,front_gap_mm=-5,front_age_ms=181,rear_gap_mm=0),
                dict(valid_mask=1|4|16,rear_gap_mm=-5,rear_age_ms=None,front_gap_mm=0),
                dict(valid_mask=8|16,front_gap_mm=0,rear_gap_mm=0),
                dict(front_valid=False,front_gap_mm=0,rear_gap_mm=None),
                dict(front_gap_mm=None,rear_gap_mm=None)):
            with self.subTest(update=update):
                rows=trace()
                rows[25].update(update)
                report=score(rows)
                self.assertTrue(report["eligible"],report["excluded"])
                self.assertEqual(report["metrics"]["min_gap_mm"],73)
        report=score([dict(r,valid_mask=7) for r in trace()])
        self.assertEqual(report["metrics"]["laser_coverage"],1)

    def test_raw_single_hit_and_operator_observed_contact(self):
        rows=trace()
        rows[25]=dict(rows[25],front_mm=100,rear_mm=8,front_age_ms=None,yaw_deg=0)
        del rows[25]["front_gap_mm"],rows[25]["rear_gap_mm"]
        report=score(rows,rear_overhang_mm=10)
        self.assertEqual(report["metrics"]["min_gap_mm"],-2)
        self.assertIn("nonpositive_measured_clearance",report["excluded"])
        rows[25].update(rear_mm=0)
        self.assertTrue(score(rows,rear_overhang_mm=10)["eligible"])
        report=score(contact_observed=True)
        self.assertIn("observed_ridge_contact",report["excluded"])
        self.assertIsNone(report["score"])
        self.assertIsNone(rank_legs([report])["directions"]["RIGHT"]["best_so_far"])
        report=score(trace()+[dict(trace()[25],contact_observed=True)])
        self.assertTrue(report["contact_observed"])
        self.assertFalse(report["eligible"])
        # An eyewitness annotation can also be attached after scoring a run.
        original=score()
        amended=dict(original,contact_observed=True)
        for reports in ([original,amended],[amended,original]):
            self.assertEqual(rank_legs(reports)["directions"]["RIGHT"]["qualified"],0)

    def test_selection_by_direction_completeness_and_origin(self):
        reports=[]
        for i in range(10):
            reports.append(score(trace(run=i+1),run_id=i+1,direction=("right","left")[i%2],
                                 params={"slip":i//2 if i<8 else 0}))
        partial=rank_legs(reports[:-1])
        self.assertFalse(partial["complete"])
        self.assertIsNotNone(partial["directions"]["RIGHT"]["best_so_far"])
        self.assertIsNone(partial["best"]["RIGHT"])
        reports.append(dict(reports[0],run_id=13,source="simulation",score=100))
        rated=rank_legs(reports+[reports[0]])
        self.assertTrue(rated["complete"])
        self.assertTrue(rated["target_met"])
        self.assertEqual(rated["best"]["RIGHT"]["run_id"]%2,1)
        self.assertEqual(rated["best"]["LEFT"]["run_id"]%2,0)
        self.assertEqual(rated["directions"]["RIGHT"]["attempted"],5)
        reports[0]=dict(reports[0],eligible=False,score=None)
        self.assertIsNone(rank_legs(reports)["best"]["LEFT"])

    def test_retest_compares_parameter_means_and_exposes_singletons(self):
        reports=[]
        for i,(key,value) in enumerate([(1,92),(2,87),(3,76),(4,70),(1,78)]):
            for direction in ("RIGHT","LEFT"):
                row=score(trace(run=i+1),run_id=i+1,direction=direction,params={"slip":key})
                row["score"]=value
                reports.append(row)
        result=rank_legs(reports)
        self.assertEqual(result["best"]["RIGHT"]["params"],{"slip":1})
        self.assertEqual(result["best"]["RIGHT"]["replicates"],2)
        self.assertEqual(result["directions"]["RIGHT"]["best_scored"]["params"],{"slip":2})
        repeat=result["directions"]["RIGHT"]["candidates"][1]
        self.assertEqual((repeat["mean_score"],repeat["count"],repeat["repeat_delta"]),(85.,2,-14.))

    def test_slow_high_score_cannot_replace_verified_eight_second_profile(self):
        reports=[]
        for i,(ms,key,points) in enumerate([(8200,0,96),(7200,1,84),(8100,2,90),(7600,3,80),(8000,1,82)]):
            for direction in ("RIGHT","LEFT"):
                row=score(trace(ms,run=i+1),run_id=i+1,direction=direction,duration_ms=ms,params={"slip":key})
                reports.append(dict(row,score=points))
        group=rank_legs(reports[:8])["directions"]["LEFT"]
        self.assertEqual(group["best_so_far"]["params"],{"slip":1})
        self.assertEqual(group["best_scored"]["params"],{"slip":0})
        result=rank_legs(reports)
        self.assertTrue(result["target_met"])
        self.assertEqual(result["best"]["LEFT"]["slowest_ms"],8000)
        reports[-1]=score(trace(8100,run=5),run_id=5,direction="LEFT",duration_ms=8100,params={"slip":1})
        result=rank_legs(reports)
        self.assertTrue(result["complete"])
        self.assertFalse(result["target_met"])
        self.assertIsNone(result["best"]["LEFT"])
        self.assertIsNotNone(result["best"]["RIGHT"])

    def test_all_slow_legs_keep_scores_without_a_winner(self):
        reports=[]
        for i in range(10):
            ms=8100+100*(i//2)
            row=score(trace(ms,run=i+1),run_id=i+1,direction=("right","left")[i%2],
                      duration_ms=ms,params={"slip":i//2})
            reports.append(dict(row,score=80+i//2))
        result=rank_legs(reports)
        group=result["directions"]["RIGHT"]
        self.assertTrue(result["complete"])
        self.assertFalse(result["target_met"])
        self.assertIsNone(result["best"]["RIGHT"])
        self.assertEqual(group["on_target"],0)
        self.assertEqual(group["best_scored"]["params"],{"slip":4})
        self.assertEqual(group["best_so_far"]["params"],{"slip":0})

    def test_adaptive_five_pairs_search_then_retest_and_seed_next_session(self):
        trials=ShuttleTrials(10,adaptive=True)
        for i in range(5):
            for side in ("RIGHT","LEFT"):
                baseline=(200,0) if side=="RIGHT" else (0,0)
                board_profile=baseline if i<2 else (baseline[0]+240,-180)
                plan=trials.plan_leg(side,board_profile)
                self.assertIs(trials.plan_leg(side,board_profile),plan)
                key=("slip_milli","trim_cdeg_s","speed_mm_s")
                point=tuple(plan[k] for k in key)
                if i==0:
                    self.assertEqual(point,baseline+(550,))
                elif i==1:
                    self.assertEqual(point,baseline+(530,))
                elif i==2:
                    self.assertEqual(point,(baseline[0]+45,-30,530))
                elif i==3:
                    self.assertEqual(plan["method"],"interpolate_measured_profiles")
                    self.assertEqual(len(plan["prediction"]["reference_run_ids"]),3)
                else:
                    self.assertEqual(plan["method"],"validate_best_measured")
                    self.assertEqual(point,baseline+(530,))
                self.assertTrue(530<=point[2]<=550)
                self.assertEqual((plan["goal_mm"],plan["current_ma"]),(3000,3000))
                ident=i*2+(1 if side=="RIGHT" else 2)
                result=score(trace(run=ident,goal=3000),run_id=ident,direction=side,
                             params=dict(zip(key,point)),goal_mm=3000,final_mm=2998)
                result["score"]=(80,95,85,89,94)[i]
                trials.reports.append(result)
                trials.ranking=rank_legs(trials.reports)
        trials.result="complete"
        summary=trials.summary()
        self.assertEqual(summary["completed_pairs"],5)
        self.assertTrue(summary["ranking"]["target_met"])
        self.assertEqual(trials.best_candidate("RIGHT",final=True)["speed_mm_s"],530)
        later=ShuttleTrials(10,adaptive=True,prior=summary)
        self.assertEqual(later.summary()["completed_pairs"],0)
        self.assertEqual(later.summary()["prior_qualified_legs"],10)
        self.assertEqual(later.plan_leg("RIGHT",(0,0))["speed_mm_s"],530)
        self.assertEqual(later.plan_leg("RIGHT",(0,0))["slip_milli"],200)
        moved=ShuttleTrials(11,adaptive=True,prior=summary)
        self.assertEqual(moved.summary()["prior_qualified_legs"],0)
        incomplete=ShuttleTrials(10,adaptive=True,prior=dict(summary,reports=summary["reports"][:-1]))
        self.assertEqual(incomplete.summary()["prior_qualified_legs"],0)
        different_current=ShuttleTrials(10,adaptive=True,prior=summary,current_ma=2700)
        self.assertEqual(different_current.summary()["prior_qualified_legs"],0)

    def test_adaptive_scoring_uses_board_reported_profile_including_speed(self):
        trials=ShuttleTrials(10,adaptive=True)
        planned=trials.plan_leg("RIGHT",(200,0))
        meta="200/0/4999/0/15/0/15/75/73/40/45/440/7"
        self.assertNotIn("profile_speed_mm_s",decode_endmeta(meta))
        self.assertIsNone(decode_endmeta(meta+"/551"))
        for ident,speed in ((1,550),(2,530),(3,None)):
            route=dict(jog_run_id=ident,direction="RIGHT",state="DONE",duration_ms=5000,
                       reason="END",start_board_ms=0,end_board_ms=5000,s_mm=3000)
            if speed is not None:
                route["train_endmeta"]=decode_endmeta(meta+f"/{speed}")
            for row in trace(run=ident,goal=3000):
                self.assertTrue(trials.trace.feed(f'ROWTRACE run={ident} ms={row["t_ms"]} '
                                                f's={int(row["s_mm"])} yaw100=15 peak100=15 gap=75/73 '
                                                'age=40/45 cmd=440 vel=440 valid=7'))
            capture,report=trials.complete_leg(route,planned)
            self.assertEqual(report["eligible"],speed==550,report["excluded"])
            self.assertEqual((capture["candidate"] or {}).get("speed_mm_s"),speed)
            if speed!=550:
                self.assertIn("unverified_training_profile",report["excluded"])

    def test_three_metre_goal_uses_actual_elapsed_and_correct_cruise_window(self):
        rows=trace(ms=10000,goal=3000)
        exact=score(rows,goal_mm=3000,final_mm=2995,duration_ms=10000)
        self.assertTrue(exact["eligible"])
        self.assertTrue(exact["within_target"])
        self.assertEqual(exact["target_ms"],10000)
        self.assertEqual(exact["metrics"]["target_ms"],10000)
        self.assertEqual(exact["metrics"]["goal_mm"],3000)
        self.assertFalse(score(rows,goal_mm=3000,final_mm=2200,duration_ms=10000)["eligible"])
        over=score(trace(ms=10001,goal=3000),goal_mm=3000,final_mm=3000,duration_ms=10001)
        self.assertFalse(over["eligible"])
        self.assertFalse(over["within_target"])
        self.assertIsNone(over["score"])
        self.assertEqual(over["excluded"],["overtime"])
        self.assertEqual(over["metrics"]["duration_ms"],10001)
        self.assertGreater(over["metrics"]["samples"],0)
        ranking=rank_legs([dict(exact,run_id=1),dict(exact,run_id=2)])
        self.assertEqual(ranking["target_ms"],10000)
        self.assertEqual(ranking["directions"]["RIGHT"]["confirmed"]["slowest_ms"],10000)
        ranking=rank_legs([dict(exact,run_id=1),dict(over,run_id=2)])
        self.assertEqual(ranking["directions"]["RIGHT"]["qualified"],1)
        self.assertEqual(ranking["directions"]["RIGHT"]["overtime"],1)
        self.assertIsNone(ranking["directions"]["RIGHT"]["confirmed"])

    def test_adaptive_explores_bounded_compensation_after_slow_baseline(self):
        trials=ShuttleTrials(10,adaptive=True)
        plan=trials.plan_leg("RIGHT",(200,20))
        params={key:plan[key] for key in ("slip_milli","trim_cdeg_s","speed_mm_s")}
        self.assertEqual(params,{"slip_milli":200,"trim_cdeg_s":20,"speed_mm_s":550})
        trials.reports.append(score(trace(ms=12000,goal=3000),duration_ms=12000,
                                    goal_mm=3000,final_mm=3000,params=params))
        trials.ranking=rank_legs(trials.reports)
        second=trials.plan_leg("RIGHT",(200,20))
        self.assertEqual(second["method"],"reduce_tracking_compensation")
        self.assertEqual((second["slip_milli"],second["trim_cdeg_s"],second["speed_mm_s"]),(165,0,550))

    def test_adaptive_yaw_excess_is_scored_but_cannot_win_or_validate(self):
        reports=[]
        for i,(profile,peak,points) in enumerate(((1,2.27,98),(2,2.0,85),(1,2.12,97),(2,1.80,84),(3,1.7,83))):
            for side in ("RIGHT","LEFT"):
                ident=i*2+(1 if side=="RIGHT" else 2)
                rows=trace(ms=9000,goal=3000,run=ident)
                rows[45]["yaw_peak_deg"]=peak
                result=score(rows,run_id=ident,direction=side,duration_ms=9000,
                             goal_mm=3000,final_mm=3000,params={"slip":profile})
                self.assertTrue(result["eligible"])
                self.assertIsNotNone(result["score"])
                self.assertTrue(result["within_target"])
                self.assertEqual(result["yaw_target_deg"],2)
                self.assertEqual(result["within_yaw_target"],peak<=2)
                self.assertEqual(result["metrics"]["yaw_peak_deg"],peak)
                reports.append(dict(result,score=points))
        ranking=rank_legs(reports)
        self.assertTrue(ranking["target_met"])
        self.assertEqual(ranking["directions"]["RIGHT"]["yaw_outside"],2)
        self.assertEqual(ranking["directions"]["RIGHT"]["best_scored"]["params"],{"slip":1})
        self.assertEqual(ranking["best"]["RIGHT"]["params"],{"slip":2})
        for row in reports:
            if row["params"]=={"slip":3}:
                row["params"]={"slip":2}
                row["metrics"]["yaw_peak_deg"]=2.01
        self.assertFalse(rank_legs(reports)["target_met"])
        self.assertNotIn("yaw_target_deg",score())

    def test_heading_miss_explores_board_estimate_before_retesting(self):
        trials=ShuttleTrials(10,adaptive=True)
        first=trials.plan_leg("RIGHT",(200,0))
        rows=trace(ms=9500,goal=3000)
        rows[45]["yaw_peak_deg"]=2.27
        params={key:first[key] for key in ("slip_milli","trim_cdeg_s","speed_mm_s")}
        result=score(rows,duration_ms=9500,goal_mm=3000,final_mm=3000,params=params)
        trials.reports.append(result)
        trials.ranking=rank_legs(trials.reports)
        self.assertIsNone(trials.best_candidate("RIGHT"))
        second=trials.plan_leg("RIGHT",(240,-120))
        self.assertEqual(second["method"],"explore_heading_diagnostics")
        self.assertEqual((second["slip_milli"],second["trim_cdeg_s"],second["speed_mm_s"]),(240,-30,550))

        archived=deepcopy(result)
        for field in ("yaw_target_deg","within_yaw_target"):
            del archived[field],archived["metrics"][field]
        self.assertFalse(retarget_prior_score(archived,10000)["within_yaw_target"])
        self.assertNotIn("within_yaw_target",archived)

    def test_all_overtime_legs_learn_timing_without_nominating_a_winner(self):
        trials=ShuttleTrials(10,adaptive=True)
        keys=("slip_milli","trim_cdeg_s","speed_mm_s")
        for i in range(5):
            for side in ("RIGHT","LEFT"):
                baseline=(200,20) if side=="RIGHT" else (170,-15)
                plan=trials.plan_leg(side,baseline)
                if i==3:
                    self.assertGreater(plan["prediction"]["duration_ms"],10000)
                    self.assertIsNone(plan["prediction"]["score"])
                if i==4:
                    self.assertEqual(plan["method"],"explore_overtime_diagnostics")
                self.assertLessEqual(abs(plan["slip_milli"]-baseline[0]),45)
                self.assertLessEqual(abs(plan["trim_cdeg_s"]-baseline[1]),30)
                ident=i*2+(1 if side=="RIGHT" else 2)
                duration=15000-i*400
                row=score(trace(ms=duration,goal=3000,run=ident),duration_ms=duration,run_id=ident,
                          goal_mm=3000,final_mm=3000,params={key:plan[key] for key in keys},direction=side)
                trials.reports.append(row)
                trials.ranking=rank_legs(trials.reports)
        trials.result="complete"
        summary=trials.summary()
        self.assertTrue(summary["ranking"]["attempts_complete"])
        self.assertFalse(summary["ranking"]["target_met"])
        self.assertIsNone(trials.best_candidate("RIGHT"))
        self.assertIsNone(trials.best_candidate("LEFT",final=True))
        next_batch=ShuttleTrials(10,adaptive=True,prior=summary)
        self.assertEqual(next_batch.summary()["prior_qualified_legs"],0)
        self.assertEqual(next_batch.summary()["prior_overtime_legs"],10)
        self.assertEqual(next_batch.plan_leg("RIGHT",(200,20))["method"],"baseline")

    def test_historical_three_metre_reports_keep_their_original_target(self):
        trial=ShuttleTrials(10,adaptive=True)
        for i in range(5):
            for side in ("RIGHT","LEFT"):
                ident=i*2+(1 if side=="RIGHT" else 2)
                params={"slip_milli":185,"trim_cdeg_s":10,"speed_mm_s":540}
                row=score(trace(ms=9400,goal=3000,run=ident),duration_ms=9400,run_id=ident,
                          goal_mm=3000,final_mm=3000,params=params,direction=side)
                trial.reports.append(retarget_prior_score(row,8000))
        trial.ranking=rank_legs(trial.reports)
        trial.result="complete"
        archive=dict(trial.summary(),target_ms=8000)
        unchanged=deepcopy(archive)
        followup=ShuttleTrials(10,adaptive=True,prior=archive)
        self.assertEqual(followup.summary()["prior_qualified_legs"],10)
        self.assertEqual(followup.plan_leg("RIGHT",(0,0))["speed_mm_s"],540)
        self.assertTrue(all(r["within_target"] for r in followup._prior))
        self.assertEqual(archive,unchanged)

if __name__=="__main__":
    unittest.main()

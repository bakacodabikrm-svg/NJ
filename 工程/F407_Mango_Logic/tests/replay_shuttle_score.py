"""Run the C chassis model twice to evaluate the workbench's fifth-pass selection."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PROJECT/"x5"))
from field_shuttle_score import TARGET_MS, WEIGHTS, rank_legs, score_leg
from ridge_training_trace import TraceCollector
from wireless_chassis import ChassisTelemetry


def simulate(profile=None):
    env=dict(os.environ,MANGO_SCORE_SIM="1")
    env.pop("MANGO_SCORE_VALIDATION",None)
    if profile is not None:
        env["MANGO_SCORE_VALIDATION"]=" ".join(map(str,profile))
    process=subprocess.run([sys.executable,str(PROJECT.parent/"F407_直行测试_CAN1"/"Tests"/"run.py"),"patrol"],
                           env=env,capture_output=True)
    if process.returncode:
        raise RuntimeError(process.stderr.decode(errors="replace"))
    collector=TraceCollector()
    parser=ChassisTelemetry()
    legs=[]
    for line in process.stdout.decode("ascii").splitlines():
        collector.feed(line)
        if not line.startswith("ROWJOG DONE "):
            continue
        assert parser.read(line,0)
        r=parser.groups["route"][1]
        capture=collector.capture(r["jog_run_id"],r["start_board_ms"],r["duration_ms"])
        candidate=capture["candidate"]
        assert candidate and candidate["direction"]==r["direction"]
        leg=score_leg(capture["samples"],run_id=r["jog_run_id"],direction=r["direction"],duration_ms=r["duration_ms"],
                      final_mm=r["s_mm"],reason=r["reason"],source="simulation",
                      params={k:candidate[k] for k in ("slip_milli","trim_cdeg_s")})
        leg["revision"]=parser.revision
        assert leg["eligible"],leg["excluded"]
        legs.append(leg)
    assert [r["direction"] for r in legs]==["RIGHT","LEFT"]*5
    return legs


def campaign():
    initial=simulate()
    ranking=rank_legs(initial[:8],source="simulation")
    nominations=[ranking["directions"][side]["best_so_far"] for side in ("RIGHT","LEFT")]
    profile=[r["params"][k] for r in nominations for k in ("slip_milli","trim_cdeg_s")]
    repeated=simulate(profile)
    # Both invocations start from the same virtual pose and loads. Require the
    # entire preselection dataset to match before using the second invocation.
    assert repeated[:8]==initial[:8]
    assert [r["params"] for r in repeated[8:]]==[r["params"] for r in nominations]
    final=rank_legs(repeated,source="simulation")
    assert final["complete"]
    return dict(schema=1,source="simulation",firmware_revision=repeated[0]["revision"],target_ms=TARGET_MS,
                protocol="ROWTRACE / ROWCAND / ROWJOG DONE",
                scenario="Firmware directional_training C model, nominal 400 mm corridor, asymmetric load disturbances",
                fifth_strategy="Replay both directions using each observed winner from trials 1 through 4",
                nomination_runs=[r["run_id"] for r in nominations],validation_profile=profile,
                weights=WEIGHTS,reports=repeated,ranking=final)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    report=campaign()
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding="utf8")
    for side,row in report["ranking"]["best"].items():
        print(side,row["params"],row["mean_score"],row["score_range"])

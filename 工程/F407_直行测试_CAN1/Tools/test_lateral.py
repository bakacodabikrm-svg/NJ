"""Paired timed runs, using physical end walls and the firmware clock."""
import argparse
import json
import re
import time

import serial
from score_shuttle import Bench, LINE, OUT, save


def run(args):
    folder = OUT / time.strftime("lateral-%Y%m%d-%H%M%S")
    folder.mkdir(parents=True)
    rows = []
    settings = dict(item.split("=") for item in args.set)
    with serial.Serial(args.port, 115200, timeout=.035, write_timeout=.5) as uart, (folder/"uart.log").open("w") as log:
        b = Bench(uart, log)
        revision = ""
        try:
            revision = b.expect("shcheck", lambda s: re.fullmatch(r"SHCHECK SHUTTLE75R2[1-6]",s))
            if revision.endswith(("R24","R25","R26")):
                b.expect("health",lambda s:s.startswith("HEALTH "))
            imu = b.expect("imu", lambda s: s.startswith("IMU yaw_cdeg=") and int(s.split("age_ms=")[1].split()[0])<200)
            ref = args.ref if args.ref is not None else int(imu.split("yaw_cdeg=")[1].split()[0])
            config = dict(settings, ref=ref)
            b.apply(config, {})
            print(folder, revision, config, flush=True)
            save(folder/"setup.json",dict(revision=revision,settings=config))
            b.active = True
            b.send("beat")
            b.send("series10")
            b.wait_state(lambda: b.leg==0 and b.reason=="ROUND WAIT", 48)
            for pair in range(1,args.pairs+1):
                for attempt in range(3):
                    b.send(f"next {pair}")
                    try:
                        b.wait_state(lambda: b.leg>=2*pair-1,2.5)
                        break
                    except RuntimeError:
                        if b.state=="STOPPED" or attempt==2: raise
                b.wait_state(lambda: b.leg==2*pair and (b.reason=="ROUND WAIT" or b.state=="DONE"),55)
                for n in (2*pair-1,2*pair):
                    s = b.read_leg(n)
                    line = b.expect(f"lin {n}",lambda x: x.startswith(f"LIN {n} ") and LINE.fullmatch(x))
                    s["line_rms"],s["line_peak"],s["line_frames"] = map(int, LINE.fullmatch(line).groups()[1:])
                    pause = b.expect(f"pau {n}",lambda x: re.fullmatch(rf"PAU {n} \d+",x))
                    s["pauses"] = int(pause.split()[-1])
                    s["pass_motion"] = s["ms"]<=10000 and s["pauses"]<=1
                    rows.append(s)
                    print(n, "right" if s["dir"]==1 else "left", s["ms"],"ms",s["pauses"],"pauses, rms mm/peak yaw deg",s["line_rms"],s["yaw"]/100,flush=True)
                save(folder/"legs.json",rows)
        finally:
            b.active=False
            for _ in range(3):
                b.send("stop")
                time.sleep(.12)
            b.expect("status",lambda s:s.startswith(("SH STOPPED ","SH DONE ")))
            if b.state in ("DONE","STOPPED") and revision.endswith(("R24","R25","R26")):
                b.expect("health",lambda s:s.startswith("HEALTH "))


if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--pairs",type=int,choices=range(1,11),default=3)
    p.add_argument("--ref",type=int)
    p.add_argument("--port",default="COM18")
    p.add_argument("set",nargs="*")
    run(p.parse_args())

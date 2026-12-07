"""Supervise live lateral trials on the F407. Firmware performs each reversal."""
import argparse
import json
import math
import re
import statistics
import time
from pathlib import Path

import serial


DEFAULT = dict(speed=500, acc=470, dec=700, jerk=2800, linep=850, lined=360,
               dead=8, yawp=4000, yawd=440, velp=0, veli=0,nacc=175,njerk=1100,
               fronti=300,flank=24)
OUT = Path(__file__).resolve().parents[1] / "Build" / "Course" / "shuttle"
RESULT = re.compile(r"LEG (\d+) d=(-?1) ms=(\d+) v=(\d+) sd=(\d+) f=(\d+) y=(\d+) x=(\d+) low=(\d+) revs=(\d+) hold=(\d+) wall=(\d+) front=(\d+) mae=(-?\d+)")
FIELDS = "seq dir ms v sd normal yaw cross low reversals holds wall front front_mae".split()


def cost(legs):
    # Pair each left traverse with a right traverse. Penalize the worse side;
    # endpoint approaches and turnarounds are excluded from firmware speed RMS.
    scores = []
    for x in legs:
        scores.append(x["ms"]/1000 + .032*x["sd"] + .06*x["normal"] +
                      .045*x["cross"] + .018*x["yaw"] + .20*x["reversals"] +
                      3*x["holds"] + 4*x["low"] + .28*abs(x["wall"]-75)
                      + .28*abs(x["front"]-75) + .15*x["front_mae"])
    return .6*statistics.mean(scores) + .4*max(scores)


def proposals(base, rows, sweep):
    # Change a single knob per comparison. If the gyro or normal motion is
    # limiting, try damping first. Never propose a speed jump after a near hold.
    rough = any(r["holds"] for r in rows) or sum(r["low"] for r in rows)>1
    yaw = max(r["yaw"] for r in rows)>280
    if rough or yaw:
        menu=[("nacc",35,120,270),("lined",60,120,600),("fronti",100,100,800),
              ("yawd",55,200,700),("linep",100,500,1400),("njerk",220,650,2100),
              ("speed",-25,260,600),("yawp",-250,2800,5000)]
    else:
        menu=[("speed",35,350,620),("velp",65,0,300),("acc",60,360,800),
              ("lined",55,120,600),("dead",2,5,16),("veli",35,0,180),
              ("dec",55,480,880),("jerk",250,1600,4300)]
    for i in range(len(menu)):
        key,step,lo,hi=menu[(sweep+i)%len(menu)]
        val=max(lo,min(hi,base[key]+step))
        if val!=base[key]:
            return dict(base,**{key:val})
    return base.copy()


class Link:
    def __init__(self,port,log):
        self.port=port
        self.log=log
        self.buf=bytearray()
        self.beat=0.
        self.running=False
        self.last_rx=time.monotonic()
        self.last_tx=0.

    def send(self,command):
        time.sleep(max(0.,.085-(time.monotonic()-self.last_tx)))
        self.port.write((command+"\r\n").encode("ascii"))
        self.last_tx=time.monotonic()

    def poll(self):
        now=time.monotonic()
        if (OUT/"stop.flag").exists():
            raise KeyboardInterrupt
        if self.running and now-self.beat>.36:
            self.send("beat")
            self.beat=now
        waiting=self.port.in_waiting
        if waiting:
            self.buf.extend(self.port.read(waiting))
        else:
            time.sleep(.025)
        while b"\n" in self.buf:
            raw,_,tail=self.buf.partition(b"\n")
            self.buf=bytearray(tail)
            line=raw.decode("ascii","replace").strip()
            if line:
                self.log.write(f"{time.time():.3f} {line}\n")
                self.log.flush()
                if line.startswith("SH RUN ") or RESULT.fullmatch(line):
                    self.last_rx=now
                if self.running and line.startswith(("SH STOPPING","SH STOPPED","SH DONE","ARC110 READY")):
                    raise RuntimeError(line)
                yield line
        if len(self.buf)>2048:
            self.buf.clear()

    def expect(self,command,match,timeout=6):
        end=time.monotonic()+timeout
        resend=0.
        while time.monotonic()<end:
            if time.monotonic()>resend:
                self.send(command)
                resend=time.monotonic()+.85
            for line in self.poll():
                if match(line):
                    return line
        raise RuntimeError(f"No acknowledgement: {command}")

    def apply(self,profile,previous):
        for key,value in profile.items():
            if previous.get(key)!=value:
                self.expect(f"cfg {key} {value}",lambda s:s==f"CFG {key}={value}")


def run(port,reference):
    OUT.mkdir(parents=True,exist_ok=True)
    (OUT/"stop.flag").unlink(missing_ok=True)
    with serial.Serial(port,115200,timeout=.035,write_timeout=.4) as uart, (OUT/(time.strftime("%Y%m%d-%H%M%S")+".log")).open("a",encoding="utf8") as log:
        link=Link(uart,log)
        firmware=link.expect("shcheck",lambda x:x in tuple(f"SHCHECK SHUTTLE75R{r}" for r in range(15,21)))
        best=DEFAULT.copy()
        if firmware=="SHCHECK SHUTTLE75R20": best.update(velp=160,veli=80,leftff=60)
        if reference is not None:
            link.apply({"ref":reference},{})
        # Begin with the known baseline. Save observed best settings separately
        # so a future session can explicitly replay them without flashing.
        link.apply(best,{})
        trial=best.copy()
        score=math.inf
        sweep=0
        wanted=2  # the first right leg starts at the user's placement
        next_poll=0.
        next_status=0.
        group=[]
        outstanding={}
        try:
            link.running=True
            link.send("beat")
            link.send("shuttle")
            link.expect("status",lambda s:s.startswith("SH RUN "),8)
            print("SHUTTLE STARTED",flush=True)
            while True:
                if time.monotonic()-link.last_rx>5.0:
                    raise RuntimeError("Telemetry link lost")
                if time.monotonic()>next_status:
                    link.send("status")
                    next_status=time.monotonic()+1.25
                if time.monotonic()>next_poll:
                    link.send(f"leg {wanted}")
                    next_poll=time.monotonic()+.65
                for line in link.poll():
                    m=RESULT.fullmatch(line)
                    if m:
                        row=dict(zip(FIELDS,map(int,m.groups())))
                        if wanted<=row["seq"]<=wanted+4:
                            outstanding[row["seq"]]=row
                while wanted in outstanding:
                    row=outstanding.pop(wanted)
                    wanted+=1
                    print("RESULT",json.dumps(row),flush=True)
                    group.append(row)
                    if len(group)<4:
                        continue
                    value=cost(group)
                    # Full left/right replicates, finite in-band arrivals and
                    # measured motion in both directions are required to score.
                    measurable=all(r["v"]>0 and 70<=r["wall"]<=80 and 70<=r["front"]<=80
                                   and r["front_mae"]>=0 for r in group)
                    if measurable and value<score*.98:
                        best=trial.copy()
                        score=value
                        report=dict(parameters=best,cost=score,legs=group.copy())
                        dest=OUT/"best.json"
                        temp=dest.with_suffix(".tmp")
                        temp.write_text(json.dumps(report,indent=2),encoding="utf8")
                        temp.replace(dest)
                    candidate=proposals(best,group,sweep) if measurable else dict(best,speed=min(320,best["speed"]))
                    sweep+=1
                    summary=f"TUNE cost={value:.2f} best={score:.2f} next={candidate}"
                    print(summary,flush=True)
                    log.write(summary+"\n"); log.flush()
                    link.apply(candidate,trial)
                    trial=candidate
                    group=[]
                    # Adjustments may occur mid-leg. Exclude that leg and
                    # restart a complete L/R pair at the next even sequence.
                    wanted+=2 if wanted%2==0 else 1
                    outstanding={k:v for k,v in outstanding.items() if k>=wanted}
        finally:
            link.running=False
            for _ in range(3):
                link.send("stop")
                time.sleep(.08)


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--port",default="COM18")
    ap.add_argument("--reference",type=int,help="reuse an existing test heading in centidegrees")
    args=ap.parse_args()
    run(args.port,args.reference)

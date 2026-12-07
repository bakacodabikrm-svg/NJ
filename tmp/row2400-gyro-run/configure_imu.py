import re
import serial
import time
from pathlib import Path

logpath=Path("Build/can1-1mbit/r31.44-imu-230400.log")
with logpath.open("a",encoding="utf-8") as log, serial.Serial("COM20",115200,timeout=.06,write_timeout=1) as p:
    def read_command(command,duration=.5):
        print("> "+command,flush=True)
        log.write("> "+command+"\n")
        p.write(b"\r"+command.encode("ascii")+b"\r")
        p.flush()
        end=time.monotonic()+duration
        pending=bytearray()
        while time.monotonic()<end:
            pending.extend(p.read(p.in_waiting or 1))
        lines=pending.decode("ascii","replace").splitlines()
        response="\n".join(line for line in lines if line.strip())
        print(response,flush=True)
        log.write(response+"\n")
        log.flush()
        return response

    for _ in range(6):
        state=read_command("status")
        wheels=read_command("row220 can")
        arm=read_command("x5status")
        if (re.search(r"\b(?:ARC110|ROW220|ROWJOG) (?:READY|STOPPED|DONE)\b",state)
            and re.search(r"BASEWHEELS .*?rpm=0/0/0/0(?:\s|$)",wheels)
            and "SHUTTLE75R31.44-RIDGES" in arm and " arm=IDLE " in arm):
            break
    else:
        raise SystemExit("Could not verify idle R31.44")
    read_command("imu")
    result=read_command("imu baud 230400",4.2)
    if "IMUCFG BUSY" in result:
        read_command("row220 can",.3)
        result=read_command("imu baud 230400",4.2)
    frames=[]
    for _ in range(5):
        status=read_command("imu",.5)
        sample=re.search(r"^IMU .*?frames=(\d+).*?baud=230400 probe=(\d+) drops=(\d+) ore=(\d+) bad=(\d+)",status,re.M)
        if sample:
            frames.append(tuple(map(int,sample.groups())))
        if len(frames)>=2 and frames[-1][0]>frames[0][0]:
            break
    if "IMUCFG baud=230400 verified=1 save_sent=1" not in result:
        raise SystemExit("Configuration did not report success")
    if len(frames)<2 or frames[-1][0]<=frames[0][0] or frames[-1][1]!=1:
        raise SystemExit("Could not independently verify new angle frames")

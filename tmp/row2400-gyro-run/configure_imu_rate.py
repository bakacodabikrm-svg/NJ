import re
import serial
import time
from pathlib import Path

logpath=Path("Build/can1-1mbit/r31.45-imu-rate.log")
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
            and "SHUTTLE75R31.45-RIDGES" in arm and " arm=IDLE " in arm):
            break
    else:
        raise SystemExit("Could not verify idle R31.45")
    def sample():
        response=read_command("imu",.45)
        line=next((line for line in response.splitlines() if line.startswith("IMU ")), "")
        return {k:int(v) for k,v in re.findall(r"(\w+)=(-?\d+)",line)}

    before=sample()
    if before.get("baud")!=230400 or before.get("frames",0)==0 or before.get("dma_idle",0)==0:
        raise SystemExit("R31.45 DMA/IDLE baseline not verified")
    result=read_command("imu rate max",10.5)
    if "IMUCFG BUSY" in result:
        read_command("row220 can",.25)
        result=read_command("imu rate max",10.5)
    first=sample()
    time.sleep(5)
    last=sample()
    if first and last:
        elapsed=last["board_ms"]-first["board_ms"]
        fields=("frames","gyro_frames","drops","ore","bad","dma_idle","dma_errors","line_errors")
        summary={key:last[key]-first[key] for key in fields}
        summary.update(elapsed_ms=elapsed, angle_hz=round(summary["frames"]*1000/elapsed,2),
                       gyro_hz=round(summary["gyro_frames"]*1000/elapsed,2))
        print(summary)
        log.write(str(summary)+"\n")
    if "IMUCFG RATE VERIFIED" not in result:
        raise SystemExit("Highest valid rate was not saved")

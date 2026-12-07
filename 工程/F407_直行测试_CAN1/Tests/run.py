"""Run the straight-drive firmware logic with a simulated IMU and four CAN nodes."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
patrol = sys.argv[1:] in (["patrol"], ["ridge-tuning"], ["servo"])
if patrol:
    sources = [root / "App/Src" / f for f in ("motor_can.c", "base_bus.c", "nav.c", "wit_imu.c")]
    sources += [root / "Course" / f for f in ("arc_corner.c", "arc_entry.c", "arc_row.c",
                "row_patrol.c", "row_wire.c", "x5_station.c")]
    sources += [root.parent / "F407_Mango_Logic/wire.c", root / "Tests/test_row_patrol.c"]
elif sys.argv[1:] == ["rowwire"]:
    sources = [root / "Course/row_wire.c", root.parent / "F407_Mango_Logic/wire.c",
               root / "Tests/test_row_wire.c"]
elif sys.argv[1:] == ["eth"]:
    sources = [root / "Course/pick_eth_net.c", root / "Course/x5_station.c",
               root.parent / "F407_Mango_Logic/wire.c", root / "Tests/test_pick_eth.c"]
elif sys.argv[1:] == ["upper"]:
    sources = [root / "Tests/test_upper_pick.c"]
elif sys.argv[1:] == ["meter"]:
    sources = [root / "App/Src" / f for f in ("motor_can.c", "base_bus.c", "nav.c")]
    sources += [root / "Meter/meter_app.c", root / "Tests/test_meter.c"]
elif sys.argv[1:] in (["rows"], ["wall"]):
    target = sys.argv[1]
    sources = [root / "App/Src" / f for f in ("motor_can.c", "base_bus.c", "nav.c", "wit_imu.c")]
    sources += [root / target.capitalize() / f"{target}_app.c", root / "Tests" / f"test_{target}.c"]
elif sys.argv[1:] == ["x5"]:
    sources = [root / "Course/x5_station.c", root.parent / "F407_Mango_Logic/wire.c",
               root / "Tests/test_x5_station.c"]
elif not sys.argv[1:]:
    sources = sorted((root / "App/Src").glob("*.c")) + [root / "Tests/test_straight.c"]
else:
    sys.exit("usage: run.py [meter|rows|wall|x5|upper|eth|rowwire|patrol|ridge-tuning|servo]")
with tempfile.TemporaryDirectory(prefix="straight_can_") as temp:
    work = Path(temp)
    headers = list((root / "App/Inc").glob("*.h"))
    if patrol:
        # course_pick.h uses the same relative includes as the embedded build.
        mango = work / "F407_Mango_Logic"
        mango.mkdir()
        for header in ("pc_pick.h", "mission.h", "nav.h", "arms.h", "wire.h"):
            shutil.copy2(root.parent / "F407_Mango_Logic" / header, mango / header)
        work = work / "firmware" / "Course"
        work.mkdir(parents=True)
        headers += [root / "Course/course_app.c", root / "Rows/rows_laser.h", mango / "wire.h"]
        headers += list((root / "Course").glob("*.h"))
    if sys.argv[1:] == ["rowwire"]:
        headers += [root / "Course/row_wire.h", root.parent / "F407_Mango_Logic/wire.h"]
    if sys.argv[1:] == ["upper"]:
        headers += [root / "Course/upper_pick.c", root / "Course/upper_pick.h"]
    if sys.argv[1:] == ["eth"]:
        headers += [root / "Course/pick_eth_net.h", root / "Course/pick_eth_mac.h"]
    if sys.argv[1:] in (["x5"], ["eth"]):
        headers += [root / "Course/x5_station.h", root.parent / "F407_Mango_Logic/wire.h"]
    if sys.argv[1:] in (["rows"], ["wall"]):
        headers.extend((root / "Rows").glob("*.h"))
    if sys.argv[1:] == ["wall"]:
        headers.extend((root / "Wall").glob("*.h"))
    for p in [*sources, *headers]:
        shutil.copy2(p, work / p.name)
    exe = work / ("check.exe" if os.name == "nt" else "check")
    cc = shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
    zig = os.environ.get("ZIG") or shutil.which("zig")
    if cc or zig:
        compiler = [cc] if cc else [zig, "cc"]
        subprocess.run([*compiler, "-std=c11", "-Wall", "-Wextra", "-I.", *(p.name for p in sources),
                        "-lm", "-o", str(exe)], cwd=work, check=True)
    else:
        lcc = Path(os.environ.get("LCC_ROOT", "D:/MATLAB/R2024b/sys/lcc64/lcc64"))
        for p in sources:
            subprocess.run([lcc/"bin/lcc64.exe", "-noregistrylookup", "-I"+str(lcc/"include64"),
                            "-I.", p.name], cwd=work, check=True)
        subprocess.run([lcc/"bin/lcclnk64.exe", "-L"+str(lcc/"lib64"), "-subsystem", "console",
                        "-o", exe, *(p.stem+".obj" for p in sources)], cwd=work, check=True)
    args = sys.argv[1:] if sys.argv[1:] in (["ridge-tuning"], ["servo"]) else []
    subprocess.run([exe, *args], cwd=work, check=True)

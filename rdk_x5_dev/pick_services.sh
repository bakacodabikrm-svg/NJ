#!/bin/bash
# Run on the X5 as the user who owns ~/projects/mango_robot.
set -euo pipefail
base="$HOME/projects/mango_robot"
link="$base/pick_r31"
helper="$HOME/.local/libexec/mango-pick-services"
units="$HOME/.config/systemd/user"
camera=mango-right-camera.service
scout=mango-right-k1.service

camera_ready() {
    python3 - "$base/dual_camera/rgbd_status.json" <<'PY'
import json, struct, sys, time
from pathlib import Path
previous = None
for _ in range(100):
    try:
        report = json.loads(Path(sys.argv[1]).read_text())
        streams = report['streams']
        assert 0 <= time.time()-report['timestamp'] < 3
        assert len(streams) == 2 and {s['type'] for s in streams} == {'rgb','depth'}
        assert all(s['serial']=='AY4J53100HG' and s['stream_index']==1 and s['live'] for s in streams)
        ticks = []
        for kind in ('rgb','depth'):
            with open(f'/dev/shm/mango_yolo26_{kind}1.bin','rb') as fp:
                seq, stamp = struct.unpack('<Qd',fp.read(16))
            assert 0 <= time.monotonic()-stamp < .5
            ticks.append(seq)
        if previous and all(new > old for old,new in zip(previous,ticks)):
            sys.exit(0)
        previous = ticks
    except (OSError, ValueError, KeyError, TypeError, AssertionError, struct.error):
        previous = None
    time.sleep(.1)
sys.exit('Waiting for right camera RGB and depth')
PY
}

case "${1:-}" in
install)
    [[ -x "$link/run.sh" && -x "$link/bin/rgbd_preview" && -r "$link/.installed-package.sha256" ]]
    mkdir -p "$units" "$(dirname "$helper")"
    exec 9<"$base"; flock -x 9
    if [[ ! -f "$helper" || ! "$0" -ef "$helper" ]]; then
        install -m 755 -- "$0" "$helper.new"
        mv -Tf -- "$helper.new" "$helper"
    fi
    cat > "$units/$camera.new" <<'UNIT'
[Unit]
Description=Mango right RGB-D capture
StartLimitIntervalSec=0
[Service]
Type=exec
ExecStart=%h/.local/libexec/mango-pick-services serve-camera
ExecStartPost=%h/.local/libexec/mango-pick-services camera-ready
Restart=always
RestartSec=3
TimeoutStopSec=8
[Install]
WantedBy=default.target
UNIT
    cat > "$units/$scout.new" <<'UNIT'
[Unit]
Description=Mango F407 physical key listener for the right camera
Wants=mango-right-camera.service
After=mango-right-camera.service
StartLimitIntervalSec=0
[Service]
Type=exec
ExecStartPre=%h/.local/libexec/mango-pick-services camera-ready
ExecStart=%h/.local/libexec/mango-pick-services serve-scout
Environment=PYTHONUNBUFFERED=1
Restart=always
RestartSec=3
TimeoutStopSec=8
[Install]
WantedBy=default.target
UNIT
    mv -Tf -- "$units/$camera.new" "$units/$camera"
    mv -Tf -- "$units/$scout.new" "$units/$scout"
    systemctl --user daemon-reload
    sudo -n loginctl enable-linger "$(id -un)"
    systemctl --user enable "$camera" "$scout"
    ;;
camera-ready) camera_ready ;;
serve-camera|serve-scout)
    dir=$(realpath -e -- "$link")
    if [[ $1 == serve-camera ]]; then
        mode=camera
        existing=$(pgrep -u "$(id -u)" -x rgbd_preview || :)
    else
        mode=right-k1
        existing=$(pgrep -u "$(id -u)" -f '(^|/| )right_arm_scout\.py( |$)' || :)
    fi
    [[ -z "$existing" ]] || { echo "$mode already owned by PID $existing" >&2; exit 1; }
    exec 8>"${XDG_RUNTIME_DIR:?}/mango-$mode.lock"; flock -n 8
    exec "$dir/run.sh" "$mode" >>"$dir/$mode-service-${INVOCATION_ID:-$$}.log" 2>&1
    ;;
*) echo "Usage: $0 install | camera-ready | serve-camera | serve-scout" >&2; exit 2 ;;
esac

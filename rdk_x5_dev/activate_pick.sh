#!/bin/bash
# Used by deploy_pick.py --activate to replace the two field processes between runs.
set -euo pipefail
base="$HOME/projects/mango_robot"
cd "$base"
exec 9<"$base"
flock -x 9
new=$(realpath -e -- "${1:?release directory required}")
link="$base/pick_r31"
old=$(realpath -e -- "$link")
[[ -L "$link" && "$(dirname -- "$new")" == "$base" && "$(dirname -- "$old")" == "$base" ]]
[[ -x "$new/run.sh" && -x "$new/bin/rgbd_preview" && -f "$new/.installed-package.sha256" ]]

camera_unit=mango-right-camera.service
scout_unit=mango-right-k1.service
managed=false
if [[ "$(systemctl --user show "$scout_unit" -p LoadState --value 2>/dev/null || :)" == loaded ]]; then
    managed=true
    [[ "$(systemctl --user show "$camera_unit" -p LoadState --value)" == loaded ]]
fi
mapfile -t cameras < <(pgrep -u "$(id -u)" -x rgbd_preview || true)
mapfile -t scouts < <(pgrep -u "$(id -u)" -f '(^|/| )right_arm_scout\.py( |$)' || true)
[[ ${#cameras[@]} -le 1 && ${#scouts[@]} -le 1 ]] || { echo 'Multiple camera or scout processes' >&2; exit 1; }
camera=${cameras[0]:-}
scout=${scouts[0]:-}
if [[ -n "$camera" ]]; then
    [[ "$(readlink -f "/proc/$camera/exe")" == "$old/bin/rgbd_preview" ]] || { echo 'Camera belongs to another release' >&2; exit 1; }
fi
if [[ -n "$scout" ]]; then
    mapfile -d '' -t args < "/proc/$scout/cmdline"
    [[ "$(realpath -e -- "${args[1]}")" == "$old/right_arm_scout.py" ]] || { echo 'Scout belongs to another release' >&2; exit 1; }
fi
if "$managed"; then
    for item in "$camera_unit:${camera:-}" "$scout_unit:${scout:-}"; do
        pid=${item#*:}
        [[ -z "$pid" || "$(systemctl --user show "${item%%:*}" -p MainPID --value)" == "$pid" ]] ||
            { echo "Manual process $pid is outside the service; leave current release running." >&2; exit 1; }
    done
fi
if [[ "$new" == "$old" && -n "$camera" && -n "$scout" ]]; then
    echo "ACTIVE $new camera=$camera scout=$scout"
    exit 0
fi
if [[ -n "$scout" ]]; then
    scout_log=$(readlink -f "/proc/$scout/fd/1")
    [[ -f "$scout_log" ]] && tail -n 1 -- "$scout_log" | grep -q '^等待 F407 四向按键' ||
        { echo 'Current scout has not reported waiting for a key; installed version remains staged.' >&2; exit 1; }
fi

# A managed switch uses the same supervisor that owns restart and cold boot.
if "$managed"; then
    temp_link="$base/.pick-switch-$$"
    point_to() {
        ln -s -- "$(basename -- "$1")" "$temp_link" && mv -Tf -- "$temp_link" "$link"
    }
    restore_managed() {
        systemctl --user stop "$scout_unit" "$camera_unit" || :
        [[ ! -L "$temp_link" ]] || unlink "$temp_link"
        point_to "$old" || return 1
        if [[ -n "$camera" ]]; then systemctl --user start "$camera_unit"; fi
        if [[ -n "$scout" ]]; then systemctl --user start "$scout_unit"; fi
    }
    trap 'rc=$?; if ((rc)); then restore_managed || echo "Check previous services" >&2; fi' EXIT
    systemctl --user stop "$scout_unit" "$camera_unit"
    point_to "$new"
    systemctl --user start "$camera_unit" "$scout_unit"
    for ((i=0;i<100;i++)); do
        pid=$(systemctl --user show "$scout_unit" -p MainPID --value)
        if [[ "$pid" != 0 && -f "/proc/$pid/fd/1" ]] && grep -q '^等待 F407 四向按键' "/proc/$pid/fd/1"; then
            trap - EXIT
            echo "ACTIVE $new camera=$(systemctl --user show "$camera_unit" -p MainPID --value) scout=$pid"
            exit 0
        fi
        sleep .1
    done
    echo 'New scout did not announce readiness' >&2
    exit 1
fi

stop_pid() {
    local pid=$1
    [[ -n "$pid" && -e "/proc/$pid/exe" ]] || return 0
    kill -TERM "$pid" || return 1
    for ((i=0;i<80;i++)); do
        [[ -e "/proc/$pid/exe" ]] || return 0
        sleep .1
    done
    return 1
}
launch() {
    local dir=$1 mode=$2 log=$3
    (cd "$dir"; exec nohup ./run.sh "$mode") </dev/null >>"$log" 2>&1 9<&- &
    launched=$!
}
camera_live() {
    python3 - "$base/dual_camera/rgbd_status.json" <<'PY'
import json, struct, sys, time
from pathlib import Path
previous = None
for _ in range(100):
    try:
        streams = json.loads(Path(sys.argv[1]).read_text())['streams']
        assert len(streams) == 2 and {s['type'] for s in streams} == {'rgb', 'depth'}
        assert all(s['serial'] == 'AY4J53100HG' and s['stream_index'] == 1 and s['live'] for s in streams)
        ticks = []
        for kind in ('rgb', 'depth'):
            with open(f'/dev/shm/mango_yolo26_{kind}1.bin', 'rb') as frame:
                seq, stamp = struct.unpack('<Qd', frame.read(16))
            assert 0 <= time.monotonic() - stamp < .5
            ticks.append(seq)
        if previous and all(b > a for a, b in zip(previous, ticks)):
            sys.exit(0)
        previous = ticks
    except (OSError, ValueError, KeyError, AssertionError, struct.error):
        previous = None
    time.sleep(.1)
sys.exit('No new right camera RGB-D frames')
PY
}

new_camera= new_scout=
temp_link="$base/.pick-switch-$$"
rollback() {
    stop_pid "$new_scout" || return 1
    stop_pid "$new_camera" || return 1
    if [[ -n "$camera" && ! -e "/proc/$camera/exe" ]]; then launch "$old" camera "$old/right-camera-recovery.log"; fi
    if [[ -n "$scout" && ! -e "/proc/$scout/exe" ]]; then launch "$old" right-k1 "$old/right-k1-recovery.log"; fi
}
restore_on_failure() {
    local rc=$?
    if ((rc)); then rollback || echo 'Check the previous release processes' >&2; fi
    [[ ! -L "$temp_link" ]] || unlink -- "$temp_link"
    return "$rc"
}
trap restore_on_failure EXIT
stop_pid "$scout"
stop_pid "$camera"
launch "$new" camera "$new/right-camera-live.log"
new_camera=$launched
camera_live
[[ "$(readlink -f "/proc/$new_camera/exe")" == "$new/bin/rgbd_preview" ]]
scout_log="$new/right-k1-$(date +%s)-$$.log"
launch "$new" right-k1 "$scout_log"
new_scout=$launched
for ((i=0;i<100;i++)); do
    [[ -e "/proc/$new_scout/exe" ]] || exit 1
    if grep -q '^等待 F407 四向按键' "$scout_log"; then break; fi
    sleep .1
done
grep -q '^等待 F407 四向按键' "$scout_log"
ln -s -- "$(basename -- "$new")" "$temp_link"
mv -Tf -- "$temp_link" "$link"
trap - EXIT
echo "ACTIVE $new camera=$new_camera scout=$new_scout"

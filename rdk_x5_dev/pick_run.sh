#!/bin/bash
set -euo pipefail
root=$(cd -- "$(dirname -- "$0")" && pwd)
export PYTHONPATH="$root/deps${PYTHONPATH:+:$PYTHONPATH}"
capture_dir=${MANGO_CAPTURE_DIR:-$HOME/projects/mango_robot/dual_camera}
if [[ ${1:-} == camera || ${1:-} == dual-camera || ${1:-} == right-camera ]]; then
    mkdir -p -- "$capture_dir"
    cd -- "$capture_dir"
    if [[ $1 == dual-camera ]]; then
        exec env -u MANGO_PICK_FRONT MANGO_PICK_DUAL=1 "$root/bin/rgbd_preview" 640 480 640 480 30
    fi
    exec env -u MANGO_PICK_DUAL MANGO_PICK_FRONT=1 "$root/bin/rgbd_preview" 640 480 640 480 30
fi
if [[ ${1:-} == right-k1 ]]; then
    shift
    exec python3 "$root/right_arm_scout.py" --factory "$root/factory" --stream-map "$capture_dir/rgbd_status.json" --field-preview "$HOME/projects/mango_robot/field_preview" "$@"
fi
if [[ ${1:-} == row-scout ]]; then
    shift
    exec python3 "$root/row_scout.py" --factory "$root/factory" --stream-map "$capture_dir/rgbd_status.json" "$@"
fi
exec python3 "$root/rdk_pick.py" --factory "$root/factory" --stream-map "$capture_dir/rgbd_status.json" "$@"

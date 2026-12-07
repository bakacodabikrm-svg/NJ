#!/bin/bash
set -euo pipefail
cd -- "$(dirname -- "$0")"
root=$PWD
case "$(uname -m)" in aarch64|arm64) ;; *) echo "Requires RDK X5 aarch64" >&2; exit 2 ;; esac
python3 -c 'import sys; assert sys.version_info[:2] == (3, 10), sys.version'
sha256sum --quiet -c SHA256SUMS
sdk=${MANGO_ORBBEC_SDK:-$HOME/projects/mango_robot/dual_camera/sdk/OrbbecSDK_v1.10.37/SDK}
test -r "$sdk/include/libobsensor/ObSensor.hpp"
pkg-config --exists opencv4
mkdir -p bin
g++ -O2 -std=c++11 -pthread rgbd_preview.cpp -I"$sdk/include" -L"$sdk/lib" \
    -Wl,-rpath,"$sdk/lib" -lOrbbecSDK $(pkg-config --cflags --libs opencv4) -o bin/rgbd_preview.new
mv -f bin/rgbd_preview.new bin/rgbd_preview
if [[ ! -f deps/.complete ]]; then
    stage=$(mktemp -d "$root/deps-stage.XXXXXXXX")
    trap 'rm -rf -- "$stage"' EXIT
    python3 -m pip install --disable-pip-version-check --no-index --find-links "$root/wheels" \
        --target "$stage" --ignore-installed 'numpy==1.26.4' 'onnxruntime==1.20.1'
    touch "$stage/.complete"
    mv -T "$stage" deps
    trap - EXIT
fi
PYTHONPATH="$root/deps" python3 smoke.py

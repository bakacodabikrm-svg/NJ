#!/bin/bash
set -eu
cd /home/sunrise/projects/mango_robot/dual_camera
SDK="$PWD/sdk/OrbbecSDK_v1.10.37/SDK"
g++ -O2 -std=c++11 -pthread rgbd_preview.cpp -I"$SDK/include" -L"$SDK/lib" -Wl,-rpath,"$SDK/lib" -lOrbbecSDK $(pkg-config --cflags --libs opencv4) -o rgbd_preview

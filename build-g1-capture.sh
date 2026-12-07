#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
include=/opt/ros/noetic/include
lib=/opt/ros/noetic/lib/aarch64-linux-gnu
if [[ $(uname -m) != aarch64 || ! -r $include/librealsense2/rs.hpp || ! -r $lib/librealsense2.so ]]; then
    printf 'Нужны G1 ARM64 и штатные заголовки/библиотека librealsense2. См. README.\n' >&2
    exit 1
fi
nice -n 15 g++ -std=c++14 -O2 -I"$include" -L"$lib" -Wl,-rpath,"$lib" \
    capture.cpp -lrealsense2 -o capture_diagnostics

#!/usr/bin/env bash
# Build (có Gazebo) rồi chạy các kịch bản mô phỏng. Tham số: tên kịch bản (mặc định: tất cả).
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/jazzy/setup.bash
cmake -S . -B build -DDRONE_WITH_GZ=ON >/dev/null
cmake --build build -j"$(nproc)" >/dev/null
python3 tests/sim/run_scenarios.py "$@"

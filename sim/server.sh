#!/usr/bin/env bash
# Chạy server Gazebo không giao diện, ở trạng thái DỪNG, cho drone_sim bước.
# Hạt giống nhiễu cố định (GZ_SEED, mặc định 1) để chạy lại ra cùng kết quả.
# In PID nhóm tiến trình ra stdout; tắt bằng:  kill -- -<PID>
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
python3 sim/tools/gen_model.py >/dev/null
GZ_SIM_RESOURCE_PATH="$PWD/sim/models" setsid gz sim -s --seed "${GZ_SEED:-1}" sim/worlds/indoor.sdf >"${GZ_LOG:-/dev/null}" 2>&1 &
echo $!

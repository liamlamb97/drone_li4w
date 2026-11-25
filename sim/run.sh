#!/usr/bin/env bash
# Mở Gazebo có giao diện với phòng trong nhà và drone quad_x450.
# Dùng với drone_sim: KHÔNG bấm ▶, drone_sim tự bước thời gian (xem README.md).
# Thử quay motor bằng tay khi không chạy drone_sim (drone cất lên rồi trôi):
#   gz topic -t /quad_x450/command/motor_speed -m gz.msgs.Actuators -p 'velocity:[620,620,620,620]'
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
python3 sim/tools/gen_model.py >/dev/null
GZ_SIM_RESOURCE_PATH="$PWD/sim/models" exec gz sim sim/worlds/indoor.sdf "$@"

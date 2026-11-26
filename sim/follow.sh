#!/usr/bin/env bash
# Cho camera của Gazebo GUI bám theo drone. Chạy SAU khi đã mở sim/run.sh.
#   sim/follow.sh                 # mặc định: sau lưng 2.5 m, cao hơn 1.2 m
#   sim/follow.sh -4 0 2          # tự chọn độ lệch x y z (m, theo trục thế giới)
#   sim/follow.sh off             # thôi bám, xoay camera bằng chuột như thường
# Chỉ gửi lệnh tới giao diện Gazebo, không đụng drone hay phần cứng.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
MODEL=quad_x450

call() {  # call <service> <reqtype> <req>
  gz service -s "$1" --reqtype "$2" --reptype gz.msgs.Boolean --timeout 3000 --req "$3"
}

for _ in $(seq 30); do  # chờ GUI sẵn sàng (tối đa ~30 s)
  gz service -l 2>/dev/null | grep -qx /gui/follow && break
  sleep 1
done

if [[ "$1" == off ]]; then
  call /gui/follow gz.msgs.StringMsg 'data: ""'
  exit 0
fi

X=${1:--2.5}; Y=${2:-0}; Z=${3:-1.2}
call /gui/follow/offset gz.msgs.Vector3d "x: $X, y: $Y, z: $Z"
call /gui/follow gz.msgs.StringMsg "data: \"$MODEL\""

#!/usr/bin/env bash
# Cho camera của Gazebo GUI bám theo drone. Chạy SAU khi đã mở sim/run.sh.
#   sim/follow.sh                 # mặc định: sau lưng 2.5 m, cao hơn 1.2 m, luôn nhìn vào drone
#   sim/follow.sh -4 0 2          # tự chọn độ lệch x y z (m, theo trục thế giới)
#   sim/follow.sh -4 0 2 0.3      # tham số thứ 4: độ bám 0..1 (1 = dính chặt, nhỏ = mượt nhưng trễ)
#   sim/follow.sh off             # thôi bám, xoay camera bằng chuột như thường
# Mặc định của Gazebo là độ bám 0.01, rất trễ; script này đặt 1.0.
# Chỉ gửi lệnh tới giao diện Gazebo, không đụng drone hay phần cứng.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
MODEL=quad_x450

for _ in $(seq 30); do  # chờ GUI sẵn sàng (tối đa ~30 s)
  gz topic -l 2>/dev/null | grep -qx /gui/track && break
  sleep 1
done

pub() { gz topic -t /gui/track -m gz.msgs.CameraTrack -p "$1"; }

if [[ "$1" == off ]]; then
  pub 'track_mode: NONE'
  exit 0
fi

X=${1:--2.5}; Y=${2:-0}; Z=${3:-1.2}; GAIN=${4:-1.0}
pub "track_mode: FOLLOW_LOOK_AT,
     follow_target: {name: \"$MODEL\"}, follow_offset: {x: $X, y: $Y, z: $Z}, follow_pgain: $GAIN,
     track_target: {name: \"$MODEL\"}, track_offset: {x: 0, y: 0, z: 0}, track_pgain: $GAIN"
echo "camera bám $MODEL: lệch ($X, $Y, $Z) m, độ bám $GAIN"

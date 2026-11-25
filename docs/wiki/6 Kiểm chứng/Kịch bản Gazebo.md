---
tags:
  - drone_li4w
  - xong
  - kiemchung
---

# Kịch bản Gazebo

`tests/sim/run_scenarios.sh`: 13 kịch bản, ~4 phút. Lần chạy 2026-11-23: **13/13 PASS** (`logs/scenarios_full.txt`).

| Kịch bản | Kiểm gì |
|---|---|
| hover, alt_hold, ceiling, land | [[Điều khiển độ cao]] |
| step_roll, step_pitch, yaw | [[Điều khiển góc]], [[Rate PID]] |
| kill, imu_loss, motor_fail, arm_denied | [[Safety gate]], [[State machine]] |
| link_loss, range_loss | [[State machine]], [[Ước lượng độ cao]] |

Chạy bằng [[drone_sim]] + [[Kịch bản giả]].

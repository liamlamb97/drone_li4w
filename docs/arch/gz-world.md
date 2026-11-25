---
tags: [drone_li4w, arch]
---
# GzWorld (HAL Gazebo)

Nối dây Gazebo ↔ lõi: Truth.vel = R(q)·twist thân (M2), đồng bộ tem odometry/joint_state ≥ tem IMU (F10, chờ tối đa sim.truth_wait_s từ hal.conf — F17), FlowSource, lệnh ω = rpm·2π/60.

Đáp ứng: [[TC3]] [[TC4]] [[TC5]] [[TC6]] [[TC7]] [[RB1]] [[RB2]] [[RB5]]

File: src/hal/gz/gz_world.{hpp,cpp}, src/hal/interfaces.hpp

Chi tiết: [[architecture]] §2.3, §2.6

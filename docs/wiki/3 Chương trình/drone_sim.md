---
tags:
  - drone_li4w
  - xong
  - chuongtrinh
---

# drone_sim

Chạy [[Flight loop]] với [[Gazebo world]], bay bằng [[Tay cầm Linux]] hoặc [[Kịch bản giả]].

- `src/app/main_sim.cpp`; cần `-DDRONE_WITH_GZ=ON`.
- `build/drone_sim --joystick /dev/input/js0` hoặc `--scenario tests/sim/scenarios/<tên>.csv`.

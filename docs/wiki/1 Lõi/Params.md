---
tags:
  - drone_li4w
  - xong
  - loi
---

# Params

Mọi tham số một chỗ: `src/core/params.hpp`, ghi đè bằng `config/flight.conf`. Mỗi số có nhãn nguồn: `[chon]`, `[uoc_luong]`, `[chua_biet]`.

- Trục IMU `imu_axis_x/y/z` (mặc định 1, −2, −3): chưa kiểm X/Y trên chip thật ([[Việc chờ quyết định]]).
- Mô hình sim `sim/params.yaml` đang giả định 4S + cánh 10x4.5, lệch nhãn motor ([[Pin 3S hay 4S]]).
- Test: `test_config`.

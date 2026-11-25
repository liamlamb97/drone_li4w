---
tags:
  - drone_li4w
  - xong
  - phancung
---

# Pin 3S hay 4S

3S = 3 cell LiPo nối tiếp (~11.1 V), 4S = 4 cell (~14.8 V). **Đã chọn 3S** (2026-11-24) → cánh 1045 theo nhãn motor.

- Chọn xong: sửa `sim/params.yaml`, chọn cánh theo nhãn [[Motor 2212 920KV]], chỉnh lại `hover_thrust_guess` ([[Params]]).
- Còn phải làm: sửa mô hình sim sang 3S + 1045 và chạy lại [[Kịch bản Gazebo]].

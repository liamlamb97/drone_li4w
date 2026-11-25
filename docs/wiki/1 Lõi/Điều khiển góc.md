---
tags:
  - drone_li4w
  - xong
  - loi
---

# Điều khiển góc

Vòng ngoài: sai số góc → tốc độ quay đặt, chỉ P (`att_kp` 4.5 1/s, mặc định ArduPilot). Giới hạn 200 °/s.

- Code: `src/core/attitude_controller.{hpp,cpp}`; kiểm bằng kịch bản `step_roll`, `step_pitch` ([[Kịch bản Gazebo]]).
- Đặt mục tiêu cho [[Rate PID]].

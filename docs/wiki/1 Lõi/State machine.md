---
tags:
  - drone_li4w
  - xong
  - loi
---

# State machine

5 trạng thái: DISARMED → ARMED → FLYING → LANDING, và FAULT. KILL xét trước, lỗi sau, luật trạng thái cuối.

- Arm: giữ L2 + R2 1 s, cần trái ở giữa, đã hiệu chuẩn gyro, nghiêng < 10°.
- FAULT: nghiêng > 60° quá 0.1 s, mất IMU 20 ms. Mất tay cầm 0.5 s → LANDING. ARMED 5 s không cất cánh → tự disarm.
- Code: `src/core/flight_state_machine.{hpp,cpp}`; test `test_flight_state_machine`.
- Bài học: [[Arm xong tự disarm]].

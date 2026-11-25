---
tags:
  - drone_li4w
  - xong
  - loi
---

# Safety gate

Cổng duy nhất ra motor. Chỉ nó tạo được kiểu `SafeCommand`, nên trình biên dịch chặn mọi đường tắt. Lệnh NaN → motor = 0.

- Code: `src/core/safety_gate.{hpp,cpp}`; test `test_safety_gate`; kịch bản `kill`, `imu_loss`, `motor_fail`.
- Trên drone thật còn thiếu: ESC tự tắt khi mất lệnh ([[MotorSink ESC]]), công tắc cắt motor ([[6f Nguồn và công tắc]]).

---
tags:
  - drone_li4w
  - xong
  - loi
---

# Flight loop

Một chu kỳ 5 ms (200 Hz), chỉ một chỗ chặn: chờ mẫu IMU.

Thứ tự mỗi chu kỳ: [[Giao diện HAL]] đọc IMU → [[Estimator Mahony]] → [[Ước lượng độ cao]] → [[State machine]] (KILL xét trước) → [[Pilot mapper]] → [[Điều khiển độ cao]] + [[Điều khiển góc]] → [[Rate PID]] → [[Mixer Quad X]] → [[Safety gate]] → motor.

- Code: `src/core/flight_loop.{hpp,cpp}`
- Test: `test_flight_loop` ([[Unit test]])
- Chạy với IMU thật trong [[drone_pi]] (`jitter`), số đo ở [[Đo jitter trên Pi]].

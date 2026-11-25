---
tags:
  - drone_li4w
  - dang-lam
  - phancung
---

# IMU BNO055

IMU 9 trục Bosch, nối UART `/dev/ttyAMA3`. Dùng chế độ AMG (thô) vì chế độ fusion khoá băng thông gyro thấp.

- Nhiễu gyro khi đứng yên ~0.08–0.10 °/s; accel ≈ (−0.21, 0.32, −9.77): trục Z đúng.
- Còn phải kiểm dấu trục X/Y: chúc mũi xuống → accel x dương; nghiêng phải → accel y dương ([[Việc chờ quyết định]]).
- Driver: [[BNO055 UART]].

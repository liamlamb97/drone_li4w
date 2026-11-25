---
tags:
  - drone_li4w
  - xong
  - hal
---

# BNO055 UART

`ImuSource` thật: BNO055 qua `/dev/ttyAMA3` 115200, chế độ AMG, 200 Hz, đọc 18 byte từ 0x08.

- Gia tốc 16 g / 125 Hz, gyro 2000 °/s / 47 Hz. Đơn vị m/s² và rad/s. Đổi trục bằng `imu_axis_*` ([[Params]]).
- Mỗi byte yêu cầu gửi cách nhau 200 µs, mỗi lần đọc ~3.6 ms: [[Lỗi EE 07 của BNO055]].
- Code: `src/hal/linux/{bno055_imu,bno055_protocol,serial_port}.*`, `linux_clock.hpp`; test `test_bno055`.
- Phần cứng: [[IMU BNO055]]. Bước: [[6b BNO055 qua UART]].

---
tags:
  - drone_li4w
  - xong
  - hal
---

# Giao diện HAL

`src/hal/interfaces.hpp`: `ImuSource`, `RangeSource`, `PilotInput`, `MotorSink`, `Clock`. Lõi chỉ thấy các giao diện này, nên cùng một [[Flight loop]] chạy trong Gazebo và trên Pi.

Cài đặt: [[Gazebo world]], [[BNO055 UART]], [[Tay cầm Linux]], [[Kịch bản giả]]; còn thiếu [[VL53L1X ToF]], [[MotorSink ESC]].

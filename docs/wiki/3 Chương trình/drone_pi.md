---
tags:
  - drone_li4w
  - dang-lam
  - chuongtrinh
---

# drone_pi

Chương trình trên [[Raspberry Pi 4]], chưa có motor (lệnh motor bị bỏ).

- `drone_pi imu --seconds 20`: in accel/gyro FRD. Đặt phẳng: accel ≈ (0, 0, −9.8).
- `drone_pi jitter --seconds 60 --rt`: chạy [[Flight loop]] với [[BNO055 UART]], in phân bố chu kỳ ([[Đo jitter trên Pi]]).
- `src/app/main_pi.cpp`.

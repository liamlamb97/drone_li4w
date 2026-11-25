---
tags:
  - drone_li4w
  - xong
  - hal
---

# Tay cầm Linux

Đọc `/dev/input/js0` không chặn, mở lại khi rút ra. Tay cầm DragonRise `0079:181c`: L1 = KILL, L2 + R2 = arm.

- Code: `src/hal/linux/joystick.{hpp,cpp}`.
- Rủi ro cao: tay cầm không dây không báo mất sóng ([[Rủi ro]]).

---
tags:
  - drone_li4w
  - xong
  - phancung
---

# Raspberry Pi 4

Debian 13 aarch64, 4 nhân, g++ 14.2. Dự án ở `~/drone_li4w`, build `-DDRONE_WITH_GZ=OFF`.

- `--rt` cần `/etc/security/limits.d/99-drone.conf` (rtprio 90, memlock unlimited), đã tạo.
- `can0` qua MCP2515 đã bật (dùng được cho [[MotorSink ESC]] nếu chọn CAN).
- Đã bị sụt áp (`get_throttled` 0x50000) và rớt mạng một lần: [[Nguồn BEC]].
- Không đụng các dự án khác trên Pi.

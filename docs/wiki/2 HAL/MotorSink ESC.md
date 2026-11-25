---
tags:
  - drone_li4w
  - cho-quyet
  - hal
---

# MotorSink ESC

`MotorSink` thật: gửi 4 lệnh motor từ [[Safety gate]] tới 4 [[ESC B-G431B-ESC1]]. Chưa viết.

**Đã chọn CAN** (2026-11-24). Mạch ESC có sẵn transceiver CAN và điện trở 120 Ω bật/tắt bằng chân PC14. Firmware hiện tại không có CAN nên phải làm firmware mới. Các phương án đã cân nhắc:
- PWM: dùng firmware có sẵn, nếu nó nhận PWM ở TIM2 (đoán, chưa kiểm).
- UART: firmware gửi `DATA:` ra UART, chưa biết có nhận lệnh không.
- CAN: đúng thiết kế ban đầu (Pi đã có `can0` qua MCP2515), nhưng phải viết firmware ESC mới.

Đã chốt (2026-11-24, `docs/requirements.md`):
- Pi gửi **RPM**. Chiều quay và ID là tham số firmware, cả 4 ESC dùng chung một bản firmware.
- ESC gửi về RPM, dòng, áp pin và mã lỗi, khoảng 50 Hz.
- ESC tự dừng motor sau **50 ms** không nhận được lệnh.
- Ràng buộc: MCP2515 trên Pi chỉ hỗ trợ CAN 2.0 (tối đa 8 byte mỗi khung, 1 Mbps, 2 bộ đệm nhận), thạch anh 12 MHz. `can0` hiện chạy 125 kbit/s.
- FOC không cảm biến không giữ được tốc độ gần 0, nên giao thức cần trạng thái STOP riêng và một mức RPM tối thiểu khi đang arm. Bước: [[6e Lệnh motor qua ESC]].

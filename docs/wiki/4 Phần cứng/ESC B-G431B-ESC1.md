---
tags:
  - drone_li4w
  - cho-quyet
  - phancung
---

# ESC B-G431B-ESC1

4 mạch ST MB1419, chip STM32G431CB (128 KB flash), ST-LINK/V2.1 trên mạch. ESC = Electronic Speed Controller.

Firmware đọc từ ESC #1 (không ghi gì; RDP level 0):
- Sao lưu: `firmware_backup/esc_STLINK_SERIAL_20261124.bin`, sha256 `f7bd4c71…`.
- Bootloader UART (IAP) tự làm, 16 KB ở `0x08000000`.
- Chương trình ở `0x08004000`: ADC + TIM1 (giống FOC của MCSDK), TIM2 (có lẽ PWM vào), USART2 (`DATA:` 11 số), EXTI15_10 (có lẽ nút bấm). **Không có CAN.**
- Firmware do một đồng nghiệp làm. Chưa biết có mã nguồn không. 3 ESC còn lại chưa sao lưu.

Liên quan: [[MotorSink ESC]], [[Motor 2212 920KV]], [[6e Lệnh motor qua ESC]].

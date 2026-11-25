# Yêu cầu: bước 6e, lệnh motor qua ESC (CAN)

Ngày chốt: 2026-11-24. Yêu cầu chung của bộ điều khiển (vòng lặp, an toàn, tham số) nằm trong
`docs/design/controller_architecture.html`. File này chỉ ghi phần thêm cho bước 6e.

## Mục tiêu

- **Pi:** viết `MotorSink` thật. Mỗi chu kỳ 5 ms, gửi 4 lệnh motor lấy từ `SafetyGate` qua `can0` (MCP2515).
- **ESC:** viết firmware mới cho 4 mạch B-G431B-ESC1. Firmware nhận lệnh qua CAN, quay motor, tự tắt motor khi mất lệnh, và gửi dữ liệu đo về Pi.
- **Mô phỏng:** đổi mô hình sang pin 3S, cánh 1045.
- **Ngoài phạm vi:** bay thật, chỉnh PID cho drone thật, ToF (6d), BEC và công tắc cắt motor (6f).

## Yêu cầu hệ thống

| Mục | Đã chốt |
|---|---|
| Cơ cấu chấp hành | 4 × B-G431B-ESC1 (STM32G431CB, có CAN transceiver, điện trở 120 Ω bật bằng PC14), 4 × motor 2212 920KV |
| Pin, cánh | 3S, cánh 1045 (theo nhãn motor) |
| Giao tiếp | CAN. Pi dùng MCP2515 (`can0`, đã bật). Bitrate: chọn ở phần 2 |
| Lệnh xuống ESC | Tốc độ quay (RPM) |
| Chiều quay | Tham số trong firmware, mỗi ESC một giá trị. Cùng một bản firmware cho cả 4 ESC, chỉ khác ID và chiều quay |
| Dữ liệu ESC gửi về | RPM, dòng, áp pin, mã lỗi, khoảng 50 Hz |
| Tự tắt khi mất lệnh | 50 ms không nhận được lệnh hợp lệ thì dừng motor |
| Firmware ESC | Người dùng tự viết. Phần FOC sinh một lần bằng MC Workbench và Motor Profiler của ST (MCSDK) trên máy Windows của người dùng. Phần CAN, tự tắt và gửi dữ liệu viết, build và nạp trên Linux |
| Firmware cũ | Đã sao lưu ESC #1: `firmware_backup/esc_STLINK_SERIAL_20261124.bin` |
| Thiết bị Pi | Pi 4, `drone_pi --rt`, chu kỳ p99.9 5.6 ms |
| An toàn | Mọi lệnh đi qua `SafetyGate`. Nạp ESC hoặc chạy gì lên phần cứng đều phải hỏi người dùng từng lần. Thử motor trên bàn luôn tháo cánh |
| Nguồn thử trên bàn | **Chưa trả lời**: có nguồn DC giới hạn dòng không? |

## Tiêu chí hoàn thành

| Tiêu chí | Ngưỡng đo được | Bằng chứng | Kiểm offline được không? |
|---|---|---|---|
| Đóng gói và giải mã khung CAN | Đúng ID, đúng byte, đúng dải giá trị, cả hai chiều | Unit test (Pi và firmware) | Có |
| Pi gửi đủ nhịp | ≥ 199 khung/s, không mất khung trong 60 s | `candump` trên `vcan0` | Có |
| Lệnh KILL | Khung có lệnh 0 được gửi trong chính chu kỳ bấm KILL | Unit test, `candump` | Có |
| Không có đường gửi tắt | Chỉ `SafeCommand` mới tạo được khung CAN | Lỗi biên dịch, test | Có |
| Logic tự tắt của firmware | Lệnh dừng được phát sau 50 ms không có khung | Unit test phần logic thuần (build cho PC) | Có |
| ESC tự tắt thật | Motor dừng ≤ 50 ms (cộng thời gian hãm) sau khung cuối | Thử trên bàn, tắt chương trình đột ngột, tháo cánh | Không, người dùng thử |
| Đúng motor, đúng chiều | Lệnh M0…M3 quay đúng motor, đúng chiều theo bảng dấu mixer | Thử từng motor trên bàn, tháo cánh | Không, người dùng thử |
| Dữ liệu gửi về | Pi nhận RPM, dòng, áp của cả 4 ESC, khoảng 50 Hz | Log `drone_pi` | Một phần (`vcan0` với ESC giả) |
| Mô phỏng 3S + 1045 | 13/13 kịch bản PASS | `tests/sim/run_scenarios.sh` | Có |

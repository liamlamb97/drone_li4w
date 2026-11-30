# Giao thức CAN giữa Pi và ESC: DroneCAN

Trạng thái: **BẢN NHÁP v0.2 (2026-11-30)**, chờ đồng nghiệp viết firmware ESC xác nhận. Chưa có code nào theo bản này.
Thay cho v0.1 (giao thức riêng "phương án A"): ngày 2026-11-30 người dùng cho biết firmware ESC viết theo DroneCAN, bitrate khoảng 125 kbit/s.

DroneCAN (trước gọi là UAVCAN v0) là chuẩn mà ArduPilot và PX4 dùng. File này chỉ ghi **phần DroneCAN mà drone dùng** và những điều Pi giả định về ESC.

## 1. Lớp vật lý

| Mục | Giá trị |
|---|---|
| Khung CAN | CAN 2.0B, ID mở rộng 29 bit (DroneCAN bắt buộc), không dùng CAN FD |
| Bitrate | **125 kbit/s** theo firmware hiện tại. Nếu firmware cho chỉnh thì đề xuất 500 kbit/s, xem mục 5 |
| Điện trở đầu cuối | 120 Ω ở hai đầu bus: bo MCP2515 trên Pi và ESC xa nhất. Trên B-G431B-ESC1, điện trở bật bằng chân PC14, chỉ bật trên ESC cuối bus |
| Nút trên bus | Pi + 4 ESC |

## 2. Các message dùng

| Message | DTID | Chiều | Tần số | Số khung CAN |
|---|---|---|---|---|
| `uavcan.equipment.esc.RawCommand` | 1030 | Pi → cả 4 ESC (broadcast) | 200 Hz | 1 (4 × int14 = 7 byte + tail byte) |
| `uavcan.equipment.esc.Status` | 1034 | mỗi ESC → Pi | cần chốt, đề xuất 10–20 Hz mỗi ESC | 3 (14 byte + CRC 2 byte) |
| `uavcan.protocol.NodeStatus` | 341 | mọi nút, cả Pi | 1 Hz | 1 |

Nếu ESC chỉ nhận `esc.RPMCommand` (DTID 1031, int18 rpm) thì mỗi lệnh tốn 2 khung CAN, vì 4 × 18 bit = 9 byte. Bus 125 kbit/s sẽ chật hơn (mục 5).

### `RawCommand`: Pi gửi

- `cmd[i]` có kiểu int14, khoảng −8192…8191. Phần tử `i` là ESC có `esc_index = i`.
- Pi chỉ gửi giá trị từ 0 tới 8191, không dùng số âm (không quay ngược).
- `cmd = 0` nghĩa là motor dừng.
- Pi coi `cmd` là tỷ lệ ga, 8191 = 100 %. **Cần xác nhận:** firmware MCSDK đổi `cmd` thành tốc độ (RPM) hay thành mô-men / điện áp?

### `esc.Status`: ESC gửi

| Trường | Kiểu | Đơn vị | Pi dùng để |
|---|---|---|---|
| `error_count` | uint32 | | tăng lên → ghi log |
| `voltage` | float16 | V | ghi log, cảnh báo pin |
| `current` | float16 | A | ghi log |
| `temperature` | float16 | **Kelvin** (theo chuẩn DroneCAN) | ghi log |
| `rpm` | int18 | rpm | kiểm motor đã quay trước khi cất cánh |
| `power_rating_pct` | uint7 | % | ghi log |
| `esc_index` | uint5 | 0…3 | biết Status của ESC nào |

### `NodeStatus`

Pi đọc `health` của mỗi ESC: 0 OK, 1 WARNING, 2 ERROR, 3 CRITICAL. Pi tự gửi NodeStatus của chính nó 1 Hz.

## 3. Đánh số ESC

`esc_index` lấy theo mixer `src/core/mixer.hpp`, theo thứ tự của ArduPilot:

| `esc_index` | Motor trong mixer | Vị trí | Chiều quay |
|---|---|---|---|
| 0 | M0 | trước-phải | CCW |
| 1 | M1 | sau-trái | CCW |
| 2 | M2 | trước-trái | CW |
| 3 | M3 | sau-phải | CW |

Trên khung có một cánh tay dán nhãn "M1". Cần kiểm nhãn đó ứng với hàng nào ở bảng trên.

## 4. Hành vi ESC mà Pi giả định (cần xác nhận)

1. **Timeout:** không nhận `RawCommand` trong một khoảng thời gian (đề xuất 50 ms) thì dừng motor.
2. **Không tự chạy lại:** sau timeout, ESC chỉ chạy lại khi nhận lệnh `cmd = 0` trước. Như vậy motor không tự quay khi bus có lại.
3. **`cmd` nhỏ nhưng khác 0:** ESC giữ motor quay ở tốc độ thấp nhất ổn định, không dừng hẳn.
4. **Lỗi:** ESC dừng motor và báo `NodeStatus.health` từ ERROR trở lên.

### Pi xử lý thế nào

- **Mất tín hiệu ESC:** quá 3 s không có `NodeStatus` (mức DroneCAN quy định), hoặc quá 200 ms không có `esc.Status`, thì coi ESC đó mất.
- **Trước khi cất cánh:** cả 4 ESC phải có `health = OK` và báo `rpm > 0`.
- **ESC lỗi hoặc mất:** drone vào FAULT. Lúc đang bay có vào FAULT hay không vẫn chờ người dùng chốt.

## 5. Tải bus (tính ước lượng, chưa đo)

Một khung ID mở rộng 8 byte dài khoảng 131 bit, trường hợp xấu có thêm bit chèn thì khoảng 155 bit. Ở 125 kbit/s mỗi khung mất 1.05–1.24 ms.

| Tải mỗi giây | 125 kbit/s | 500 kbit/s |
|---|---|---|
| RawCommand 200 Hz (200 khung) | ~25 % | ~6 % |
| + Status 10 Hz × 4 ESC (120 khung) | **~40 %** | ~10 % |
| + Status 20 Hz × 4 ESC (240 khung) | **~55 %** | ~14 % |
| + Status 50 Hz × 4 ESC (600 khung) | **~100 %, không chạy được** | ~25 % |
| Dùng RPMCommand thay RawCommand | thêm ~25 % | thêm ~6 % |

NodeStatus không đáng kể (5 khung/s).

## 6. Cần đồng nghiệp xác nhận

1. Firmware nhận `RawCommand`, `RPMCommand`, hay cả hai? `cmd` của RawCommand đổi thành gì trong MCSDK: tốc độ, mô-men hay điện áp?
2. Node ID của mỗi ESC cố định (bao nhiêu), hay cấp động (dynamic node ID allocation)? Nếu cấp động thì Pi phải làm allocator.
3. `esc_index` đặt thế nào: tham số DroneCAN, hay ghi cứng trong firmware?
4. ESC gửi `esc.Status` bao nhiêu Hz? Có chỉnh được không?
5. Timeout lệnh là bao lâu, và sau timeout ESC có tự chạy lại không?
6. Bitrate có chỉnh được không? Có thì chạy 500 kbit/s được không?
7. ESC có cần `uavcan.equipment.safety.ArmingStatus` mới cho chạy không? Firmware của ArduPilot gửi message này.
8. Bản firmware DroneCAN đã nạp vào ESC chưa? Bản sao lưu từ ESC #1 ngày 2026-11-24 không có ngắt FDCAN, nên chắc là một bản khác.

# Giao thức CAN giữa Pi và ESC: phương án A

Trạng thái: **BẢN NHÁP v0.1 (2026-11-30)**, chờ người dùng và đồng nghiệp viết firmware ESC xác nhận. Chưa có code nào theo bản này.

## 1. Lớp vật lý

| Mục | Giá trị |
|---|---|
| Chuẩn | CAN 2.0A (classic CAN, ID 11 bit), không dùng CAN FD |
| Bitrate | **500 kbit/s**, sample point 87.5 % |
| Thứ tự byte | little-endian (STM32 và Pi đều là little-endian) |
| Điện trở đầu cuối | 120 Ω ở **hai đầu bus**: bo MCP2515 trên Pi và ESC xa nhất. Trên B-G431B-ESC1, điện trở đầu cuối bật bằng chân PC14. Mặc định để tắt, chỉ bật trên ESC ở cuối bus |
| Nút trên bus | Pi + 4 ESC. Không có thiết bị nào khác |

## 2. Danh sách khung

| ID | Chiều | Tần số | DLC | Nội dung |
|---|---|---|---|---|
| `0x100` | Pi → cả 4 ESC | 200 Hz (5 ms) | 8 | Lệnh RPM cho 4 motor |
| `0x181`…`0x184` | ESC 1…4 → Pi | 50 Hz mỗi ESC | 8 | Telemetry |

Số thứ tự ESC lấy theo mixer `src/core/mixer.hpp`. Mixer đánh số từ 0, theo thứ tự của ArduPilot:

| ESC | Motor trong mixer | Vị trí | Chiều quay |
|---|---|---|---|
| 1 | M0 | trước-phải | CCW |
| 2 | M1 | sau-trái | CCW |
| 3 | M2 | trước-trái | CW |
| 4 | M3 | sau-phải | CW |

Trên khung có một cánh tay dán nhãn "M1". Cần kiểm lại nhãn này ứng với ESC nào ở bảng trên trước khi lắp.

## 3. Khung lệnh `0x100`

Đọc 8 byte thành một số nguyên 64 bit little-endian `w`:

| Bit của `w` | Trường | Đơn vị / ý nghĩa |
|---|---|---|
| 0–13 | `rpm1` | RPM đặt cho ESC 1, 0…16383 rpm |
| 14–27 | `rpm2` | ESC 2 |
| 28–41 | `rpm3` | ESC 3 |
| 42–55 | `rpm4` | ESC 4 |
| 56–59 | `run` | bit 56 = ESC 1 … bit 59 = ESC 4. 1 = được chạy, 0 = dừng |
| 60–63 | `counter` | tăng 1 sau mỗi khung, quay vòng 0…15 |

Motor 2212/920KV chạy pin 3S có tốc độ không tải khoảng 10 000 rpm, nằm trong khoảng 14 bit.

Ví dụ, lấy RPM của ESC `n` (n = 1…4) trong C:
```c
uint64_t w; memcpy(&w, data, 8);
uint16_t rpm = (w >> (14 * (n - 1))) & 0x3FFF;
bool     run = (w >> (56 + n - 1)) & 1;
uint8_t  cnt = (w >> 60) & 0xF;
```

### Hành vi bắt buộc của ESC

1. **`run = 0`:** dừng motor và bỏ qua giá trị `rpm`.
2. **`run = 1` và `rpm < rpm_min`:** chạy ở `rpm_min`. Motor không được dừng khi đang bay chỉ vì lệnh RPM thấp. Giá trị `rpm_min` cần chốt, xem mục 6.
3. **Khung cũ:** khung có `counter` bằng khung trước thì coi như không nhận được.
4. **Timeout:** 50 ms không nhận được khung hợp lệ thì dừng motor và báo lỗi `CMD_TIMEOUT`.
5. **Không tự chạy lại:** sau timeout hoặc lỗi, ESC phải nhận ít nhất một khung có `run = 0` thì mới chạy lại khi `run = 1`. Như vậy motor không tự quay khi bus có lại.
6. **Lúc khởi động:** ESC ở trạng thái dừng cho tới khi gặp quy tắc 5.

## 4. Khung telemetry `0x180 + n`

**Thời điểm gửi:** ESC `n` gửi telemetry ngay sau khi nhận khung lệnh có `counter % 4 == n - 1`.
- Mỗi khung lệnh chỉ làm đúng một ESC trả lời, nên mỗi ESC trả lời 50 Hz.
- Các ESC trả lời lệch nhau 5 ms, không bao giờ trả lời cùng lúc. MCP2515 trên Pi chỉ có 2 bộ đệm nhận nên cần điều này.

| Byte | Trường | Kiểu | Đơn vị |
|---|---|---|---|
| 0–1 | `rpm_meas` | uint16 | rpm đo được |
| 2–3 | `vbus` | uint16 | mV |
| 4–5 | `current` | int16 | 10 mA (±327 A) |
| 6 | `temp` | uint8 | °C, lấy nhiệt độ cao nhất của MOSFET và MCU |
| 7, bit 0–3 | `state` | 0 = STOP, 1 = STARTING, 2 = RUNNING, 3 = FAULT | |
| 7, bit 4–7 | `fault` | mã lỗi, xem bảng dưới | |

| `fault` | Ý nghĩa |
|---|---|
| 0 | không lỗi |
| 1 | `CMD_TIMEOUT`: quá 50 ms không có lệnh |
| 2 | quá dòng |
| 3 | áp quá cao hoặc quá thấp |
| 4 | quá nhiệt |
| 5 | khởi động hỏng hoặc motor bị kẹt |
| 6–15 | dự phòng / lỗi nội bộ khác |

### Pi dùng telemetry để làm gì

- **Trước khi cất cánh:** chỉ cho cất cánh khi cả 4 ESC báo `state = RUNNING`.
- **Mất telemetry:** một ESC không gửi telemetry quá 100 ms (5 khung liên tiếp) thì coi là lỗi ESC.
- **ESC lỗi:** ESC báo `state = FAULT`, hoặc bị coi là lỗi theo dòng trên, thì drone vào FAULT. Trong lúc bay có vào FAULT hay không vẫn chờ người dùng chốt (thay đổi thiết kế số 4).

## 5. Tải bus (tính ước lượng, chưa đo)

Mỗi khung 8 byte dài khoảng 135 bit, đã tính cả bit chèn (stuffing) trong trường hợp xấu.

| Bitrate | Thời gian 1 khung | Tải với 400 khung/s |
|---|---|---|
| 125 kbit/s | 1.08 ms | ~43 % |
| 250 kbit/s | 0.54 ms | ~22 % |
| **500 kbit/s** | 0.27 ms | **~11 %** |

## 6. Cần đồng nghiệp xác nhận

1. Firmware MCSDK có nhận lệnh tốc độ (RPM) ở 200 Hz được không? Có dốc tăng tốc (ramp) không, và ramp dài bao lâu?
2. Giá trị `rpm_min` khi `run = 1`. Gợi ý: tốc độ thấp nhất mà motor vẫn quay ổn định theo Motor Profiler.
3. Khi `run = 0` thì motor thả trôi (coast) hay hãm (brake)?
4. Timeout 50 ms có được không?
5. Các ngưỡng quá dòng, áp và nhiệt mà firmware dùng.
6. Đo được dòng và nhiệt không? Không đo được thì gửi 0 và ghi rõ.

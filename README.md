# drone_li4w

Bộ điều khiển bay quadcopter viết từ đầu bằng C++17, để học cách điều khiển drone.
Mục tiêu hiện tại là chạy trên Raspberry Pi 4 với IMU BNO055. Trước đó, toàn bộ được
kiểm tra trong Gazebo.

Thiết kế (sơ đồ, công thức, an toàn, tham số): `docs/design/controller_architecture.html`.
Bản đồ hệ thống dạng Obsidian (graph view, tiến độ, việc chờ quyết định): mở `docs/wiki/` làm vault,
bắt đầu từ note `Drone li4w`.

## Build và test (laptop)

```bash
source /opt/ros/jazzy/setup.bash          # chỉ để có Gazebo / gz-transport
cmake -S . -B build -DDRONE_WITH_GZ=ON
cmake --build build -j
ctest --test-dir build                     # unit test, vài giây, không cần Gazebo
tests/sim/run_scenarios.sh                 # 13 kịch bản bay trong Gazebo, ~4 phút
tests/sim/run_scenarios.sh step_roll yaw   # chỉ chạy vài kịch bản
```

Thêm `-DDRONE_SANITIZE=ON` để build với AddressSanitizer + UBSan.

## Bay trong Gazebo

drone_sim tự bước thời gian của Gazebo, nên server phải ở trạng thái **dừng**:

```bash
sim/run.sh                                 # mở Gazebo có giao diện, ĐỪNG bấm ▶
build/drone_sim --joystick /dev/input/js0  # cửa sổ khác: bay bằng tay cầm, đúng thời gian thực
build/drone_sim --joystick /dev/input/js0 --config config/manual.conf  # bay chậm hơn: nghiêng tối đa 12°
sim/follow.sh                              # cửa sổ khác: camera bám theo drone (sau lưng 2.5 m, cao 1.2 m)
python3 tools/joy_view.py                  # cửa sổ nhỏ hiện cần và nút tay cầm (luôn nằm trên cùng)
sim/follow.sh -4 0 2                       # đổi độ lệch camera x y z (m);  sim/follow.sh off  để thôi bám
build/drone_sim --scenario tests/sim/scenarios/step_roll.csv   # hoặc chạy một kịch bản
python3 tools/plot_log.py logs/sim_<ngày_giờ>.csv               # vẽ log ra PNG
```

Tay cầm, Mode 2:

| Điều khiển | Việc |
|---|---|
| Để drone đứng yên 2 s | Hiệu chuẩn gyro (bắt buộc trước khi arm) |
| Giữ L2 + R2 trong 1 s, cần trái ở giữa | Arm / disarm |
| Cần trái lên quá nửa (khi đã arm) | Cất cánh |
| Cần trái lên / xuống | Bay lên / xuống, tối đa 1 / 0.7 m/s. **Thả cần thì đứng yên ở độ cao đó** |
| Giữ cần trái xuống tới khi chạm đất | Đáp: motor về chạy không tải, 5 s sau tự disarm |
| Cần trái trái / phải | Quay yaw |
| Cần phải | Nghiêng roll / pitch, tối đa 30° |
| L1 | **KILL**: tắt motor ngay |

Cách gán trên đã ghi từ tay cầm DragonRise `0079:181c` (L1 = button6, L2 = button8,
R2 = button9). Tay cầm khác thì sửa trong `config/flight.conf`.

## Trên Raspberry Pi (chưa có motor)

```bash
cmake -S . -B build -DDRONE_WITH_GZ=OFF && cmake --build build -j4 && ctest --test-dir build
build/drone_pi imu --seconds 20             # in accel/gyro FRD; đặt phẳng: accel ≈ (0, 0, -9.8)
build/drone_pi jitter --seconds 60 --rt     # chạy FlightLoop với IMU thật, in phân bố chu kỳ
```

`drone_pi` không có MotorSink thật: lệnh motor bị bỏ. `--rt` cần
`/etc/security/limits.d/99-drone.conf` (`li4w - rtprio 90`, `li4w - memlock unlimited`).

Đo ngày 2026-11-24, 60 s, BNO055 qua `/dev/ttyAMA3`:

| | chu kỳ p99.9 | chu kỳ max | > 10 ms |
|---|---|---|---|
| rảnh, ưu tiên thường | 5.64 ms | 6.34 ms | 0 |
| tải 3 nhân, ưu tiên thường | 8.34 ms | 11.45 ms | 3 |
| tải 3 nhân, `--rt` | 5.56 ms | 6.29 ms | 0 |

BNO055 qua UART trả `EE 07` khi các byte yêu cầu đến liền nhau, nên mỗi byte được gửi cách nhau 200 µs
(`src/hal/linux/bno055_imu.cpp`).

## Thư mục

| Đường dẫn | Nội dung |
|---|---|
| `src/core/` | Lõi thuật toán, C++ thuần: Mahony, PID, giữ độ cao, mixer, state machine, cổng an toàn |
| `src/hal/` | Phần cứng: Gazebo (`gz/`: IMU, ToF giả lập, motor), tay cầm Linux (`linux/`), kịch bản test (`fake/`) |
| `src/app/` | Config, log, chương trình `drone_sim` |
| `config/flight.conf` | Ghi đè tham số; mặc định và nguồn gốc ở `src/core/params.hpp` |
| `sim/` | Mô hình quad_x450 sinh từ `params.yaml`, world, kiểm tra mô hình |
| `tests/unit/` | Unit test (GoogleTest) |
| `tests/sim/` | Kịch bản Gazebo và script chấm điểm |

## Giới hạn đã biết

- **Độ cao cần ToF nhìn xuống** (VL53L1X, tới ~4 m). Gazebo giả lập ToF bằng độ cao thật cộng nhiễu,
  không có lỗi thật như sàn bóng, thảm đen, nắng. Drone thật phải gắn cảm biến này. Trần 2.5 m.
  Mất ToF quá 0.3 s khi bay thì drone hạ hở vòng 5 s rồi tắt.
- **Không giữ vị trí:** drone trôi ngang theo độ nghiêng còn sót; phi công phải bù.
- **Accel không thấy độ nghiêng khi bay** (lực đẩy luôn dọc trục thân). Vì vậy khi bay
  estimator tin gyro (`mahony_kp_flight` thấp), và bias gyro phải hiệu chuẩn trước khi arm.
- **Tay cầm không dây** không gửi gì khi đứng yên, nên chưa chắc phát hiện được mất sóng.
  Bay tự do phải dùng RC có failsafe.
- Bản chạy trên Pi (BNO055 UART, ToF I2C, motor CAN) chưa viết, chờ chọn motor / ESC.

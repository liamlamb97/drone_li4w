---
tags: [drone_li4w, arch]
---
# Kiến trúc: mô phỏng v2 (3S, trễ ESC, lực cản, giữ vị trí)

Ngày: 2026-11-25. Trạng thái: **thiết kế** (vòng 5 của Cổng 2: đã sửa F24, F25 theo cách người dùng chốt, và K1, K2, K4; xem §14d. Lỗ AT3 ở độ cao thấp bịt bằng bộ phát hiện bước nhảy người dùng chọn, 2026-11-26; xem §14e). Vòng 4 đã sửa F19–F23; F23 theo phương án a người dùng chọn: hiệu chuẩn bias flow trên đất. Vòng 3 đã sửa F12–F18; F13 theo quyết định của người dùng ở goal §7. Nhánh `bs/sim-v2`, đối chiếu code ở commit `7daf561`.

Đáp ứng: [[TC1]] [[TC2]] [[TC3]] [[TC4]] [[TC5]] [[TC6]] [[TC7]] [[TC8]] [[TC9]] [[RB1]] [[RB2]] [[RB3]] [[RB4]] [[RB5]] [[RB6]] [[AT1]] [[AT2]] [[AT3]] [[AT4]]

Thước đo: [[goal]] (đã khoá). Số đo thật: `docs/probes.md` (M1–M3). Bản chấm các vòng: [[arch-review]]. Ghi chú từng khối: `docs/arch/*.md`.

Coder chỉ cần đọc file này và `docs/goal.md`. Mọi chữ ký dưới đây là hợp đồng cho phần 4.

---

## 0. Tóm tắt phương án và lý do chọn

Nền là **ứng viên A**. Thêm các khối B đã chỉ định (G1–G7, G8–G10), và sửa đủ F1–F25 của bốn vòng chấm (§14–§14d), cộng lỗ d nhỏ tự tìm (§14e).

Lõi (`src/core/`, thuần C++17, không gz) có thêm 5 khối nhỏ:
- `NavEstimator`: lọc bù bậc 2 mỗi trục ngang (vận tốc, bias accel), vị trí = ∫v. Có thêm **phương sai vận tốc `P_v`**, nên cổng loại mẫu là **NIS** theo phương sai. Có `flow_min_updates`, **khoá khi gặp rác** (G4, F5), **khoá khi mất flow quá 1 s lúc bay** (F25), và **khoá khi tốc độ ảnh nhảy bước** giữa hai mẫu liền nhau (rad/s, không phụ thuộc d) hoặc khi flow có lại sau khoảng trống lúc bay thấp (§14e).
- `FlowBiasCalibrator` (thành viên của `NavEstimator`): **hiệu chuẩn bias optical flow khi drone đứng yên trên đất**, giống hiệu chuẩn gyro, và chỉ sau khi gyro đã hiệu chuẩn (F24). Trung bình flow đã bù quay trong `flow_cal_s` = 20 s, trừ đi khi bay (F23).
- `PositionController`: P vị trí → PI vận tốc → gia tốc đặt → roll/pitch đặt, với ba pha Move / Brake / Hold.
- `SetpointBlender`: chuyển góc đặt mượt khi đổi chế độ, theo hai điều kiện "giật" người dùng chốt (TC9, F13).
- `thrust_to_rpm()`: đường đổi lực đẩy → RPM duy nhất. `SafetyGate` gọi nó và đặt kết quả vào `SafeCommand::rpm()` (G9, RB5).

Chế độ `FlightMode {Angle, PosHold}` là trạng thái con của FLYING trong `FlightStateMachine`. Rời FLYING thì về Angle (G6).

Phía mô phỏng giữ vật lý thật. Không chỉnh số vật lý để vừa tiêu chí.
- **Lực cản thân**: plugin gz-sim `drone::BodyDrag`, tính trong vòng vật lý 1 kHz (G1). Đường wrench từ HAL bị bỏ hẳn, vì M1 đo thấy lực cộng dồn.
- **Trễ ESC**: dùng chính bộ lọc bậc 1 của `MulticopterMotorModel`, đặt `timeConstantUp = timeConstantDown = esc.tau_s` (G2).
- **RPM thật cho TC3**: đọc từ `JointStatePublisher`, rồi nhân lại hệ số `rotorVelocitySlowdownSim` (M3).
- **Optical flow giả**: `FlowSim` thuần trong `src/hal/gz/`. Có lượng tử hoá mang phần dư, nhiễu, bias, sai tỉ lệ và trễ (G8). Dùng twist thân FLU như M2 đã đo.
- **Vận tốc thật để chấm**: `Truth.vel = R(q)·twist_thân` (M2).

**Lý do chọn A.** Ở vòng 1, A có 15 ✅ còn B có 12 ✅. A giữ vật lý thật: CdA 0.04 m², không có lực cản tuyến tính giả, phòng 300 m. A cũng đã có sẵn ngân sách cho TC6. Lỗi ❌ duy nhất của A (TC4, lực cản qua wrench) sửa được bằng cách thay nguyên khối, lấy plugin của B.

### 0.1 Ứng viên đã loại: B

| Lý do | Chi tiết |
|---|---|
| Chỉnh vật lý để vừa tiêu chí | `drag.linear` k1 = 0.7 N·s/m, mà chính B ghi là "lớn hơn thực tế 2–3 lần, để vừa phòng 40 m". Lực cản giả này tự phanh hộ, làm TC6 và TC7 dễ một cách giả tạo, và trái ưu tiên "khớp phần cứng thật" |
| Sai hệ twist (M2) | `Truth::vel` và `FlowTruth.v_ned` lấy thẳng twist ở hệ thân. Các bộ chấm TC4–TC7 sẽ sai hệ khi yaw ≠ 0 |
| Đọc `motor_speed/<i>` (M3) | Topic này không tồn tại, nên TC3 không có số đo |
| Đường lui wrench từ HAL | M1 đo thấy wrench persistent cộng dồn, nên đường này sai |
| TC5 "chỗ thả" bị nới | Lấy gốc ở `t_sw + 1 s` |
| `--esc-step` | Lái motor bằng `SafetyGate::apply(Flying)` mà bỏ qua FSM, tức là không có luật KILL |
| TC6 | Không có ngân sách quãng dừng. Chốt điểm giữ ở 0.3 m/s với `pos_kp` 0.5 nên vọt ngược sát 0.3 m |

### 0.2 Đã ghép từ B

| # | Phần lấy từ B | Đặt ở đâu trong file này | Ghi chú |
|---|---|---|---|
| G1 | Plugin `drone::BodyDrag` (`ISystemConfigure` + `ISystemPreUpdate`, `Link::AddWorldForce`, `EnableVelocityChecks`) | §2.4, §4.5 | Công thức lực là của A (CdA bậc 2). Không có k1 |
| G2 | Trễ ESC bằng `timeConstantUp/Down = esc.tau_s` của `MulticopterMotorModel` | §2.5, §4.4 | Bỏ `EscLag` của A |
| G3 | Hồi quy `ln(1−y)` trên y ∈ [0.1, 0.9] | §7.1, §8 `esc_step` | Từ vòng 3 chỉ để chẩn đoán; chấm bằng t₆₃ trực tiếp (F15) |
| G4 | Cổng NIS theo phương sai, `flow_min_updates`, `σ_v` tối đa | §2.8, §4.2 | Làm trên bộ lọc bù của A bằng đệ quy `P_v`. Thêm **khoá khi gặp rác** để rác hằng số không tự lọt lại (B không có) |
| G5 | Kịch bản `flow_garbage` (fault 2, fault 3), `kill_poshold`, `link_loss_poshold` | §8 | Fault 3 tách thành kịch bản riêng `flow_lowq` |
| G6 | Rời FLYING thì `mode = Angle`. LANDING → FLYING về Angle | §2.11, §3.3 | Bỏ việc A giữ PosHold qua LANDING và chọn trước ở ARMED |
| G7 | Lint nhãn nguồn `check_param_sources.py` | §2.7, §6 | Chỉ nhận đúng 3 nhãn của RB4 (B nhận 6) |
| G8 | Mô hình flow có `bias_rad_s`, `scale_err`, `latency_s` | §2.6, §4.1 | Kèm lịch sử gyro để bù quay đúng cửa sổ của mẫu |
| G9 | `SafeCommand::rpm()` tính trong `SafetyGate` | §2.2 | RB5 được ràng buộc bằng kiểu |
| G10 | `test_poshold_closed_loop` ngoài Gazebo | §8.2 | Chỉnh PID trước khi tốn thời gian Gazebo |

**Không ghép:** `--esc-step`, `drag.linear` k1, phòng 40 m, đường lui wrench, gốc TC5 ở `t_sw + 1 s`, nhãn nguồn ngoài 3 nhãn.

### 0.3 Nhận xét của người dùng

`docs/obs/nhan-xet.md` vẫn chưa có ý nào (đọc lại ở vòng 5, chỉ có tiêu đề), nên không có gì để trả lời. File đó không bị sửa. Quyết định F23 (phương án a) người dùng đưa qua kiến trúc sư trưởng, ghi ở §14c. Cách sửa F24, F25 người dùng chốt cũng qua kiến trúc sư trưởng, ghi ở §14d.

---

## 1. Các quyết định

| Quyết định | Chọn | Lý do | Bỏ qua |
|---|---|---|---|
| Ước lượng ngang | Lọc bù bậc 2 mỗi trục (v̂, b̂), p̂ = ∫v̂, cộng phương sai `P_v` cho cổng NIS | Cùng kiểu với `AltitudeEstimator`, khoảng 80 flop mỗi chu kỳ, dễ unit test. `P_v` cho cổng có nghĩa thống kê (G4) | Kalman 3 trạng thái của B: tương đương ở TC5, nhưng nhiều số hơn để chỉnh |
| Bias optical flow | Hiệu chuẩn trên đất khi đứng yên (DISARMED hoặc ARMED, **gyro đã hiệu chuẩn** (`gyro_cal_.ready()`, F24) và yên, ToF trong tầm), trung bình cộng đơn giản của tốc độ ảnh đã bù quay trong `flow_cal_s` = 20 s; trừ đi khi bay; kẹp tính hợp lý `flow_bias_max_rad_s` (F23, người dùng chọn phương án a) | Bias 0.003 rad/s không trừ thì TC5 vượt 0.3 m (§7.2). Trên đất v thật = 0, nên trung bình chính là bias, chỉ dùng cảm biến giả (RB2). Cửa sổ ngắn thì nhiễu còn sót lớn hơn cả bias (§4.2) | Ước lượng bias trong lúc bay (không quan sát được khi chỉ có một cảm biến vận tốc); hạ `flow.bias_rad_s` (chỉnh mô hình cho vừa, cấm) |
| Mất flow lâu khi bay | Đang FLYING/LANDING mà quá `flow_silence_lock_s` = 1 s không nhận mẫu nào (theo `last_fix_t_`) thì **khoá tới lần arm sau**, như khoá vì rác (F25, người dùng chốt) | Im lặng dài làm `P_v` lớn, cổng NIS rộng ra, rác +2.5 rad/s lọt qua sau ≈ 4.5 s ở d = 1.1 m. Khoá theo thời gian không phụ thuộc d | Tách `P_v` của cổng khỏi bộ lọc; siết `valid` sau khi nhận lại |
| Rác flow ở d nhỏ | Bộ phát hiện bước nhảy: hai mẫu liền nhau lệch > `flow_jump_max_rad_s` = 1.25 rad/s (đã bù quay) → khoá `Jump`; khi bay, flow có lại sau khoảng trống ở d < 0.8 m → khoá `LowGap`; tới lần arm sau (§14e, người dùng chọn) | Cổng NIS tính m/s nên rác 2.5 rad/s chỉ còn 2.5·d m/s ở thấp. Tính bằng rad/s thì bước rác không co theo d, còn chuyển động thật bị vật lý chặn (bảng §4.2) | Sàn độ cao cho R1 (xung đột `pos_hold`); hạ `flow_silence_lock_s` (không bịt lỗ không im lặng); bộ dự đoán tốc độ ảnh từ accel (thêm nhiều số [uoc_luong], để ở §15.10 nếu cần) |
| Hệ toạ độ ngang | Hệ L = NED xoay theo yaw Mahony, gốc ở lúc reset | Không có la bàn. Hệ tự nhất quán | — |
| Điều khiển ngang | P vị trí → PI vận tốc → a đặt → (φ, θ) đặt | Ra đúng `(roll_sp, pitch_sp)` mà `AttitudeController` đang nhận | Điều khiển vector lực đẩy |
| Dừng khi thả cần | Move → Brake → Hold, chốt p đặt khi \|v̂\| < 0.2 m/s | Ngân sách TC6 ở §4.3 | Chốt ngay khi thả cần |
| Chỗ đặt chế độ | `FlightMode` bên trong FSM. Rời FLYING thì về Angle | FSM đã có `reason()`, và an toàn ở trên hết (G6) | Class chọn chế độ riêng |
| Trễ ESC | Bộ lọc của `MulticopterMotorModel`, τ = `esc.tau_s`, chạy 1 kHz | Lọc liên tục trong vòng vật lý, giống vòng FOC. Không thêm class (G2) | `EscLag` ở 200 Hz trong HAL |
| Lực cản thân | Plugin `drone::BodyDrag` ở `sim/plugins/body_drag/` | M1: wrench persistent cộng dồn, nên lực phải tính trong `PreUpdate` (G1) | Wrench từ HAL: **bỏ hẳn, không làm đường lui** |
| RPM thật (TC3) | Plugin `gz-sim-joint-state-publisher-system`. `rpm = \|ω_khớp\|·slowdown·60/2π` | M3: `motor_speed/<i>` không tồn tại | Topic `motor_speed` |
| Vận tốc thật | `Truth.vel = R(q)·flu_to_frd(twist.linear)` | M2: twist ở hệ thân FLU | Dùng thẳng twist |
| Flow giả | `FlowSim` thuần trong `src/hal/gz/sim_models.*`, thư viện tĩnh riêng `drone_sim_models` luôn được build (F16) | Unit test được với `DRONE_WITH_GZ=OFF` | Camera Gazebo |
| Thrust → RPM | `thrust_to_rpm()` ở lõi, gọi trong `SafetyGate`. `SafeCommand` mang `thrust()` và `rpm()` | Một nơi tính duy nhất, sink chỉ đọc (G9, RB5) | Mỗi HAL tự đổi |
| Đồng bộ dữ liệu thật | `wait_sample` chờ tem odometry **và** joint_state ≥ tem IMU (F10) | FlowSim và Truth phải cùng thời điểm với IMU | Chấp nhận lệch |
| Một nguồn số liệu | `params.yaml` → `gen_model.py` → `model.sdf` + `hal.conf`. Lõi đọc `params.hpp` (+ `flight.conf`). `check_model.py` kiểm các số trùng giữa hai nơi | RB4 | — |

---

## 2. Interface giữa các khối (hợp đồng cho phần 4)

### 2.0 Quy ước chung và chủ sở hữu trạng thái

- **Hệ trục.** Thân FRD, đất NED, đơn vị SI. `q` quay thân → NED. Gazebo dùng thân FLU và world FLU (ENU). **Chỉ** `src/hal/gz/` được đổi hệ: `flu_to_frd(v) = (x, −y, −z)`, và quaternion `(w, x, y, z) → (w, x, −y, −z)` như `on_odom` đang làm.
- **Hệ L** (ước lượng ngang) là NED xoay theo yaw của Mahony, gốc ở lần `NavEstimator::reset()` gần nhất. **Hệ mũi H** = (tới, phải).
- **Thời gian.** Mọi tem đều là thời gian mô phỏng hoặc `Clock` (s). `FlowSample.t` là cuối khoảng tích phân của cảm biến, không phải lúc mẫu tới.

| Trạng thái | Chủ sở hữu | Ai đọc |
|---|---|---|
| v̂, p̂, b̂, `P_v`, `P_gate_` (`P_v` chốt cho cổng NIS, F26), `accepted_`, `gate_run_`, `locked_`, `lock_why_` (F25), lịch sử gyro | `NavEstimator` (thành viên của `FlightLoop`). `reset()` xoá hết | `FlightLoop`, qua `estimate()` |
| Chuỗi mẫu của bộ phát hiện bước nhảy (§14e): `jump_has_prev_`, `jump_prev_t_` (s, tem `FlowSample.t`), `jump_prev_u_` (rad/s, 2 trục, tốc độ ảnh đã bù quay, chưa trừ bias), `jump_prev_still_` (`on_ground_still` lúc đó) của mẫu **gần nhất qua bước 2–7** | `NavEstimator`. `reset()` xoá (`jump_has_prev_ = false`) | `NavEstimator::correct` |
| Trạng thái khởi tạo (F18, F22): `initialized_`, bộ gom mẫu init `init_sum_`, `init_n_`, và `last_fix_t_` | `NavEstimator`. `reset()` xoá hết (`initialized_ = false`, `init_n_ = 0`, `last_fix_t_ = −∞`) | `NavEstimator::correct`, `estimate` |
| Hiệu chuẩn bias flow (F23): `cal_sum_` (rad, 2 trục), `cal_t_` (s), `bias_` (rad/s), `cal_ok_` | `FlowBiasCalibrator`, thành viên của `NavEstimator`. **`reset()` không xoá**: hiệu chuẩn làm ở DISARMED phải còn sau khi arm | `NavEstimator::correct` (trừ bias), `estimate()` (`calibrated`, `flow_bias`) |
| `mode_`, `btn_prev_`, `mode_event_` | `FlightStateMachine` | `FlightLoop`, `main_sim` (in lý do) |
| `gyro_cal_` (có sẵn; `ready()` báo bias gyro đã đặt, F24) | `FlightLoop` | `FlightLoop` (tính `on_ground_still`) |
| `p_sp`, `I`, pha | `PositionController` (thành viên của `FlightLoop`) | `FlightLoop` |
| `last_roll_sp_`, `last_pitch_sp_` | `FlightLoop` | `SetpointBlender::start` |
| `t_sw_`, `sp0_`, `quiet_`, `active_` | `SetpointBlender` (thành viên của `FlightLoop`) | `FlightLoop` |
| Bộ cộng dồn flow, phần dư lượng tử, hàng đợi trễ, RNG | `FlowSim` (thành viên của `GzWorld`) | `GzWorld::poll_flow` |
| `Truth`, tem `odom_t_`, `js_t_`, `truth_lag_` | `GzWorld` | `main_sim` → `Logger` (**không** vào lõi) |
| Lực cản thân | plugin `BodyDrag` (không có trạng thái ngoài cấu hình) | Gazebo |
| ω rotor sau lọc trễ ESC | plugin `MulticopterMotorModel` | Gazebo, `JointStatePublisher` |

### 2.1 Kiểu mới: `src/core/math.hpp`, `src/core/types.hpp`

```cpp
// math.hpp
struct Vec2 {
  double x = 0, y = 0;
  Vec2 operator+(const Vec2&) const; Vec2 operator-(const Vec2&) const; Vec2 operator*(double) const;
  double dot(const Vec2&) const; double norm() const; bool finite() const;
};
// Xoay (x, y) quanh trục z một góc psi (rad): (x cos ψ − y sin ψ, x sin ψ + y cos ψ). Hệ H ↔ L.
inline Vec2 rotate_z(const Vec2& v, double psi);
// Nếu hypot(roll, pitch) > max_rad thì co cả hai theo cùng tỉ lệ (AT2).
// Dùng ở PilotMapper, PositionController và lần kẹp cuối trong FlightLoop.
inline void limit_tilt(double& roll, double& pitch, double max_rad);

// types.hpp
// Một mẫu optical flow nhìn xuống (kiểu PMW3901), đã đổi sang rad và hệ thân FRD.
struct FlowSample {
  double t = 0;     // s, cuối khoảng tích phân (tem cảm biến, KHÔNG phải lúc nhận)
  double dt = 0;    // s, độ dài khoảng tích phân, > 0
  Vec2 flow;        // rad, góc dịch của ẢNH mặt đất trong dt, theo trục x/y thân.
                    //   Bay tới (+x) trên sàn phẳng → flow.x < 0.
                    //   Ngóc mũi (ω_y > 0) khi đứng yên → flow.x < 0 (xem §4.1)
  int quality = 0;  // 0..255 (SQUAL), 0 = vô nghĩa
};

enum class FlightMode : uint8_t { Angle, PosHold };          // khởi động và mỗi lần arm: Angle
enum class PosPhase : uint8_t { Move, Brake, Hold };         // pha bên trong PosHold
enum class ModeReason : uint8_t {                            // chỉ khác None ở đúng chu kỳ xảy ra
  None, PilotToPosHold, PilotToAngle, RefusedNoFlow, FlowLost, FlowLocked, LeftFlying
};
enum class FlowReject : uint8_t {
  None, Quality, NoAlt, Range, Tilt, NonFinite, NoGyro, Gate, Locked, NotInit,
  NoCal,     // trên đất: mẫu dùng để hiệu chuẩn bias, hoặc chưa hiệu chuẩn xong nên chưa khởi tạo (F23)
  Jump,      // §14e: hai mẫu liền nhau lệch > flow_jump_max_rad_s (rad/s, đã bù quay) → khoá
  Gap        // §14e: mẫu đầu sau khoảng trống khi d < flow_gap_min_d_m (đang bay) → khoá
};
enum class NavLockWhy : uint8_t {   // lý do khoá (F25); giữ lý do ĐẦU TIÊN tới reset()
  None, Garbage,   // flow_lockout_n mẫu liên tiếp trượt NIS
  Silence,         // đang bay, quá flow_silence_lock_s không nhận mẫu nào (im lặng, chất lượng thấp, tầm, nghiêng, mất độ cao)
  Jump,            // §14e: bước nhảy tốc độ ảnh giữa hai mẫu liền nhau > flow_jump_max_rad_s
  LowGap           // §14e: flow có lại sau khoảng trống khi d < flow_gap_min_d_m (không kiểm được)
};

struct NavEstimate {     // hệ L
  Vec2 pos;              // m
  Vec2 vel;              // m/s
  Vec2 acc_bias;         // m/s^2
  double sigma_v = 0;    // m/s, = sqrt(P_v)
  bool locked = false;   // khoá vì rác, mất flow quá 1 s khi bay (F25), bước nhảy hoặc khoảng trống ở thấp (§14e), tới lần reset() sau
  NavLockWhy lock_why = NavLockWhy::None;  // để log và để FSM chọn lý do
  bool calibrated = false; // bias flow đã hiệu chuẩn và hợp lý (F23)
  Vec2 flow_bias;        // rad/s, hệ thân FRD, bias flow đang trừ (để log)
  bool valid = false;    // xem §2.8
};

struct PilotCmd {
  // ... các trường cũ giữ nguyên (roll_sp, pitch_sp vẫn dùng cho Angle) ...
  double stick_fwd = 0;      // -1..1, cần phải dọc, đẩy lên = + (bay tới), sau deadband
  double stick_right = 0;    // -1..1, cần phải ngang, phải = +; hypot(fwd, right) ≤ 1
  bool mode_button = false;  // R1 đang bấm (mức, không phải sườn)
};

using MotorRpm = std::array<double, kMotors>;  // vòng/phút, 0 = STOP

// Giá trị thật từ mô phỏng: CHỈ để log và chấm. Lõi không bao giờ nhận (RB2). Drone thật: NaN.
struct Truth {
  Euler att{NAN, NAN, NAN};            // rad (có sẵn)
  double alt = NAN;                    // m, z world của base_link (có sẵn)
  Vec3 pos{NAN, NAN, NAN};             // m, NED-giống: flu_to_frd(pose.position)
  Vec3 vel{NAN, NAN, NAN};             // m/s, CÙNG hệ với pos: q.rotate(flu_to_frd(twist.linear))  (M2)
  Vec3 omega{NAN, NAN, NAN};           // rad/s, thân FRD: flu_to_frd(twist.angular)
  MotorRpm rpm_true{NAN, NAN, NAN, NAN}; // vòng/phút = |ω_khớp|·rotor_velocity_slowdown·60/2π (M3)
  Vec2 flow_rate_true{NAN, NAN};       // rad/s, flow chưa nhiễu (để soi)
  long truth_lag = 0;                  // cộng dồn: số chu kỳ wait_sample hết hạn chờ odom/joint_state (F10)
};
```

`Truth.drag`, `rpm_esc` của A **không còn**.

### 2.2 Thrust → RPM dùng chung (RB5): `src/core/motor_rpm.hpp`, `SafetyGate`

```cpp
// motor_rpm.hpp: ĐỀ XUẤT cho bước 6e, CẦN NGƯỜI DÙNG DUYỆT khi làm 6e (requirements.md chỉ chốt đơn vị RPM).
// T = k_F·ω²  ⇒  rpm = rpm_max·√t.
// t ≤ 0 hoặc không hữu hạn → 0 (STOP, ESC thả motor).
// t > 0 → max(motor_rpm_min, motor_rpm_max·√min(t, 1)): FOC không cảm biến không giữ được tốc độ gần 0.
double thrust_to_rpm(double t, const Params& p);
inline double rpm_to_rad_s(double rpm) { return rpm * (2.0 * kPi / 60.0); }

// safety_gate.hpp: SafeCommand có thêm rpm, tính DUY NHẤT trong SafetyGate.
class SafeCommand {
 public:
  const MotorThrust& thrust() const;
  const MotorRpm& rpm() const;          // = thrust_to_rpm(thrust()[i]) mỗi motor
 private:
  SafeCommand(const MotorThrust& t, const MotorRpm& r);
  friend class SafetyGate;
};
// SafetyGate::apply(state, requested): kẹp thrust như cũ, rồi rpm[i] = thrust_to_rpm(thrust[i], p_).
// SafetyGate::all_off(): thrust = 0, rpm = 0. Hàm tĩnh không có Params nên trả rpm 0 trực tiếp.
```

- `GzWorld::write(cmd)`: `ω_i = rpm_to_rad_s(cmd.rpm()[i])` (motor bị giả lập hỏng thì 0), rồi publish `Actuators`. **Xoá** `GzOptions::omega_max` và `std::sqrt` trong `gz_world.cpp`.
- `MotorSink` CAN (bước 6e) chỉ đọc `cmd.rpm()`.
- Không có overload nào nhận `MotorThrust` rồi trả RPM. Đường ra motor luôn đi qua `SafetyGate` (AT1).

### 2.3 HAL: `src/hal/interfaces.hpp`

```cpp
class FlowSource {
 public:
  virtual ~FlowSource() = default;
  // Không chặn. Trả mẫu mới kể từ lần gọi trước, hoặc nullopt nếu chưa có hay cảm biến im lặng.
  // Mẫu chất lượng kém VẪN trả về; lõi tự quyết định bỏ.
  // Tên poll_flow (không phải poll) để GzWorld kế thừa cùng lúc RangeSource::poll.
  virtual std::optional<FlowSample> poll_flow() = 0;
};
```

- `FlightLoop(p, imu, range, flow, pilot, motors, clock)`: thêm tham số `FlowSource& flow`.
- `main_pi.cpp` dùng `NullFlow` (`src/hal/fake/null_flow.hpp`, luôn trả `nullopt`). Trên Pi, R1 luôn bị từ chối.
- Bản test: `ScriptedFlow` trong `tests/unit/` (hàng đợi mẫu dựng sẵn).

### 2.4 Plugin lực cản thân `drone::BodyDrag` (G1, F1)

File: `sim/plugins/CMakeLists.txt`, `sim/plugins/body_drag/BodyDrag.cc`.

```cpp
namespace drone {
class BodyDrag : public gz::sim::System,
                 public gz::sim::ISystemConfigure,
                 public gz::sim::ISystemPreUpdate {
 public:
  // Đọc <link_name> (mặc định base_link), <rho> [kg/m^3], <cda_xy> [m^2], <cda_z> [m^2].
  // Thiếu thẻ hoặc giá trị âm: gzerr và plugin không làm gì (KHÔNG có giá trị mặc định ngầm cho CdA).
  void Configure(const gz::sim::Entity& model, const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override;
  // if (info.paused) return;  lần đầu: Link::EnableVelocityChecks(ecm, true).
  // v = Link::WorldLinearVelocity(ecm)   (world ENU, m/s)
  // F = −½ρ·( CdA_xy·|v_xy|·v_x , CdA_xy·|v_xy|·v_y , CdA_z·|v_z|·v_z )   [N]
  // Link::AddWorldForce(ecm, F)  — lực đặt lại MỖI bước, không cộng dồn qua các bước.
  void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override;
};
}
GZ_ADD_PLUGIN(drone::BodyDrag, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(drone::BodyDrag, "drone::BodyDrag")
```

- **Không cần đổi ENU/NED.** F(v) là hàm lẻ trong từng nhóm trục (xy, z), nên đổi dấu trục thì công thức không đổi.
- Thẻ SDF do `gen_model.py` sinh từ `params.yaml: body_drag.*`:
  `<plugin filename="drone_body_drag" name="drone::BodyDrag"><link_name>base_link</link_name><rho>…</rho><cda_xy>…</cda_xy><cda_z>…</cda_z></plugin>`
- **Build** (đã kiểm tên target trong `/opt/ros/jazzy/opt/gz_*_vendor/lib/cmake`: `gz-sim8::gz-sim8`, `gz-plugin2::gz-plugin2-register`):

  `CMakeLists.txt` gốc, chèn **giữa** dòng 11 (`option(DRONE_WITH_GZ …)`) và dòng 15 (`add_compile_options(… -Werror …)`):
  ```cmake
  # Plugin Gazebo build TRƯỚC add_compile_options: thư mục con chép cờ biên dịch của thư mục cha
  # lúc add_subdirectory được gọi, nên đặt ở đây thì plugin không nhận -Werror/-Wconversion của lõi
  # (header gz không sạch với các cờ đó).
  if(DRONE_WITH_GZ)
    add_subdirectory(sim/plugins)
  endif()
  ```
  `sim/plugins/CMakeLists.txt`:
  ```cmake
  find_package(gz-sim8 REQUIRED)
  find_package(gz-plugin2 REQUIRED COMPONENTS register)
  add_library(drone_body_drag SHARED body_drag/BodyDrag.cc)
  target_link_libraries(drone_body_drag PRIVATE gz-sim8::gz-sim8 gz-plugin2::gz-plugin2-register)
  set_target_properties(drone_body_drag PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/plugins)
  ```
- **Nạp plugin.** `sim/server.sh`, `sim/run.sh` và `sim/tools/check_model.py` đặt `GZ_SIM_SYSTEM_PLUGIN_PATH="$PWD/build/plugins"`. Nếu thiếu `build/plugins/libdrone_body_drag.so` thì in lỗi rõ ràng và thoát mã ≠ 0, không chạy tiếp mà thiếu lực cản. `sim/check.sh` gọi `cmake -S . -B build -DDRONE_WITH_GZ=ON && cmake --build build --target drone_body_drag` trước khi chạy Python.
- **Không có đường lui.** Nếu plugin không build được thì phần 4 dừng lại và báo, không quay về wrench.
- **Phép thử ngược M1** (`check_model.py`, bước đầu của kế hoạch): thả rơi 1.0 s từ z = 5 m, motor tắt (ω = 0 nên không có lực cản rotor). Đo a_z(t) bằng sai phân `twist`/`pose` 200 Hz. PASS nếu ở mọi mẫu có |v_z| > 3 m/s, `|a_z − (−g + ½ρ·CdA_z·v_z²/m)| ≤ 5%·g`. Lực phụ thuộc v chứ không phụ thuộc số lần gọi, nên nếu lực cộng dồn thì a_z sẽ lệch ngay.

### 2.5 Trễ ESC và RPM thật (G2, F2, F3)

**Trễ ESC.** `params.yaml` có **một** khoá `esc.tau_s`. `gen_model.py` ghi giá trị đó vào cả `<timeConstantUp>` và `<timeConstantDown>` của 4 `MulticopterMotorModel`. Xoá khoá `rotor.time_constant_up/down` khỏi yaml. `check_model.py` kiểm SDF sinh ra có cả hai bằng `esc.tau_s`.

**RPM thật.** `gen_model.py`:
- **xoá** dòng `<motorSpeedPubTopic>motor_speed/{i}</motorSpeedPubTopic>` (`gen_model.py:201`);
- ghi `<rotorVelocitySlowdownSim>` từ `rotor.velocity_slowdown_sim` (= 10). Số này không còn viết cứng ở `gen_model.py:202`;
- thêm một plugin cho model:
  ```xml
  <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
    <joint_name>rotor_0_joint</joint_name> … <joint_name>rotor_3_joint</joint_name>
  </plugin>
  ```
  Không đặt `<update_rate>`: plugin phát ở mỗi `PostUpdate` (1 kHz), nên sau mỗi lần bước luôn có một tem bằng cuối bước. Topic mặc định là `/world/indoor/model/quad_x450/joint_state`, kiểu `gz.msgs.Model`. Đã thấy trong `.so` chuỗi `/joint_state` và các thẻ `joint_name`, `update_rate`. Topic đầy đủ phải kiểm bằng `gz topic -l` ở bước 1 của kế hoạch.

`GzWorld::on_joint_state(const gz::msgs::Model&)`:
- với mỗi `joint` có tên `rotor_<i>_joint`, tính `rpm_true[i] = |joint.axis1().velocity()| · rotor_velocity_slowdown · 60/(2π)`. Ánh xạ theo **tên**, không theo thứ tự;
- `js_t_ = stamp(header)`.

`rotor_velocity_slowdown` đi vào `GzOptions` qua `hal.conf` (§2.7).

### 2.6 `GzWorld`: Truth, đồng bộ, flow giả

```cpp
// src/hal/gz/sim_models.hpp: thuần, KHÔNG include gz. Build thành thư viện tĩnh drone_sim_models
// (luôn có, kể cả DRONE_WITH_GZ=OFF; đủ cờ -Werror); drone_gz và unit_tests link vào (F16).
enum class FlowFault : uint8_t { None = 0, Silent = 1, Garbage = 2, LowQuality = 3 };
struct FlowSimOptions {
  double period_s = 0.01;        // 1/flow.rate_hz
  double count_rad = 0.0021;     // rad/count
  double noise_rad_s = 0.05;     // σ nhiễu trắng trên tốc độ ảnh trung bình của MỘT mẫu (rút 1 lần mỗi mẫu, mỗi trục)
  double bias_rad_s = 0.003;     // bias HẰNG cả lần chạy, cùng dấu, cộng vào cả 2 trục. Không trôi, không đổi theo hạt giống
  double scale_err = 0.02;       // flow_đo = (1 + scale_err)·flow_thật
  double latency_s = 0.02;       // mẫu có tem t chỉ trả ra khi now ≥ t + latency_s
  double min_range_m = 0.08, max_range_m = 4.0;
  int quality_ok = 200;
  double garbage_rad_s = 2.5;    // FlowFault::Garbage: cộng vào flow.x, quality vẫn = quality_ok
  int quality_bad = 5;           // FlowFault::LowQuality
};
class FlowSim {
 public:
  FlowSim(const FlowSimOptions& o, uint32_t seed);
  // Gọi đúng 1 lần mỗi chu kỳ 5 ms, SAU khi đã đồng bộ (§ dưới), với số thật:
  // v_body FRD [m/s], w_body FRD [rad/s], d = khoảng cách sensor → sàn dọc trục z thân [m],
  // t = tem cuối bước [s], dt = imu_period_s [s].
  void accumulate(const Vec3& v_body, const Vec3& w_body, double d, double t, double dt);
  // Trả mẫu nào trong hàng đợi đã đủ trễ. Silent: xoá hàng đợi, trả nullopt.
  // Ngoài [min_range, max_range]: quality = 0. Lượng tử hoá: counts = round((acc + dư)/count_rad),
  // phần dư mang sang mẫu sau. flow = counts·count_rad.
  std::optional<FlowSample> take(double now, FlowFault fault);
  Vec2 last_rate_true() const;   // rad/s, cho Truth.flow_rate_true
};
```

**Mô hình bias (kiểm cho F23).** `FlowSim` chưa có trong `src/`. Mô hình duy nhất là hợp đồng trên: bias là hằng số 0.003 rad/s ở cả 2 trục, không trôi theo thời gian hay nhiệt độ, và nhiễu rút một lần mỗi mẫu 10 ms. Vì vậy trong sim, số hạng trôi bias sau hiệu chuẩn bằng 0. Bias của PMW3901 thật có trôi hay không thì chưa biết (U4). Phần 4 phải làm đúng mô hình này, không thêm, không bớt.

Thay đổi `GzWorld` (`gz_world.{hpp,cpp}`):
- Kế thừa thêm `FlowSource`. `poll_flow()` gọi `flow_sim_.take(sim_time_, flow_fault_)`. Thêm `set_flow_fault(FlowFault)`.
- Hạt giống của `FlowSim` lấy từ biến môi trường `GZ_SEED` (mặc định 1, giống `sim/server.sh`), `main_sim` đọc và đưa vào `GzOptions::flow_seed`. Nhờ vậy 3 hạt giống ở phần 5 đổi cả nhiễu flow, tức đổi cả bias còn sót sau hiệu chuẩn (F23).
- `GzOptions`: bỏ `omega_max`; thêm `double rotor_velocity_slowdown`, `FlowSimOptions flow`, `double truth_wait_s` (giây thực, từ `params.yaml: sim.truth_wait_s` qua `hal.conf`, F17). `main_sim` đọc `sim/models/quad_x450/hal.conf` vào các trường này.
- `on_odom`, theo M2:
  - `q` như hiện có;
  - `truth_.pos = flu_to_frd(pose.position)`;
  - `v_body_frd = flu_to_frd(twist.linear)`;
  - `truth_.vel = q.rotate(v_body_frd)`;
  - `truth_.omega = flu_to_frd(twist.angular)`;
  - `odom_t_ = stamp(header)`.
  Lưu thêm `v_body_frd`. **Không** có nhánh "twist đã ở world".
- Subscribe `/world/indoor/model/quad_x450/joint_state` → `on_joint_state` (§2.5).
- **Không còn** subscribe `motor_speed/<i>`, không publish `wrench/*`.

**Đồng bộ trong `wait_sample` (F10)**, giữ nguyên kiểu bước tất định:
```text
step(n)
chờ latest_imu_.t > last_sample_t_            (như cũ, wall_timeout_s)
chờ odom_t_ ≥ latest_imu_.t − 1e-6  VÀ  js_t_ ≥ latest_imu_.t − 1e-6   (tối đa truth_wait_s giây thực)
  hết hạn → ++truth_lag_ (vẫn trả IMU: lõi không phụ thuộc Truth)
flow_sim_.accumulate(v_body_frd, truth_.omega, d = alt/cos_tilt, latest_imu_.t, imu_period_s)
   (gọi trong luồng điều khiển, đúng 1 lần mỗi chu kỳ, kể cả khi imu_drop_)
truth_.flow_rate_true = flow_sim_.last_rate_true()
```
Bộ chấm FAIL ở **mọi** kịch bản nếu `truth_lag` ở dòng cuối > 0, hoặc `main_sim` báo "bỏ N bản ghi" với N > 0. Đây là kiểm tính hợp lệ của dữ liệu, không đổi ngưỡng cũ.

### 2.7 Đường tham số: `params.yaml` → `gen_model.py` → SDF + `hal.conf`

- `gen_model.py` ghi thêm `sim/models/quad_x450/hal.conf` (dạng `key = value`). Các khoá:
  - `physics_step_s`, `rotor_velocity_slowdown`, `truth_wait_s`;
  - `flow_period_s`, `flow_count_rad`, `flow_noise_rad_s`, `flow_bias_rad_s`, `flow_scale_err`, `flow_latency_s`, `flow_min_range_m`, `flow_max_range_m`, `flow_quality_ok`, `flow_garbage_rad_s`, `flow_quality_bad`.
- `main_sim` đọc `hal.conf`. Thiếu hoặc thừa khoá thì dừng ngay lúc khởi động, giống `load_config_file`.
- `check_model.py` kiểm các số giữ ở hai nơi (đọc `params.hpp` bằng regex):
  - `rotor.max_rot_velocity` (rad/s) khớp `motor_rpm_max·2π/60`, lệch > 1 vòng/phút thì FAIL;
  - `flow.count_rad` == `flow_count_rad`;
  - `timeConstantUp == timeConstantDown == esc.tau_s` trong SDF;
  - có thẻ `drone::BodyDrag` và `JointStatePublisher`;
  - không còn `motorSpeedPubTopic`;
  - sàn bộ phát hiện bước nhảy (§14e): với F = 2·`flow.count_rad`·`flow.rate_hz` + 6·√2·`flow.noise_rad_s` + 0.05 (gyro và sai tỉ lệ), phải có F + 0.3 ≤ `flow_jump_max_rad_s` ≤ `flow.garbage_rad_s` − F − 0.3 (0.3 rad/s là phần vật lý lớn nhất của E1, bảng §4.2). Số hiện tại: 1.19 ≤ 1.25 ≤ 1.31. Đổi `count_rad` sang 0.021 (U1) thì FAIL ngay.
- **Lint nhãn nguồn (G7, F9):** `tests/lint/check_param_sources.py`, chạy trong `sim/check.sh` và là một test ctest (`lint_param_sources`).
  - `params.yaml`: **mọi** dòng có giá trị số phải chứa đúng một trong `[chon]`, `[uoc_luong]`, `[chua_biet]` (có ngoặc vuông). Nhãn khác ("mặc định Gazebo X3", `uoc_luong:` không ngoặc) thì FAIL. Yaml hiện có phải chuyển hết sang dạng này.
  - `params.hpp`: mọi trường nằm giữa hai dòng đánh dấu `// ==== sim-v2 ====` và `// ==== /sim-v2 ====`. Mọi trường mới **và** mọi trường cũ bị đổi giá trị (`hover_thrust_guess`, PID chỉnh lại) phải chuyển vào khối này.

### 2.8 Lõi: `NavEstimator` (`src/core/nav_estimator.{hpp,cpp}`), chủ sở hữu `FlightLoop`

```cpp
// Hiệu chuẩn bias flow trên đất (F23). Thuần, không cấp phát. Giống GyroCalibrator nhưng dùng
// trung bình cộng (không phải trung bình mũ) để sai số còn sót đúng bằng σ/√N.
class FlowBiasCalibrator {
 public:
  explicit FlowBiasCalibrator(const Params& p);
  // Gọi cho MỌI mẫu flow đã qua bước 1–7 của §4.1 (trừ bước khởi tạo).
  // trans: góc dịch ảnh đã bù quay trong cửa sổ mẫu, hệ thân [rad] = flow + bù quay·dt (§4.1);
  // dt: f.dt [s]; on_ground_still: FlightLoop báo (state ∈ {DISARMED, ARMED}, gyro_cal_.ready() và gyro yên, F24).
  //   on_ground_still = false: xoá bộ cộng dồn (cal_sum_ = 0, cal_t_ = 0), GIỮ bias_ và cal_ok_.
  //   on_ground_still = true:  cal_sum_ += trans; cal_t_ += dt;
  //     nếu cal_t_ ≥ flow_cal_s:  m = cal_sum_/cal_t_  [rad/s];
  //        |m| ≤ flow_bias_max_rad_s (mỗi trục) → bias_ = m, cal_ok_ = true;
  //        ngược lại                            → cal_ok_ = false (flow sai ngay trên đất, R1 sẽ bị từ chối).
  void add(const Vec2& trans, double dt, bool on_ground_still);
  bool ok() const;          // cal_ok_
  Vec2 bias() const;        // rad/s, hệ thân
};

class NavEstimator {
 public:
  explicit NavEstimator(const Params& p);
  // FlightLoop gọi khi DISARMED → ARMED. Xoá v̂, p̂, b̂, P_v, P_gate_, accepted_, gate_run_, locked_, lock_why_, lịch sử gyro,
  // initialized_, init_sum_, init_n_, last_fix_t_, chuỗi bước nhảy (jump_has_prev_ = false, §14e). KHÔNG xoá cal_.
  void reset();
  // Mỗi chu kỳ IMU hợp lệ. q: thân→NED; accel: lực riêng FRD [m/s^2]; rates: gyro ĐÃ trừ bias [rad/s];
  // t: tem mẫu IMU [s]; dt [s]. Đẩy (t, rates) vào lịch sử gyro: mảng cố định kGyroHist = 32 mẫu
  // (160 ms ở 200 Hz; kGyroHist là constexpr trong params.hpp, K1). Ctor ném std::invalid_argument nếu
  // (flow_max_latency_s + flow_dt_max_s)·loop_rate_hz > kGyroHist (F17), hoặc nếu
  // flow_silence_lock_s ≤ flow_timeout_s (F25: khoá im lặng phải đến SAU lần lui FlowLost),
  // hoặc nếu flow_jump_max_rad_s ≤ 0 hoặc flow_gap_min_d_m < flow_min_range_m (§14e).
  // in_flight: prev_state ∈ {FLYING, LANDING}. Khoá im lặng (F25), kiểm mỗi chu kỳ, theo thời gian:
  //   in_flight && initialized_ && !locked_ && t − last_fix_t_ > flow_silence_lock_s
  //     → locked_ = true, lock_why_ = Silence.
  void predict(const Quat& q, const Vec3& accel, const Vec3& rates, double t, double dt, bool in_flight);
  // Mỗi mẫu flow. Trả None nếu được nhận, hoặc lý do bỏ. Xem §4.1–4.2.
  // Bộ phát hiện bước nhảy (§14e) chạy sau bước 7, trước cổng NIS, chỉ khi initialized_: có thể trả Jump hoặc Gap và khoá.
  // on_ground_still: state ∈ {DISARMED, ARMED} && gyro_cal_.ready() && |rates| < gyro_still_rad_s
  //   (được hiệu chuẩn, F23; chỉ sau khi bias gyro đã đặt, F24).
  // armed: state == ARMED. Chỉ khi on_ground_still && armed && cal_.ok() mới được khởi tạo (F18).
  FlowReject correct(const FlowSample& f, const Quat& q, const AltEstimate& alt,
                     bool on_ground_still, bool armed);
  NavEstimate estimate(double now) const;
  Vec2 last_meas() const;     // v đo từ flow, hệ L [m/s], để log
  double last_nis() const;    // để log
};
```

`valid = cal_.ok() && initialized_ && !locked_ && accepted_ ≥ flow_min_updates && (now − last_fix_t_) ≤ flow_timeout_s && sqrt(P_v) ≤ flow_sigma_v_max`.

- **Hiệu chuẩn bias (F23).** Chỉ dùng `FlowSample`, gyro đã trừ bias, độ cao ước lượng và trạng thái FSM. Không dùng `Truth` hay vận tốc thật (RB2). Trên đất v thật = 0 nên trung bình tốc độ ảnh đã bù quay chính là bias. Hiệu chuẩn không phải điều kiện để arm: Giữ góc và 13 kịch bản cũ không đổi (TC8). Nó chỉ là điều kiện để nav hợp lệ, tức để R1 được nhận.
- **Không hiệu chuẩn được** (cất cánh trước khi đứng yên đủ 20 s, hoặc |m| > `flow_bias_max_rad_s`): `calibrated = false`, không khởi tạo, `valid = false` cả chuyến bay. Sau khi cất cánh, mẫu trả `NotInit`. Bấm R1 thì FSM từ chối (`RefusedNoFlow`) với lý do riêng "từ chối giữ vị trí: chưa hiệu chuẩn optical flow (để drone đứng yên trên đất 20 s)" (§2.11). Giữ góc vẫn bay bình thường.

- `last_fix_t_` = `FlowSample.t` của mẫu **được nhận** gần nhất, tức là theo tem của cảm biến (F6). Bộ đếm thời hạn của AT3 (`flow_timeout_s` = 0.18 s, thấp hơn 0.2 s của goal để chừa chỗ cho chu kỳ vòng, xem §7.4) nằm ở đây và **chỉ ở đây**. FSM không đếm lại.
- `accepted_` về 0 khi một mẫu tới có `f.t − last_fix_t_ > flow_timeout_s`. Sau mỗi lần mất, phải nhận lại đủ `flow_min_updates` mẫu thì mới hợp lệ.
- `locked_` có bốn đường đặt, cùng giữ tới `reset()` (lần arm sau). Lúc khoá, mọi mẫu trả `Locked`. `lock_why_` giữ lý do đặt đầu tiên.
  - `Garbage`: `gate_run_ ≥ flow_lockout_n` (số mẫu liên tiếp bị loại vì NIS), trong `correct()`. **Cổng dùng `P_gate_`, không dùng `P_v` (F26):** khi `gate_run_ = 0`, `P_gate_ = P_v` ở mỗi mẫu; khi `gate_run_ > 0` (đang loại liên tiếp), `P_gate_` giữ giá trị lúc mẫu bị loại đầu tiên của chuỗi, cổng không nới ra theo mỗi mẫu bị loại. `P_v` của ước lượng vẫn tăng ở `predict()` như cũ (dùng cho `valid` và cho lần cập nhật kế tiếp). Ngoại lệ: mẫu đầu sau khoảng trống ở nhánh 3 dưới đây chốt lại `P_gate_ = P_v` (gồm phần tăng trong khoảng trống), `gate_run_` giữ nguyên.
  - `Silence` (F25): đang bay (`in_flight`) và `t − last_fix_t_ > flow_silence_lock_s` = 1.0 s, trong `predict()` mỗi chu kỳ. Mọi lý do không nhận mẫu đều tính: im lặng, chất lượng thấp, ngoài tầm, nghiêng, mất độ cao. Im lặng ngắn hơn 1 s thì nhận lại như cũ (§4.2), trừ khi bay thấp (dòng `LowGap`). Trên đất (`in_flight = false`) không khoá vì im lặng. Chưa khởi tạo thì không khoá (đã `valid = false` tới lần arm sau).
  - `Jump` (§14e, người dùng chọn): mẫu qua bước 2–7, liền ngay sau mẫu trước trong chuỗi (hoặc trên đất đứng yên ở cả hai mẫu), mà **một trục** có `|u − jump_prev_u_| > flow_jump_max_rad_s` = 1.25 rad/s. Trong `correct()`, trước cổng NIS. Một mẫu là đủ.
  - `LowGap` (§14e): đang bay (`!on_ground_still`), mẫu qua bước 2–7 đến sau một **khoảng trống** (`f.t − jump_prev_t_ > 1.5·f.dt`, tức thiếu ít nhất một mẫu) mà `d < flow_gap_min_d_m` = 0.8 m. Ở đó không có cơ chế nào kiểm được mẫu đầu sau khoảng trống (§4.2), nên khoá.
- **Bộ phát hiện bước nhảy (§14e).** Chuỗi là các mẫu qua bước 2–7, dù cổng NIS nhận hay loại. Mỗi mẫu như vậy cập nhật `jump_prev_t_ = f.t`, `jump_prev_u_ = u`, `jump_prev_still_ = on_ground_still` (u của §4.1: đã bù quay, **chưa** trừ bias; bias hằng nên triệt tiêu trong hiệu). Chỉ kiểm khi `initialized_` (trước đó khởi tạo và hiệu chuẩn chặn rác, §4.2) và `jump_has_prev_`. Ba nhánh:
  1. liền nhau (`f.t − jump_prev_t_ ≤ 1.5·f.dt`), **hoặc** trên đất đứng yên ở cả mẫu này và mẫu trước (`on_ground_still && jump_prev_still_`, khi đó v thật = 0 ở hai đầu dù khoảng trống dài bao nhiêu): kiểm bước nhảy, vượt thì `Jump`;
  2. khoảng trống, `!on_ground_still` (đang bay), `d < flow_gap_min_d_m`: `Gap`, khoá `LowGap`;
  3. còn lại (khoảng trống khi `d ≥ flow_gap_min_d_m`; hoặc trên đất yên mà mẫu trước chưa yên, như ngay sau khi đáp): không kiểm bước nhảy, chuỗi bắt đầu lại từ mẫu này, `P_gate_ = P_v` (F26). Khi bay, cổng NIS kiểm (NIS tất định ≥ 31 ở d ≥ 0.8 m khi bay ngang, nhưng Monte Carlo còn lọt khi im lặng gần 1 s: xem §4.2 "Tính lại cổng NIS (F26)"). Trên đất, hiệu chuẩn kiểm (§4.2).
  Chỉ dùng `FlowSample`, gyro, độ cao ước lượng (RB2). Không dùng `P_v`.
- **Chờ hiệu chuẩn gyro (F24).** `on_ground_still` cần `gyro_cal_.ready()`: bias gyro đã đặt vào Mahony (`flight_loop.cpp`, bước 1, cùng chu kỳ và trước bước flow). Trước đó `on_ground_still = false`, nên `FlowBiasCalibrator` xoá cửa sổ ở mọi mẫu: mọi mẫu trước khi có bias gyro đều bị bỏ. Ở DISARMED, `ready()` có thể rơi về false nếu drone bị chạm (`still_s_` về 0): cửa sổ flow cũng xoá, an toàn hơn. Ở ARMED, `gyro_cal_` không cập nhật nên `ready()` giữ true (arm đã đòi `gyro_calibrated`).

### 2.9 Lõi: `PositionController` (`src/core/position_controller.{hpp,cpp}`), chủ sở hữu `FlightLoop`

```cpp
struct PosCtlOut {
  double roll_sp = 0, pitch_sp = 0;  // rad, đã limit_tilt(max_tilt_sp_deg)
  Vec2 pos_sp, vel_sp, acc_sp;       // hệ L; m, m/s, m/s^2
  PosPhase phase = PosPhase::Brake;
};
class PositionController {
 public:
  explicit PositionController(const Params& p);
  // Vào PosHold (chỉ trong FLYING): I = gia tốc ứng với góc đặt vừa gửi (bumpless), pha = Brake.
  void reset(const NavEstimate& nav, double yaw, double roll_now, double pitch_now);
  // freeze_i: true khi chu kỳ trước SetpointBlender đã cắt góc đặt (không tích I, chống windup).
  PosCtlOut update(const PilotCmd& pilot, const NavEstimate& nav, double yaw, double dt, bool freeze_i);
};
```

### 2.9b `SetpointBlender` (`src/core/setpoint_blender.{hpp,cpp}`), chủ sở hữu `FlightLoop` (TC9, F13)

Chuyển góc đặt mượt khi đổi chế độ, đáp ứng đúng hai điều kiện người dùng chốt (goal §7). Mọi phép tính trên **vector** (roll, pitch) [rad]:

```cpp
class SetpointBlender {
 public:
  explicit SetpointBlender(const Params& p);
  // Gọi ở chu kỳ mode đổi (mọi chiều, kể cả FlowLost/FlowLocked). last_*: góc đặt đã gửi chu kỳ trước.
  // quiet: bật dải yên của điều kiện 1. FlightLoop tính (F20):
  //   quiet = centred && (mode_event == PilotToPosHold || mode_event == PilotToAngle)
  //   centred: cần phải ở giữa (stick_fwd == stick_right == 0 sau deadband).
  //   Lui vì lỗi (FlowLost, FlowLocked): quiet = false, KHÔNG có dải yên, chỉ có slew 30°/s.
  void start(double t, double last_roll, double last_pitch, bool quiet);
  // Mỗi chu kỳ FLYING khi active(). (roll, pitch) vào: góc chế độ mới đòi (đã limit_tilt); ra: góc gửi đi.
  // centred_now = false thì bỏ dải yên ngay (phi công đã chạm cần). limited = đầu ra khác đầu vào.
  void apply(double t, double dt, bool centred_now, double& roll, double& pitch, bool& limited);
  bool active() const;
  void cancel();   // rời FLYING
};
```

```text
start:  sp0 = (last_roll, last_pitch);  t_sw = t;  quiet ← tham số quiet;  active = true;  sp = sp0
apply:  target = (roll, pitch)
        quiet = quiet && centred_now && (t − t_sw < mode_quiet_s)
        nếu quiet:  target = sp0 + clamp_norm(target − sp0, mode_quiet_band_deg)            (điều kiện 1)
        sp = sp + clamp_norm(target − sp, tilt_slew_deg_s·dt)                               (điều kiện 2)
        active = quiet || |(roll, pitch) − sp| > blend_done_deg
        ra: sp
```

- **Điều kiện 1** (R1 khi cần ở giữa, nghiêng thay đổi ≤ 5° trong 1 s). Chỉ áp khi **bấm R1** (goal §7 đk 1 chỉ nói về bấm R1): suốt `mode_quiet_s` = 1.0 s, góc đặt nằm trong hình tròn bán kính `mode_quiet_band_deg` = 3.5° quanh `sp0`. Còn 1.5° cho sai số bám và vọt của vòng góc. Ví dụ: bấm R1 khi đang trôi 1 m/s thì Brake chỉ được nghiêng tối đa 3.5° (khoảng 0.6 m/s²) trong 1 s đầu, rồi mới phanh mạnh hơn, vẫn qua bộ giới hạn tốc độ.
- **Điều kiện 2** (R1 khi đang gạt cần, góc đặt không nhảy quá 5° trong bất kỳ 0.1 s nào): mỗi chu kỳ, độ lớn thay đổi ≤ 30°/s·dt, tức ≤ 3° trong 0.1 s. Bộ hãm chỉ tắt khi đã bám kịp (lệch ≤ `blend_done_deg` = 0.5°), nên không có bước nhảy lúc tắt. Xấu nhất 3.5° trong 0.1 s < 5°. Không có giới hạn thời gian, nên tổng thay đổi lớn vẫn đi mượt tới đích.
- **AT2 giữ nguyên.** `target` và `sp` đều nằm trong nón 30°, và mọi bước là tổ hợp lồi giữa hai điểm trong nón, nên đầu ra luôn trong nón. `limit_tilt` lần cuối vẫn chạy sau đó (không có tác dụng, nên không tạo bước nhảy).
- **Chống windup.** Khi `limited`, chu kỳ sau `PositionController::update(..., freeze_i = true)` không tích I.
- **Lui vì lỗi (FlowLost/FlowLocked, F20).** Không có dải yên. Góc đặt đi thẳng về góc cần đòi, chỉ bị giới hạn 30°/s:
  - cần ở giữa, xấu nhất từ góc Brake 26.5° về 0: 26.5/30 ≈ **0.88 s**;
  - phi công giữ hết cần ngược chiều (đích 30° phía bên kia): khoảng cách vector tới 26.5 + 30 = 56.5°, mất ≈ **1.9 s**.
  Lý do giữ slew: không tạo bước 26.5° trong một chu kỳ, và vẫn đáp ứng điều kiện 2 (≤ 3° mỗi 0.1 s). Phi công vẫn lái được: góc đặt bám cần ở 30°/s ngay từ chu kỳ đổi. Giá phải trả ghi ở R13 và bảng an toàn §5.

### 2.10 `PilotMapper` (vẫn `const`, không có trạng thái)

- `stick_fwd = −axis(axis_pitch)`, `stick_right = axis(axis_roll)`, cùng deadband. Nếu hypot > 1 thì co về 1.
- `roll_sp`/`pitch_sp` giữ nguyên, nhưng đoạn co tổng 30° chuyển sang dùng `limit_tilt()`.
- `mode_button = raw.button(p.button_mode)`, với `button_mode = 7` (R1, [chua_biet], goal §7).

### 2.11 `FlightStateMachine`: chế độ và lui về AT3

```cpp
struct FsmInput { /* như cũ */ bool nav_valid = false; bool nav_locked = false; bool nav_calibrated = false;
                  NavLockWhy nav_lock_why = NavLockWhy::None; };   // F25
class FlightStateMachine {
 public:
  FlightMode mode() const;
  ModeReason mode_event() const;   // khác None đúng ở chu kỳ xảy ra
  /* reason() dùng chung cho trạng thái và chế độ */
 private:
  FlightMode mode_ = FlightMode::Angle; bool btn_prev_ = false; ModeReason mode_event_ = ModeReason::None;
};
```

Thứ tự trong `update()`: (1) KILL, (2) lỗi an toàn, (3) luật trạng thái như cũ, rồi **(4) luật chế độ**, chạy sau cùng trên trạng thái mới. Trong luật chế độ, `btn_prev_` cập nhật ở mọi chu kỳ.

Luật chế độ (loại trừ nhau, F22: mỗi chu kỳ **nhiều nhất một** luật đổi `mode_`/`mode_event_`):
0. Đầu tiên: `edge = mode_button && !btn_prev_; btn_prev_ = mode_button;` (luôn chạy, kể cả khi luật sau `return` sớm, để R1 đang giữ không thành sườn ở chu kỳ sau).
1. Trạng thái ≠ FLYING và `mode_ == PosHold`: `mode_ = Angle`, `LeftFlying`, lý do "rời FLYING → giữ góc". Ngoài FLYING thì sườn R1 bị bỏ qua, nên không có chọn trước ở ARMED (G6, F7).
2. FLYING, `mode_ == PosHold`, `!nav_valid`: `mode_ = Angle`. Nếu `nav_locked` thì `FlowLocked`, lý do "optical flow sai (bị khoá) → giữ góc" khi `nav_lock_why == Garbage`, "mất optical flow quá 1 s (bị khoá) → giữ góc" khi `Silence`, "optical flow nhảy bất thường (bị khoá) → giữ góc" khi `Jump`, hoặc "mất optical flow khi bay thấp (bị khoá) → giữ góc" khi `LowGap` (§14e). Ngược lại thì `FlowLost`, lý do "mất optical flow → giữ góc". Ghi chú F25: `FlowLocked` với `Silence` không xảy ra khi tham số đúng, vì ctor đòi `flow_silence_lock_s` (1 s) > `flow_timeout_s` (0.18 s): khi mất flow, `FlowLost` đã đưa về Angle ở ≤ 0.185 s, khoá đến sau ở 1 s. Lý do Silence vì vậy hiện ở lời từ chối R1 (luật 3), ở cột log `nav_lock_why` và ở dòng stderr lúc khoá (§2.12). Ngược lại, `FlowLocked` với `Jump` là đường thường gặp của rác (§7.4), và `FlowLocked` với `LowGap` xảy ra khi khoảng trống ngắn hơn `flow_timeout_s`. **Rồi `return`**: luật 3 không chạy trong chu kỳ này. Sườn R1 trùng chu kỳ bị bỏ qua, nên `RefusedNoFlow` không ghi đè `FlowLost`/`FlowLocked` và lý do AT3 luôn còn trong log (F22).
3. FLYING, `edge`:
   - Angle và `nav_valid`: PosHold, `PilotToPosHold`, lý do "giữ vị trí (R1)".
   - Angle và `!nav_valid`: ở lại Angle, `RefusedNoFlow`. Lý do, xét theo thứ tự:
     - `!nav_calibrated`: "từ chối giữ vị trí: chưa hiệu chuẩn optical flow (để drone đứng yên trên đất 20 s)" (F23);
     - `nav_locked` và `Silence`: "từ chối giữ vị trí: optical flow bị khoá vì mất quá 1 s khi bay (hạ cánh, arm lại)" (F25);
     - `nav_locked` và `Garbage`: "từ chối giữ vị trí: optical flow sai, bị khoá tới lần arm sau";
     - `nav_locked` và `Jump`: "từ chối giữ vị trí: optical flow nhảy bất thường, bị khoá tới lần arm sau" (§14e);
     - `nav_locked` và `LowGap`: "từ chối giữ vị trí: mất optical flow khi bay thấp, bị khoá tới lần arm sau" (§14e);
     - còn lại: "từ chối giữ vị trí: optical flow không hợp lệ".
   - PosHold: Angle, `PilotToAngle`, lý do "giữ góc (R1)".
4. Không bao giờ tự quay lại PosHold. LANDING → FLYING thì ở Angle, vì luật 1 đã ép.

KILL và FAULT return sớm, nên lý do an toàn không bị luật chế độ ghi đè. Riêng luật 1 vẫn chạy để đặt `mode_ = Angle`, nhưng **không** ghi đè `reason_` khi trạng thái vừa đổi trong chu kỳ đó.

### 2.12 `FlightLoop::step()`: chỗ đổi

```text
ctor thêm FlowSource& flow; thành viên: NavEstimator nav_est_, PositionController pos_ctl_,
         SetpointBlender blender_, FlightMode prev_mode_, double last_roll_sp_, last_pitch_sp_, bool sp_limited_.
1. IMU hợp lệ: ...; (DISARMED: gyro_cal_.update; nếu ready() thì set_gyro_bias, như cũ); estimator_.update; alt_est_.predict(...);
              nav_est_.predict(est.q, accel, est.rates, sample->t, dt, in_flight)   // in_flight = prev_state_ ∈ {Flying, Landing}; khoá im lặng F25
3. sau range: if (auto f = flow_.poll_flow()) { r.flow = *f; r.flow_new = true;
                 ground_still = (prev_state_ == Disarmed || prev_state_ == Armed)
                                && gyro_cal_.ready()                                  // F24: bias gyro đã đặt ở bước 1
                                && |est.rates| < gyro_still_rad_s;
                 r.flow_rej = nav_est_.correct(*f, est.q, r.alt, ground_still, /*armed=*/prev_state_ == Armed); }
              r.nav = nav_est_.estimate(r.t); r.v_meas = nav_est_.last_meas(); r.nis = nav_est_.last_nis();
              FsmInput{..., nav_valid = r.nav.valid, nav_locked = r.nav.locked, nav_calibrated = r.nav.calibrated,
                       nav_lock_why = r.nav.lock_why}
              (main_sim: khi r.nav.locked lên 1 lần đầu, in stderr "khoá optical flow: rác",
               "khoá optical flow: mất quá 1 s khi bay", "khoá optical flow: bước nhảy" hoặc
               "khoá optical flow: mất flow khi bay thấp", theo r.nav.lock_why; F25, §14e)
              state = fsm_.update(in); r.mode = fsm_.mode(); r.mode_event = fsm_.mode_event();
              DISARMED → ARMED: nav_est_.reset()
              mode đổi sang PosHold (đang FLYING): pos_ctl_.reset(r.nav, yaw, last_roll_sp_, last_pitch_sp_)
              mode đổi (mọi chiều, đang FLYING):
                 quiet = centred && (r.mode_event == PilotToPosHold || r.mode_event == PilotToAngle)   // F20
                 blender_.start(r.t, last_roll_sp_, last_pitch_sp_, quiet)
              rời FLYING: blender_.cancel()
4. FLYING:  (roll_sp, pitch_sp) = mode == PosHold ? pos_ctl_.update(...) : (pilot.roll_sp, pilot.pitch_sp)
            (PosHold gọi pos_ctl_.update(..., freeze_i = sp_limited_))
            limit_tilt(roll_sp, pitch_sp, max_tilt_sp_deg)
            nếu blender_.active(): blender_.apply(r.t, dt, centred, roll_sp, pitch_sp, sp_limited_)  // §2.9b
            ngược lại sp_limited_ = false
            limit_tilt(roll_sp, pitch_sp, max_tilt_sp_deg)            // AT2: lần kẹp cuối, mọi chế độ
            r.roll_sp_cmd, r.pitch_sp_cmd = …; last_*_sp_ = …
   LANDING: (0, 0) như cũ; last_*_sp_ = 0
   khác:    last_*_sp_ = 0
5. SafetyGate → MotorSink như cũ; r.thrust = cmd.thrust(); r.rpm_cmd = cmd.rpm()
```

### 2.13 `CycleRecord` và `Logger`

`CycleRecord` có thêm:
`FlightMode mode; ModeReason mode_event; bool flow_new; FlowReject flow_rej; FlowSample flow; NavEstimate nav; Vec2 v_meas; double nis; PosCtlOut pos; double roll_sp_cmd, pitch_sp_cmd; MotorRpm rpm_cmd;`

Logger **thêm cột vào cuối** (DictReader của bộ chấm đọc theo tên, nên kịch bản cũ không vỡ):

`mode,mode_event,flow_new,flow_rej,flow_x,flow_y,flow_q,nav_valid,nav_locked,nav_lock_why,nav_cal,fbx,fby,sigma_v,nis,px,py,vx,vy,bx,by,vmx,vmy,pos_phase,px_sp,py_sp,vx_sp,vy_sp,ax_sp,ay_sp,roll_sp_cmd,pitch_sp_cmd,blend_active,true_x,true_y,true_z,true_vx,true_vy,true_vz,true_wx,true_wy,true_wz,rpm_cmd0,rpm_cmd1,rpm_cmd2,rpm_cmd3,rpm_true0,rpm_true1,rpm_true2,rpm_true3,flow_rx_true,flow_ry_true,truth_lag`

Thêm 53 cột (`nav_cal` = `nav.calibrated`, `fbx`, `fby` = `nav.flow_bias` [rad/s], F23; `nav_lock_why` = `nav.lock_why`: 0 không khoá, 1 rác, 2 im lặng, F25; 3 bước nhảy, 4 khoảng trống khi bay thấp, §14e). Dòng log dài gần gấp đôi. Nếu `dropped` > 0 thì tăng `kCapacity` (rủi ro R7).

### 2.14 Kịch bản CSV

`Scenario::load` hiện đòi đúng 11 cột. Đổi thành **đúng 13 cột**: `t,lx,ly,rx,ry,arm,kill,connected,imu_ok,motor_fail,range_ok,r1,flow_fault`.
- `ScenarioRow` thêm `bool r1 = false; int flow_fault = 0;`. `flow_fault` dùng **một** bảng mã chung với `FlowFault`: 0 tốt, 1 im lặng, 2 rác, 3 chất lượng thấp.
- `ScriptedPilot::to_raw` đặt bit `button_mode` theo `r1`. `main_sim` gọi `world.set_flow_fault(FlowFault(row.flow_fault))`.
- 13 CSV cũ: một script chạy một lần, thêm `,0,0` vào mọi dòng. Chuyển hết, không giữ đường tương thích 11 cột.

---

## 3. Sơ đồ

### 3.1 Kiến trúc tổng thể

```mermaid
flowchart LR
  subgraph GZ["Gazebo gz sim 8.15 (vật lý 1 kHz)"]
    PHY["Vật lý DART + va chạm<br/>phòng 300 m"]
    MOT["MulticopterMotorModel x4<br/>trễ ESC: tau = esc.tau_s<br/>lực cản rotor"]
    DRAG["drone::BodyDrag (MỚI)<br/>F = -½ρ CdA |v| v"]
    IMUS["Cảm biến IMU 200 Hz"]
    ODO["OdometryPublisher 200 Hz<br/>pose + twist thân FLU"]
    JSP["JointStatePublisher<br/>ω khớp rotor / 10"]
  end
  subgraph HAL["HAL Gazebo: src/hal/gz (đổi FLU sang FRD/NED chỉ ở đây)"]
    GW["GzWorld<br/>Imu, Range, Flow, MotorSink, Clock<br/>đồng bộ tem (F10)"]
    FS["FlowSim (thuần)<br/>lượng tử, nhiễu, bias, trễ"]
    TOF["ToF giả (có sẵn)"]
    TR["Truth: vel = R(q)·twist<br/>rpm_true = |ω|·10·60/2π"]
  end
  subgraph CORE["Lõi thuần: src/core (200 Hz)"]
    EST["Estimator Mahony"]
    ALT["AltitudeEstimator"]
    NAV["NavEstimator (MỚI)<br/>v, b, p, P_v, NIS<br/>khoá: rác, mất flow > 1 s khi bay,<br/>bước nhảy rad/s, khoảng trống khi bay thấp"]
    FCAL["FlowBiasCalibrator (MỚI)<br/>bias flow trên đất, 20 s<br/>sau khi gyro đã hiệu chuẩn<br/>(trong NavEstimator)"]
    MAP["PilotMapper<br/>+stick_fwd/right, R1"]
    FSM["FlightStateMachine<br/>+FlightMode"]
    PC["PositionController (MỚI)"]
    BLEND["SetpointBlender (MỚI)<br/>dải yên chỉ khi bấm R1<br/>slew 30°/s"]
    LIM["limit_tilt cuối<br/>≤ 30° (AT2)"]
    ATT["AttitudeController"]
    RATE["RateController + Mixer"]
    ALTC["AltitudeController"]
    GATE["SafetyGate<br/>SafeCommand: thrust + rpm"]
    RPM["thrust_to_rpm (MỚI)<br/>dùng chung với ESC thật"]
  end
  LOG["Logger + Truth<br/>(chỉ log và chấm)"]

  IMUS -- "IMU" --> GW
  ODO -- "pose, twist" --> GW
  JSP -- "joint_state" --> GW
  GW --> FS
  GW --> TOF
  GW --> TR
  GW -- "ImuSample" --> EST
  GW -- "ImuSample" --> NAV
  TOF -- "RangeSample" --> ALT
  FS -- "FlowSample" --> NAV
  EST --> ALT
  EST --> NAV
  ALT --> NAV
  FCAL -- "bias flow, calibrated" --> NAV
  NAV -- "tốc độ ảnh đã bù quay" --> FCAL
  FSM -- "trạng thái: trên đất, ARMED, đang bay" --> NAV
  EST -- "gyro đã hiệu chuẩn (ready)" --> NAV
  ALT --> ALTC
  MAP --> FSM
  NAV -- "nav_valid, nav_locked, nav_calibrated" --> FSM
  FSM -- "mode" --> PC
  NAV --> PC
  MAP --> PC
  PC -- "roll/pitch đặt (PosHold)" --> BLEND
  MAP -- "roll/pitch đặt (Angle)" --> BLEND
  FSM -- "mode_event (R1 hay lỗi)" --> BLEND
  BLEND --> LIM
  LIM -- "roll/pitch đặt" --> ATT
  ATT --> RATE
  ALTC --> RATE
  RATE -- "thrust[4]" --> GATE
  GATE --> RPM
  RPM -- "rpm[4]" --> GATE
  GATE -- "SafeCommand.rpm()" --> GW
  GW -- "Actuators rad/s" --> MOT
  MOT --> PHY
  DRAG --> PHY
  TR -. "Truth" .-> LOG
  CORE -. "CycleRecord" .-> LOG
```

### 3.2 Vòng lặp chính (một chu kỳ 5 ms)

```mermaid
flowchart TD
  A["GzWorld.wait_sample: bước 5 ms<br/>chờ IMU mới, rồi tem odom và joint_state &gt;= tem IMU<br/>FlowSim.accumulate(truth)"] --> B{"Mẫu IMU hợp lệ?"}
  B -- "có" --> C["Mahony.update<br/>Alt.predict<br/>Nav.predict(q, f, ω, t, dt, đang bay)<br/>đang bay, quá 1 s không nhận mẫu: khoá"]
  B -- "không" --> D["bad_samples++"]
  C --> E["Đo chu kỳ, overrun"]
  D --> E
  E --> F["range.poll → Alt.correct"]
  F --> G["flow.poll_flow → Nav.correct<br/>quality, tầm, nghiêng<br/>trên đất yên và gyro đã hiệu chuẩn: hiệu chuẩn bias<br/>bay: bước nhảy / khoảng trống (§14e), trừ bias, NIS, khoá"]
  G --> H["PilotMapper → PilotCmd<br/>+stick_fwd, stick_right, R1"]
  H --> I["FSM.update<br/>KILL &gt; FAULT &gt; trạng thái &gt; chế độ"]
  I --> J{"Đổi chế độ?"}
  J -- "sang PosHold" --> K["PosCtl.reset bumpless<br/>Blender.start(sp cũ, quiet = cần ở giữa và bấm R1)"]
  J -- "sang Angle (R1, FlowLost, FlowLocked)" --> K2["Blender.start(sp cũ, quiet = cần ở giữa và bấm R1)<br/>lui vì lỗi: quiet = false"]
  J -- "không" --> L{"Trạng thái?"}
  K --> L
  K2 --> L
  L -- "FLYING, PosHold" --> M["PosCtl.update<br/>P vị trí, PI vận tốc, a → góc"]
  L -- "FLYING, Angle" --> N["Góc đặt = cần phải x 30°"]
  L -- "LANDING" --> O["Góc đặt = 0"]
  L -- "khác" --> R
  M --> P["limit_tilt &lt;= 30° (AT2)<br/>Blender: dải yên 3.5° trong 1 s chỉ khi quiet<br/>|Δ góc đặt| &lt;= 30°/s·dt tới khi bám kịp<br/>limit_tilt cuối &lt;= 30°"]
  N --> P
  O --> Q
  P --> Q["AltCtl → collective<br/>AttCtl → RateCtl → Mixer"]
  Q --> R["SafetyGate.apply → SafeCommand<br/>rpm = thrust_to_rpm(thrust)"]
  R --> S["GzWorld.write: ω = rpm·2π/60 → Actuators"]
  S --> T["Logger.push(CycleRecord, Truth)"]
```

### 3.3 State machine và chế độ

```mermaid
stateDiagram-v2
  state "DISARMED (mode = Giữ góc)" as DISARMED
  state "ARMED (mode = Giữ góc)" as ARMED
  state "LANDING (mode = Giữ góc, góc đặt = 0)" as LANDING
  state "FAULT (motor = 0, mode = Giữ góc)" as FAULT
  [*] --> DISARMED
  DISARMED --> ARMED: "arm L2+R2 giữ 1 s, Nav.reset"
  ARMED --> DISARMED: "disarm, mất tay cầm, tự disarm 5 s"
  ARMED --> FLYING: "cần trái lên, vào ở Giữ góc"
  state FLYING {
    state "Giữ góc" as F_ANGLE
    state "Giữ vị trí" as F_POS
    [*] --> F_ANGLE
    F_ANGLE --> F_POS: "R1 và nav_valid"
    F_ANGLE --> F_ANGLE: "R1 khi nav không hợp lệ, bị khoá hoặc chưa hiệu chuẩn flow: từ chối, ghi lý do"
    F_POS --> F_ANGLE: "R1"
    F_POS --> F_ANGLE: "nav_valid rơi: flow mất quá flow_timeout_s (0.18 s) hoặc bị khoá (AT3)"
  }
  FLYING --> LANDING: "mất tay cầm hoặc mất độ cao, ép Giữ góc"
  LANDING --> FLYING: "phi công lấy lại, ở Giữ góc"
  FLYING --> ARMED: "đã đáp, ép Giữ góc"
  LANDING --> DISARMED: "chạm đất hoặc hết giờ"
  ARMED --> FAULT: "lỗi IMU, vòng lặp, nghiêng"
  FLYING --> FAULT: "lỗi IMU, vòng lặp, nghiêng quá 60 độ"
  LANDING --> FAULT: "lỗi IMU, vòng lặp, nghiêng"
  FAULT --> DISARMED: "xác nhận lỗi"
  ARMED --> DISARMED: "KILL"
  FLYING --> DISARMED: "KILL"
  LANDING --> DISARMED: "KILL"
```

Pha bên trong Giữ vị trí:

```mermaid
stateDiagram-v2
  state "Move: v đặt theo cần" as MOVE
  state "Brake: v đặt = 0" as BRAKE
  state "Hold: chốt p đặt, P vị trí" as HOLD
  [*] --> BRAKE: "reset khi vào PosHold"
  BRAKE --> HOLD: "tốc độ ước lượng dưới 0.2 m/s hoặc quá 3 s"
  BRAKE --> MOVE: "gạt cần phải"
  HOLD --> MOVE: "gạt cần phải"
  MOVE --> BRAKE: "thả cần phải"
```

Trạng thái của `NavEstimator` (cái quyết định `nav_valid`). Hiệu chuẩn bias (`cal_ok`) sống qua `reset()`; mọi trạng thái khác bị `reset()` xoá lúc arm. Mọi mẫu trước khi gyro hiệu chuẩn xong không vào hiệu chuẩn (F24). Có bốn đường vào khoá: rác (NIS), im lặng quá 1 s khi bay (F25), bước nhảy rad/s giữa hai mẫu liền nhau, và khoảng trống khi bay thấp (§14e).

```mermaid
stateDiagram-v2
  state "Chưa hiệu chuẩn bias (cal_ok = false; mẫu trước khi gyro hiệu chuẩn bị bỏ)" as N_CAL
  state "Đã hiệu chuẩn, chưa khởi tạo (trên đất)" as N_INIT
  state "NotInit: đã cất cánh mà chưa khởi tạo (tới lần arm sau)" as N_NOTINIT
  state "Đang nhận (accepted < flow_min_updates)" as N_ACQ
  state "Hợp lệ" as N_OK
  state "Hết hạn (quá flow_timeout_s theo tem FlowSample.t)" as N_STALE
  state "Khoá (tới lần arm sau): Garbage, Silence, Jump, LowGap" as N_LOCK
  [*] --> N_CAL: "khởi động"
  N_CAL --> N_INIT: "trên đất, gyro đã hiệu chuẩn (gyro_cal_s = 2 s) rồi yên liên tục flow_cal_s = 20 s, |bias| ≤ flow_bias_max_rad_s"
  N_CAL --> N_NOTINIT: "cất cánh khi chưa hiệu chuẩn (R1 bị từ chối, lý do: chưa hiệu chuẩn)"
  N_INIT --> N_OK: "ARMED, đứng yên, flow_min_updates mẫu có flow tịnh tiến trung bình nhỏ: v = 0"
  N_INIT --> N_NOTINIT: "cất cánh khi chưa khởi tạo"
  N_NOTINIT --> N_CAL: "đáp, arm lại (reset), cal_ok = false"
  N_NOTINIT --> N_INIT: "đáp, arm lại (reset), cal_ok = true"
  N_ACQ --> N_OK: "đủ flow_min_updates, sigma_v nhỏ"
  N_OK --> N_STALE: "không nhận mẫu nào trong flow_timeout_s"
  N_ACQ --> N_STALE: "không nhận mẫu nào trong flow_timeout_s"
  N_STALE --> N_ACQ: "d ≥ flow_gap_min_d_m (0.8 m), mẫu qua cổng NIS trong vòng 1 s, accepted = 1"
  N_STALE --> N_LOCK: "đang bay, quá flow_silence_lock_s = 1 s không nhận mẫu nào (F25, lý do Silence)"
  N_OK --> N_LOCK: "flow_lockout_n mẫu liên tiếp trượt NIS (lý do Garbage)"
  N_ACQ --> N_LOCK: "flow_lockout_n mẫu liên tiếp trượt NIS (lý do Garbage)"
  N_STALE --> N_LOCK: "flow_lockout_n mẫu liên tiếp trượt NIS (lý do Garbage)"
  N_OK --> N_LOCK: "hai mẫu liền nhau lệch quá 1.25 rad/s, kể cả trên đất (lý do Jump)"
  N_ACQ --> N_LOCK: "hai mẫu liền nhau lệch quá 1.25 rad/s (lý do Jump)"
  N_STALE --> N_LOCK: "đang bay, flow có lại khi d dưới 0.8 m (lý do LowGap)"
  N_OK --> N_LOCK: "đang bay, thiếu mẫu rồi có lại khi d dưới 0.8 m (lý do LowGap)"
  N_LOCK --> N_INIT: "đáp, arm lại (reset)"
  N_OK --> N_INIT: "đáp, arm lại (reset)"
  N_ACQ --> N_INIT: "đáp, arm lại (reset)"
  N_STALE --> N_INIT: "đáp, arm lại (reset)"
```

---

## 4. Thuật toán (có đơn vị)

### 4.1 Optical flow → vận tốc (`NavEstimator::correct`)

Ký hiệu: `R` là ma trận của `q` (thân → NED). `c = R₂₂` = cos(nghiêng). ω̄ [rad/s] là **trung bình gyro đã trừ bias trên đúng cửa sổ của mẫu** `(f.t − f.dt, f.t]`, lấy từ lịch sử gyro theo tem IMU. Nhờ vậy trễ cảm biến (`latency_s`) không làm lệch phần bù quay. Nếu cửa sổ không có mẫu gyro nào thì trả `NoGyro`.

```text
Mô hình cảm biến (sàn phẳng, điểm giữa ảnh, sensor ở gốc thân) — FlowSim và NavEstimator dùng CÙNG dấu:
  r_x = −v_bx/d − ω_y        r_y = −v_by/d + ω_x                                 [rad/s]
  (đứng yên, ngóc mũi ω_y > 0 → ảnh trôi về −x;  bay tới v_bx > 0 → ảnh trôi về −x)
FlowSim:  flow = round_dư( ((1+scale_err)·r + bias + N(0, noise))·dt / count_rad )·count_rad   [rad]

Khoảng cách dọc trục z thân:  d = (h + range_offset_m) / c                       [m]
Tốc độ góc ảnh:               r = flow / dt                                       [rad/s]
Tốc độ ảnh tịnh tiến (đã bù quay):  u = (r_x + ω̄_y ,  r_y − ω̄_x)                  [rad/s]
Hiệu chuẩn trên đất (F23):    cal_.add(u·dt, dt, on_ground_still)   (trước bước khởi tạo / cổng)
Trừ bias:                     u_c = u − cal_.bias()                               [rad/s]
Vận tốc thân đo được:         v_bx = −d·u_c,x    v_by = −d·u_c,y                  [m/s]
Thành phần z thân từ độ cao (NED, xuống = +, alt.vz dương = lên):
                              v_D = −alt.vz;   v_bz = (v_D − R₂₀·v_bx − R₂₁·v_by) / R₂₂      [m/s]
Sang hệ L:                    v_meas = (R·v_b)ₓᵧ                                  [m/s]
Phương sai đo (lượng tử tính đủ một count, để mẫu 1 count không bao giờ bị cổng loại):
  σ_m² = (d·flow_noise_rad_s)² + (d·flow_count_rad/dt)² + flow_noise_floor_m_s²   [m²/s²]
```

Bỏ mẫu theo thứ tự sau. Mẫu bị bỏ không cập nhật `last_fix_t_`, nên vẫn đếm vào thời hạn AT3. Hiệu chuẩn bias (F23) chỉ dùng mẫu qua được bước 2–7; mẫu bị bỏ ở bước 2–7 không vào hiệu chuẩn. Bước 1 (`Locked`) không chặn hiệu chuẩn: mẫu bị khoá vẫn luôn vào `cal_.add` nếu qua được bước 2–7, dù khoá có từ chuyến trước hay vừa đặt trên đất trong lần ARMED này (`Jump`, §14e). Khoá im lặng (F25) đặt trong `predict()` theo thời gian, không ở đây; từ lúc đó bước 1 trả `Locked`. Trên đất, mẫu qua bước 2–7 vào hiệu chuẩn rồi đi tiếp vào bước khởi tạo (§4.2); nếu chưa `cal_.ok()` thì trả `NoCal`.
1. `locked_`: trả `Locked`.
2. `quality < flow_quality_min`: `Quality`.
3. `!alt.valid`: `NoAlt`.
4. `d ∉ [flow_min_range_m, flow_max_range_m]`: `Range`.
5. `c < cos(flow_max_tilt_deg)`: `Tilt`.
6. `dt ≤ 0`, hoặc có giá trị không hữu hạn: `NonFinite`.
7. Không có gyro trong cửa sổ: `NoGyro`.
8. Bộ phát hiện bước nhảy (§4.2, §14e), chỉ khi `initialized_`: `Jump` hoặc `Gap`, cả hai đặt khoá. Mẫu qua bước 2–7 luôn thành mẫu trước của chuỗi, kể cả khi bước 8 hoặc 9 loại nó.
9. Cổng NIS (§4.2): `Gate`.

### 4.2 Lọc bù ngang, phương sai, cổng NIS, khoá (mỗi trục N, E)

```text
Dự đoán (mỗi chu kỳ IMU, dt ≈ 0.005 s):
  a   = (R·f_b)ₓᵧ − b̂                    [m/s²]   (NED: trọng lực không có thành phần ngang)
  p̂  += v̂·dt + ½·a·dt²                   [m]
  v̂  += a·dt                             [m/s]
  P_v = min(P_v + nav_acc_psd²·dt, nav_pv_max)   [m²/s²]
  Khoá im lặng (F25):  in_flight && initialized_ && !locked_ && t − last_fix_t_ > flow_silence_lock_s
                       → locked_ = true, lock_why_ = Silence

Mẫu flow đã qua bước 1–7, với Δ = f.dt (kẹp ≤ `flow_dt_max_s` = 0.05 s):
  Bộ phát hiện bước nhảy (bước 8, §14e). u = tốc độ ảnh đã bù quay, chưa trừ bias (§4.1), 2 trục [rad/s]:
     nếu initialized_ && jump_has_prev_:
        liền = (f.t − jump_prev_t_ ≤ 1.5·f.dt)
        nếu liền || (on_ground_still && jump_prev_still_):
           nếu max_trục |u − jump_prev_u_| > flow_jump_max_rad_s:   locked_ = true, lock_why_ = Jump (nếu chưa có); trả Jump
        ngược lại nếu !on_ground_still && d < flow_gap_min_d_m:      locked_ = true, lock_why_ = LowGap (nếu chưa có); trả Gap
        (còn lại: khoảng trống ở d ≥ 0.8 m, hoặc trên đất mà mẫu trước chưa yên: không kiểm, chuỗi bắt đầu lại)
     jump_prev_t_ = f.t; jump_prev_u_ = u; jump_prev_still_ = on_ground_still; jump_has_prev_ = true
     (cập nhật chuỗi với MỌI mẫu qua bước 2–7, kể cả lúc chưa khởi tạo, và trước khi trả Jump/Gap)
  nếu chưa khởi tạo kể từ reset (F18):
     on_ground_still && !armed  hoặc  on_ground_still && armed && !cal_.ok():  trả NoCal (chỉ hiệu chuẩn)
     on_ground_still && armed && cal_.ok():
        gom flow_min_updates mẫu liên tiếp; u = tốc độ ảnh đã bù quay, CHƯA trừ bias (§4.1);
        nếu |trung bình u| ≤ flow_init_rate_max:  v̂ = 0 (đang đứng trên đất), P_v = σ_m², initialized_ = true,
           accepted_ = flow_min_updates, last_fix_t_ = f.t;  ngược lại: xoá bộ gom (init_sum_ = 0, init_n_ = 0), gom lại từ đầu.
     !on_ground_still (đã cất cánh mà chưa khởi tạo): trả NotInit; nav không hợp lệ tới lần arm sau.
     (Trên đất khi gyro chưa hiệu chuẩn xong hoặc đang rung, F24, cũng là !on_ground_still và trả NotInit.
      Vô hại: chỉ khởi tạo khi ARMED và đứng yên, nên chưa có trạng thái nào bị giữ lại.)
  nếu f.t − last_fix_t_ > flow_timeout_s:  accepted_ = 0
  P_v của cổng (F26):  nếu gate_run_ == 0 hoặc mẫu này vừa bắt đầu lại chuỗi sau khoảng trống (nhánh 3):  P_gate_ = P_v
                       ngược lại (đang loại liên tiếp): P_gate_ giữ nguyên, KHÔNG nới theo P_v đang tăng
  e   = v_meas − v̂  (2 trục)             S = P_gate_ + σ_m²        NIS = |e|² / S
  NIS > flow_gate_sigma²  →  Gate; gate_run_++; nếu gate_run_ ≥ flow_lockout_n thì locked_ = true
  ngược lại (nhận):
    κ   = min(1, 2Δ/τ_v)
    v̂  += κ·e                            [m/s]
    b̂  −= (Δ/τ_v²)·e,  kẹp |b̂| ≤ acc_bias_max      [m/s²]
    P_v = (1−κ)²·P_v + κ²·σ_m²
    gate_run_ = 0; accepted_++; last_fix_t_ = f.t
```

Đa thức đặc trưng là `s² + (2/τ_v)s + 1/τ_v²`: nghiệm kép tại `1/τ_v`, tắt dần tới hạn. Vị trí không được hiệu chỉnh (dead reckoning).

**Kiểm cổng bằng số** (τ_v = 0.3 s, flow 100 Hz nên Δ = 0.01 s và κ = 0.067, `nav_acc_psd` = 0.3 m/s^1.5, gate 4σ):

| d | σ_m | P_v ổn định (trước cập nhật) | √S | Cửa cổng 4√S | Lệch 1 count (d·c/dt) → NIS | Rác +2.5 rad/s → lệch, NIS |
|---|---|---|---|---|---|---|
| 1 m | 0.217 m/s | 0.0086 | 0.236 m/s | 0.94 m/s | 0.21 m/s → 0.8 (nhận) | 2.5 m/s → 112 (loại) |
| 4 m (tầm tối đa) | 0.864 m/s | 0.033 | 0.883 m/s | 3.53 m/s | 0.84 m/s → 0.9 (nhận) | 10 m/s → 128 (loại) |

**Khởi tạo chỉ trên đất (F18).** Rác hằng số có sẵn từ trước mẫu đầu tiên thì không có bước nhảy nào để cổng NIS bắt. Vì vậy chỉ khởi tạo khi ARMED và đứng yên, lúc vận tốc thật bằng 0: đặt v̂ = 0 (không lấy v_đo), và chỉ khi flow tịnh tiến trung bình (chưa trừ bias) của `flow_min_updates` mẫu ≤ `flow_init_rate_max` (0.15 rad/s). Rác +2.5 rad/s từ lúc arm thì không bao giờ khởi tạo được: hiệu chuẩn đã từ chối trước (|m| > `flow_bias_max_rad_s`), và kiểm 0.15 rad/s là lớp thứ hai. Nav không hợp lệ cả chuyến bay, R1 bị từ chối. Rác hằng số ≤ `flow_bias_max_rad_s` (0.02 rad/s) có từ lúc hiệu chuẩn thì bị coi là bias và bị trừ đi (R12).

**Hiệu chuẩn bias flow trên đất (F23, phương án a).**
- Điều kiện mỗi mẫu: `state ∈ {DISARMED, ARMED}`, **`gyro_cal_.ready()`** (bias gyro đã đặt, F24), `|rates| < gyro_still_rad_s` (cùng ngưỡng với hiệu chuẩn gyro), và mẫu qua bước 2–7 của §4.1. Thiếu một điều kiện thì cửa sổ xoá, nên mọi mẫu trước khi gyro hiệu chuẩn xong (≈ 0–2 s đầu) đều bị bỏ. Bước 4 bảo đảm `d ≥ flow_min_range_m`: trên đất d = `range_offset_m` 0.10 m ≥ 0.08 m.
- Ước lượng: `bias = Σ(u·dt) / Σdt` trên cửa sổ đứng yên liên tục, cần `Σdt ≥ flow_cal_s` = 20 s. Gyro mất yên hoặc cất cánh thì xoá cửa sổ, giữ bias cũ. Bias đông cứng từ lúc rời ARMED.
- Trên đất v thật = 0 và ω thật ≈ 0, nên `u` chỉ còn bias flow, nhiễu, phần dư lượng tử, và bias gyro còn sót. Bias gyro còn sót là hằng nên cũng bị trừ luôn (có lợi).
- Hiệu chuẩn không phải điều kiện để arm, nên 13 kịch bản cũ (arm lúc 2.5 s) không đổi (TC8). ARMED tự disarm sau 5 s, nên phần lớn hiệu chuẩn diễn ra ở DISARMED. Vì vậy `reset()` lúc arm không được xoá nó.

Bias còn sót sau hiệu chuẩn, mỗi trục (FlowSim: nhiễu σ_r = 0.05 rad/s mỗi mẫu 10 ms, bias hằng, không trôi):

```text
Nhiễu:     σ_b = σ_r·√(T_flow / T_cal) = σ_r / √N,  N = T_cal / T_flow                 [rad/s]
Lượng tử:  |e_q| ≤ flow_count_rad / T_cal   (phần dư mang sang nên tổng chỉ lệch ≤ 1 count)  [rad/s]
Gyro:      σ_g = 0.0024/√2 rad/s mỗi mẫu flow (2 mẫu IMU), sau trung bình còn ≈ 4e-5 rad/s: bỏ qua
Bias gyro chưa trừ (F24): 0, vì cửa sổ chỉ mở sau gyro_cal_.ready(). Còn sót: lịch sử gyro (≤ 0.15 s)
           của vài mẫu flow đầu có thể chứa rates trước lúc đặt bias: ≤ 0.005·0.15/20 ≈ 4e-5 rad/s: bỏ qua.
           Nếu không chờ: ≈ 0.005·2/24 ≈ 4e-4 rad/s (1σ) → d·T·σ ≈ 0.014 m mỗi trục (số của giám khảo)
Trôi bias: 0 trong sim (bias hằng). Bias thật có trôi thì cộng d·ḃ·(T_cal/2 + T) (U4)
Trôi vị trí do bias còn sót sau T giây bay ở độ cao d:   d·T·σ_b                         [m]
```

| `T_cal` | N mẫu | σ_b (rad/s) | Trôi 1σ mỗi trục sau 30 s, d = 1.1 m | Lượng tử, hypot 2 trục |
|---|---|---|---|---|
| 2 s (như gyro_cal) | 200 | 0.0035 | 0.117 m (lớn hơn cả bias 0.003 không trừ) | 0.049 m |
| 5 s | 500 | 0.0022 | 0.074 m | 0.020 m |
| 10 s | 1000 | 0.0016 | 0.052 m | 0.010 m |
| **20 s (chọn)** | 2000 | 0.0011 | **0.037 m** | 0.005 m |

Cửa sổ ngắn làm TC5 xấu đi, vì phần nhiễu còn sót cũng tích phân tuyến tính như một bias. Chọn `flow_cal_s` = 20 s [chon]: tốn 20 s chờ trên đất, đổi lấy biên TC5 (§7.2). Số này cần người dùng duyệt (§15).


**Khoá (sửa lỗ của A, của B, và F25).** Rác hằng số (+2.5 rad/s, chất lượng cao) chỉ phát hiện được ở bước nhảy. Sau bước nhảy, nó không phân biệt được với một vận tốc hằng thật. Nếu có bất kỳ cơ chế tự nhận lại nào thì rác sẽ lọt lại và lần bấm R1 kế tiếp sẽ được chấp nhận. Các cơ chế đó là:
- khởi tạo lại sau N lần loại (B);
- "mẫu tốt đầu tiên lấy luôn" khi không hợp lệ (A);
- để `P_v` tăng mãi tới khi cổng nới ra: im lặng dài rồi rác (F25).

Vì vậy có bốn khoá. Cả bốn giữ **tới lần arm sau**, và trong thời gian đó R1 luôn bị từ chối:
1. **Khoá vì rác** (`Garbage`): `flow_lockout_n` mẫu liên tiếp trượt NIS (mặc định 10, khoảng 0.1 s).
2. **Khoá vì im lặng** (`Silence`, F25, người dùng chốt): đang bay (FLYING hoặc LANDING), quá `flow_silence_lock_s` = 1.0 s không nhận mẫu nào, tính từ `last_fix_t_`. Im lặng, chất lượng thấp, ngoài tầm, nghiêng > 35°, mất độ cao đều tính. Khoá theo thời gian, nên chặn cơ chế thứ ba ở mọi d.
3. **Khoá vì bước nhảy** (`Jump`, §14e, người dùng chọn): hai mẫu liền nhau có tốc độ ảnh đã bù quay lệch quá `flow_jump_max_rad_s` = 1.25 rad/s ở một trục. Một mẫu là đủ. Không phụ thuộc `P_v`. Chứng minh ở mục "Bộ phát hiện bước nhảy" dưới đây.
4. **Khoá vì khoảng trống khi bay thấp** (`LowGap`, §14e): đang bay, thiếu ít nhất một mẫu rồi flow có lại khi d < `flow_gap_min_d_m` = 0.8 m. Ở đó không cơ chế nào kiểm được mẫu đầu sau khoảng trống.

Im lặng ngắn hơn 1 s ở d ≥ 0.8 m thì **không** khoá. Khi flow có lại, `P_v` chỉ lớn thêm ≤ 0.09 m²/s², mẫu sạch được nhận, và phải tích đủ `flow_min_updates` mới hợp lệ. Ở d < 0.8 m thì khoá 4 đặt ngay khi flow có lại. Chính sách này đổi tính sẵn sàng của giữ vị trí lấy an toàn, nên cần người dùng duyệt (§15, R9).

**Vì sao 1 s (F25, bằng số).** Khi không nhận mẫu, `P_v` tăng `nav_acc_psd²` = 0.09 m²/s² mỗi giây. Rác +2.5 rad/s ở khoảng cách d cho lệch e ≈ 2.5·d m/s. Nó lọt cổng khi NIS = e²/(P_v + σ_m²) ≤ 16. Im lặng cần để lọt: s* = (e²/16 − σ_m² − P_v,ổn định)/0.09.
- Ở d = 1.1 m (độ cao bay của các kịch bản): σ_m² ≈ 0.057, P_v ≈ 0.009, s* ≈ (0.473 − 0.066)/0.09 ≈ **4.5 s**. Đúng số của giám khảo: im lặng 5 s cho NIS ≈ 14.6 < 16.
- Chọn **1 s**: biên **> 4 lần** ở d = 1.1 m. Sau 1 s im lặng ở d = 1.1 m: S ≈ 0.156, NIS ≈ 48.6, gấp 3 ngưỡng.

Rác +2.5 rad/s tới sau im lặng s, theo d (Δ = 0.01 s, κ = 0.067, gate 16; "lọt" = NIS ≤ 16, được nhận):

| d (m) | h ≈ d − 0.1 (m) | e = 2.5·d (m/s) | σ_m² | P_v ổn định | NIS, s = 0 | NIS, s = 0.18 s | NIS, s = 1 s | s* (im lặng cần để lọt) |
|---|---|---|---|---|---|---|---|---|
| 0.08 | ≈ 0 | 0.20 | 0.0007 | 0.0070 | 5.2 (lọt) | 1.7 (lọt) | 0.4 (lọt) | lọt ngay |
| 0.10 | 0 (trên đất) | 0.25 | 0.0009 | 0.0070 | 7.9 (lọt) | 2.6 (lọt) | 0.6 (lọt) | lọt ngay |
| 0.15 | 0.05 | 0.38 | 0.0014 | 0.0070 | 16.6 | 5.7 (lọt) | 1.4 (lọt) | ≈ 0 s |
| 0.2 | 0.10 | 0.50 | 0.0023 | 0.0071 | 26.8 | 9.8 (lọt) | 2.5 (lọt) | 0.07 s |
| 0.3 | 0.20 | 0.75 | 0.0046 | 0.0071 | 47.9 | 20.1 | 5.5 (lọt) | 0.26 s |
| 0.4 | 0.30 | 1.00 | 0.0079 | 0.0073 | 66.2 | 31.9 | 9.5 (lọt) | 0.53 s |
| 0.54 | 0.44 | 1.35 | 0.0140 | 0.0075 | 85.0 | 48.4 | 16.4 | 1.03 s |
| 0.6 | 0.50 | 1.50 | 0.0172 | 0.0076 | 90.9 | 54.9 | 19.6 | 1.29 s |
| 0.8 | 0.70 | 2.00 | 0.0302 | 0.0080 | 104.6 | 73.5 | 31.2 | 2.35 s |
| 1.1 | 1.00 | 2.75 | 0.0568 | 0.0089 | 115.1 | 92.3 | 48.6 | **4.52 s** |
| 2.0 | 1.90 | 5.00 | 0.187 | 0.0134 | 124.9 | 115.5 | 86.1 | 15.1 s |
| 2.6 | 2.50 (trần) | 6.50 | 0.315 | 0.0179 | 126.8 | 120.9 | 99.8 | 25.6 s |
| 4.0 | 3.90 | 10.0 | 0.746 | 0.0327 | 128.4 | 125.8 | 115.1 | không bao giờ (P_v kẹp 4.0) |

Bảng trên chỉ nói về **cổng NIS**. Kết luận cho riêng cổng NIS, theo d trong [0.08, 4] m:
- **Im lặng ≥ 1 s rồi rác:** khoá vì im lặng đã đặt ở giây thứ 1, với **mọi d**. Rác tới sau đó trả `Locked`. Đây là lỗ F25, đã bịt.
- **Im lặng < 1 s rồi rác:** NIS tất định (sai số v̂ = 0) > 16 khi d ≥ 0.54 m; ≥ 31 khi d ≥ 0.8 m. Nhưng tính cả sai số v̂ lớn lên trong lúc im lặng thì cổng vẫn lọt vài % ở d = 0.8–0.9 m khi s gần 1 s (F26, "Tính lại cổng NIS" dưới đây).
- **Không im lặng:** NIS của mẫu rác **đầu** là 26.8 ở d = 0.2 m, 16.6 ở 0.15 m, lọt khi d < 0.15 m. Bản trước (vòng 5) viết "NIS ≥ 26.8 khi d ≥ 0.2 m" là **sai**: trong lúc loại liên tiếp `P_v` tăng 0.0009 m²/s² mỗi mẫu, nên ở d = 0.2 m NIS mẫu 10 chỉ còn 14.3 < 16 và rác được nhận trước khi khoá (F26). Từ F26 cổng dùng `P_gate_` cố định trong chuỗi loại, nên NIS tất định giữ 26.8 cả chuỗi. Monte Carlo (sai số v̂, nhiễu, lượng tử) vẫn lọt 26% ở d = 0.2 m, 0.97% ở 0.3 m, 0 từ 0.45 m (bảng F26 dưới đây).
- **Cổng NIS một mình để lại ba lỗ ở d nhỏ** (ghi ở vòng 5 trước §14e, commit 58ccb10): (1) rác bắt đầu trong ≈ 0.15 s cuối trước cất cánh; (2) không im lặng, d < 0.15 m (h < 5 cm); (3) mất flow s < 1 s rồi rác, d < d*(s): 0.26 m nếu s ≤ 0.18 s, 0.39 m nếu s = 0.5 s, 0.54 m nếu s gần 1 s. Lý do gốc: ở d nhỏ, 2.5 rad/s chỉ là 2.5·d m/s, nhỏ hơn bất định của bộ lọc. Rác đã nhận thì leo cao cổng cũng không bắt (mô phỏng bộ lọc: NIS lớn nhất 8.3–10.5 < 16, v̂ lệch 2.75 m/s ở 1.1 m). §14e bịt ba lỗ này bằng bộ phát hiện bước nhảy và luật khoảng trống dưới đây.
- **Rác bắt đầu trên đất thì bị chặn** (cơ chế khác, không phải NIS). Theo hợp đồng `FlowBiasCalibrator::add` (§2.8), khi `on_ground_still` còn đúng (DISARMED và ARMED đứng yên) và `cal_t_ ≥ flow_cal_s`, trung bình cả cửa sổ được tính lại ở **mỗi** mẫu. Rác +2.5 rad/s đẩy |m| qua `flow_bias_max_rad_s` sau Δt_g ≈ (0.02 − 0.003)·cal_t/2.5; với cal_t ≈ 22 s của kịch bản là ≈ **0.15 s**. Khi đó `cal_ok_ = false`, `valid = false` cả chuyến bay, R1 bị từ chối. Trước khi khởi tạo thì kiểm `flow_init_rate_max` cũng chặn (F18). Rác ngắn hơn Δt_g trên đất bị hấp thụ một phần vào bias (≤ 0.02 rad/s, R12). Từ §14e, sau khi khởi tạo (ARMED), bộ phát hiện bước nhảy bắt rác trên đất ngay ở mẫu đầu, trước cả hiệu chuẩn. Hai cơ chế không mâu thuẫn: mẫu rác vẫn vào hiệu chuẩn (bước 1 `Locked` không chặn hiệu chuẩn), nên `cal_ok_` cũng rơi, **nhưng chỉ khi drone còn đứng trên đất ≥ Δt_g sau khi rác bật**. Rác bật < Δt_g trước cất cánh (lỗ 1 cũ) thì hiệu chuẩn dừng lúc cất cánh với \|m\| < 0.02, `cal_ok_` giữ 1, và chỉ `Jump` chặn.

**Bộ phát hiện bước nhảy flow (§14e, người dùng chọn).** Rác của FlowSim là một bước +2.5 rad/s trên tốc độ ảnh. Tính bằng rad/s thì bước này **không co lại theo d**, khác cổng NIS tính bằng m/s. Chuyển động thật làm tốc độ ảnh đổi liên tục, với tốc độ bị vật lý chặn. Ngưỡng đặt giữa hai thứ đó.

```text
Mỗi mẫu qua bước 2–7 (chuỗi), khi initialized_:
  Δu = u_k − u_{k−1}   mỗi trục [rad/s]; u đã bù quay, CHƯA trừ bias (bias hằng triệt tiêu trong hiệu)
  Thật:  Δu = x          Rác bước:  Δu = 2.5 + x          |x| ≤ B(d) = F + P(d)  (cận dưới đây)
  Không khoá oan nếu B < J.   Bắt rác nếu 2.5 − B > J.   Cả hai đúng khi B < 1.25.
  Chọn J = flow_jump_max_rad_s = 2.5/2 = 1.25 rad/s  [chon]  (≈ 5.95 count ở 100 Hz, 1 count = 0.0021/0.01 = 0.21 rad/s:
       không có quay thì phải lệch ≥ 6 count mới khoá)
```

Sàn nhiễu F, mỗi trục, không phụ thuộc d:

| Nguồn | Cách tính | Sim (rad/s) | Thật (rad/s) |
|---|---|---|---|
| Lượng tử có mang phần dư | sai số mẫu k là r_{k−1} − r_k, \|r\| ≤ c/2, nên hiệu hai mẫu ≤ 2 count | 0.42 | 0.42 (nếu `count_rad` = 0.0021, U1) |
| Nhiễu trắng của hai mẫu | σ của hiệu = √(σ₁² + σ₂²); FlowSim rút cùng σ = 0.05 mỗi mẫu nên = 0.05·√2 = 0.071 (σ khác nhau thì dùng công thức này), lấy 6σ: 2e-9 mỗi lần so, ≈ 1.2e5 lần so trong 10 phút bay, nên ≈ 2e-4 lần khoá oan mỗi chuyến | 0.42 | 0.42 (σ thật chưa biết, U4) |
| Nhiễu gyro trong bù quay | trung bình 2 mẫu IMU σ 0.0024, hiệu, 6σ | 0.014 | 0.014 |
| Sai tỉ lệ trên phần quay | flow đo (1 + 0.02)·(−ω), còn 0.02·ω; hiệu ≤ 0.02·ω̇_max·T, ω̇_max ≈ 150 rad/s² [uoc_luong] (mô-men lớn nhất / quán tính) | 0.03 | 0.03 |
| Lệch thời gian gyro–flow, trễ flow | Sim: FlowSim cộng ω thật trên đúng các bước 5 ms của IMU (`accumulate` sau đồng bộ, §2.6), cửa sổ gyro chọn theo tem `FlowSample.t` nên trễ 0.02 s không gây lệch: **0**. Thật: khung PMW3901 không đồng bộ IMU, lệch δ ≤ 2.5 ms [uoc_luong]; phần dư mỗi mẫu ω̇·δ ≤ 0.375, nhưng hiệu hai mẫu ≤ δ·ω̈·T với ω̈ ≤ ω̇_max/`esc.tau_s` | 0 | 0.125 |
| **F** | | **0.89** | **1.01** |

Trên đất đứng yên (không quay, không chuyển động) đầu ra là số count nguyên, nên \|Δu\| ≤ 3 count = 0.63 rad/s. Monte Carlo lượng tử + nhiễu của FlowSim, 2·10⁶ mẫu ở mỗi 9 mức tốc độ 0–3 rad/s: lớn nhất 0.63.

Phần vật lý P(d) = T·|du/dt|, T = 0.01 s. Với u = −v_b,xy/d:

```text
du/dt = −(a_b,xy − (ω × v_b)_xy)/d − u·ḋ/d
|du/dt| ≤ a_xy/d + ω_xy·|v_bz|/d + (ω_z + |ḋ/d|)·|u|
a_xy  = g·sinθ + cản/m     (lực đẩy dọc trục z thân, không có phần trong mặt xy thân; θ ≤ 35° vì bước 5 bỏ mẫu nghiêng hơn)
|ḋ/d| ≤ |v_z|/(d·cosθ) + tanθ·ω_xy        (d = (h + 0.10)/cosθ)
|v_bz| ≤ |v_z| + V·sinθ,   |u| = V/d       (V: tốc độ ngang)
cản/m ≈ 0.154·V + 0.0177·V²   [m/s²]  (rotor drag 4 × 8.06e-5 × ≈ 650 rad/s, CdA 0.04; m = 1.358 kg)
Sát đất, không chạm đất thì nghiêng bị hình học chặn (chân cách tâm 0.141 m theo đường chéo, thấp 0.10 m; đầu cánh 0.352 m, cao 0.045 m):
  θ_geo = 0° ở h = 0;  8.6° ở h = 0.02 m;  24.8° ở h = 0.05 m;  ≥ 35° từ h = 0.1 m
```

Mọi số hạng lấy cực đại **cùng lúc**, nên đây là chặn trên. Ba vùng chuyển động (khai báo, dùng chung cho chứng minh và cho bộ chấm):
- **E1 cất cánh / chạm đất / hover:** V ≤ 0.1 m/s, θ ≤ min(10°, θ_geo), ω_xy ≤ 1 rad/s, ω_z ≤ 0.3 rad/s, \|v_z\| ≤ 0.84 m/s khi h < 0.03 m (cất cánh: √(2·12.2·h), 12.2 m/s² là gia tốc lên lớn nhất ở `collective_max` 0.9; chạm đất: `descent_max_m_s` 0.7 + 20%), ≤ 1.2 m/s ở trên. Mọi lần cất cánh và hạ cánh trong kịch bản nằm trong E1: đứng yên rồi cất cánh, cần phải ở giữa; `pos_hold` còn đòi v₀ ≤ 0.1 m/s.
- **E2 PosHold:** V ≤ 2.3 m/s (2.0 + 15%), θ ≤ 30°, ω_xy ≤ 2 rad/s, ω_z ≤ 0.3, \|v_z\| ≤ 1.2. Gồm `pos_stop` (phanh), `vel_track`, `mode_switch`, `flow_loss_brake`, `flow_blip`.
- **E3 Giữ góc mạnh nhất:** V ≤ 3 m/s, θ ≤ 35°, ω_xy ≤ 3.5 rad/s (`max_rate_sp_deg` 200°/s), ω_z ≤ π (180°/s), \|v_z\| ≤ 1.2.

Cận B(d) = F + P(d) (rad/s). "sim / thật": cột thật cộng 0.125 của lệch thời gian. ✗ = B ≥ 1.25: không chứng minh được.

| d (m) | h (m) | E1: B | E1: 2.5 − B (bắt rác nếu > 1.25) | E2: B | E3: B |
|---|---|---|---|---|---|
| 0.10 | 0 | 1.06 / 1.19 | 1.44 / 1.31 | 4.00 ✗ | 5.91 ✗ |
| 0.12 | 0.02 | 1.15 / 1.27 ✗ | 1.35 / 1.23 ✗ | 3.36 ✗ | 4.99 ✗ |
| 0.15 | 0.05 | 1.14 / 1.27 ✗ | 1.36 / 1.23 ✗ | 3.02 ✗ | 4.49 ✗ |
| 0.20 | 0.10 | 1.07 / 1.19 | 1.43 / 1.31 | 2.36 ✗ | 3.65 ✗ |
| 0.30 | 0.20 | 1.00 / 1.13 | 1.50 / 1.37 | 1.69 ✗ | 2.49 ✗ |
| 0.50 | 0.40 | 0.95 / 1.08 | 1.55 / 1.42 | 1.28 ✗ | 1.73 ✗ |
| 0.60 | 0.50 | 0.94 / 1.07 | 1.56 / 1.43 | 1.20 / 1.33 ✗ | 1.57 ✗ |
| 0.80 | 0.70 | 0.93 / 1.05 | 1.57 / 1.45 | 1.11 / 1.23 | 1.37 ✗ |
| 1.10 | 1.00 | 0.92 / 1.04 | 1.58 / 1.46 | 1.04 / 1.16 | 1.23 / 1.35 ✗ |
| 2.0 | 1.90 | 0.90 / 1.03 | 1.60 / 1.47 | 0.96 / 1.09 | 1.07 / 1.19 |
| 2.6 | 2.50 (trần) | 0.90 / 1.03 | 1.60 / 1.48 | 0.95 / 1.07 | 1.02 / 1.15 |
| 4.0 | 3.90 | 0.90 / 1.02 | 1.60 / 1.48 | 0.92 / 1.05 | 0.98 / 1.10 |

Đọc bảng (sim):
- **d < 0.10 m không xảy ra khi bay**: d = (h + 0.10)/cosθ ≥ 0.10 m. Dải [0.08, 0.10) của bảng NIS chỉ là tầm cảm biến.
- **E1 (cất cánh, chạm đất, hover):** không khoá oan **và** bắt rác ở mọi d ≥ 0.10 m. Biên hẹp nhất ở d = 0.12 m: B = 1.15 < J = 1.25 < 2.5 − B = 1.35, tức 0.10 rad/s mỗi phía. Ở d = 1.1 m: 0.92 / 1.25 / 1.58. Không cần sàn độ cao hay tắt bộ phát hiện lúc cất cánh.
- **E2 (PosHold):** không khoá oan khi d ≥ 0.6 m (h ≳ 0.5 m). Kịch bản PosHold bay ở h ≈ 1 m (d ≈ 1.1 m): B = 1.04, biên 0.21. Bay PosHold nhanh dưới 0.5 m có thể khoá oan (R9). Ở đó Jump không chứng minh bắt rác theo cận xấu nhất; NIS dự phòng chỉ chắc khi d ≥ 0.45 m (bay ngang) hoặc 0.55 m (đang hạ), thấp hơn thì lọt theo bảng F26 dưới đây. Với chuyển động E2 thực tế (phanh, bám, kể cả yaw π) Jump vẫn bắt hết khi d ≥ 0.2 m.
- **E3 (Giữ góc mạnh nhất):** không khoá oan khi d ≥ 1.1 m. Thấp hơn có thể khoá oan (R9).
- Kiểm thô (không phải chứng minh): mô phỏng động học 2 chiều của FlowSim lúc cất cánh (V = 0.1 m/s, lắc 10° ở 1 rad/s, 20 hạt giống): \|Δu\| lớn nhất 0.47 rad/s, dưới cận 1.15; rác bật ở 0.02–0.2 s sau cất cánh đều bị bắt ở mẫu đầu.
- **Phần cứng thật:** lệch thời gian gyro–flow (0.125) làm E1 ở h = 2–5 cm vượt (1.27). Ở đó bộ này chưa chứng minh được trên drone thật. Cần đo δ và ω̇ (U6).

**Khoảng trống (mẫu đầu sau khi thiếu mẫu).** Mẫu đầu không có mẫu liền trước đáng tin. Qua khoảng trống s, cận chuyển động thật là F + s·P(d)/T. Bộ phát hiện chỉ dùng được khi cận này < 1.25, tức s < s_J(d) = (1.25 − 0.89)·T/P(d):

| d (m) | s_J ở E1 | s_J ở E2 |
|---|---|---|
| 0.2 | 20 ms | 2 ms |
| 0.5 | 56 ms | 9 ms |
| 0.8 | 92 ms | 17 ms |
| 1.1 | 128 ms | 24 ms |

Ở PosHold, chỉ thiếu một mẫu (s = 20 ms) đã vượt khi d ≤ 0.8 m. Vì vậy khi bay, bộ phát hiện **không** dùng qua khoảng trống. Luật (§2.8):
- **d ≥ `flow_gap_min_d_m` = 0.8 m:** chuỗi bắt đầu lại, `P_gate_ = P_v` (gồm phần tăng trong khoảng trống), cổng NIS kiểm. NIS tất định của mẫu đầu ≥ 31.4 với mọi s < 1 s (bảng NIS, hàng 0.8 m). Đang hạ 1.2 m/s thì tới mẫu 10 d còn 0.69 m: NIS tất định 25.0 với `P_gate_` cố định (F26), tức biên ≈ 1.6 lần, **không phải 2 lần** như bản trước; không cố định thì 23.4 (≈ 1.5 lần; giám khảo tính 22.4 với d = 0.68). Tính cả sai số v̂ lớn lên trong khoảng trống thì cổng **còn lọt** khi s ≥ 0.3 s ở d = 0.8–1.1 m: tới 6.4% (bay ngang) và 16% (đang hạ) ở d = 0.8 m, s = 0.99 s (bảng F26, giới hạn 6). s ≤ 0.18 s (còn ở PosHold): 0/20000 ở mọi d ≥ 0.8 m. s ≥ 1 s thì `Silence`.
- **d < 0.8 m, đang bay:** khoá `LowGap` ngay ở mẫu đầu sau khoảng trống, dù sạch hay rác. Chọn 0.8 m chứ không 0.54 m (chỗ NIS vừa bằng 16) để giữ biên NIS gấp 2.
- **Trên đất, đứng yên ở cả hai đầu:** v thật = 0 ở hai đầu, nên kiểm bước nhảy như liền nhau, sàn 0.63.
- **Cái giá cho phi công:** đang bay thấp (d < 0.8 m, tức h ≲ 0.7 m khi bay thẳng), chỉ cần mất **một** mẫu flow (chất lượng thấp một khung, nghiêng > 35°, mất độ cao) là giữ vị trí bị khoá tới lần arm sau. Lời từ chối R1: "mất optical flow khi bay thấp, bị khoá tới lần arm sau". Giữ góc không đổi. Ở h ≈ 1 m (`flow_blip`) mất flow < 1 s vẫn nhận lại.

**Ai bắt rác +2.5 rad/s ở đâu (sim), theo vùng và khoảng trống s trước mẫu rác đầu:**

| Vùng | s | Cơ chế bắt | Bằng chứng |
|---|---|---|---|
| Trên đất: DISARMED, hoặc ARMED chưa khởi tạo | bất kỳ | hiệu chuẩn (`cal_ok = false` sau ≈ 0.15 s) và kiểm khởi tạo `flow_init_rate_max` | F18, F23 ở trên |
| Trên đất: ARMED đã khởi tạo, gồm ≈ 0.15 s cuối trước cất cánh (lỗ 1 cũ) | bất kỳ, hai đầu đều yên | **Jump** ở mẫu đầu (\|Δu\| ≥ 2.5 − 0.63 = 1.87 > 1.25); hiệu chuẩn chỉ thêm lớp thứ hai nếu còn trên đất ≥ 0.15 s | sàn trên đất 0.63 |
| Bay, d ∈ [0.10, 0.20) (lỗ 2 cũ) | 0 | **Jump**, khi chuyển động trong E1 | bảng B(d) |
| Bay, d ≥ 0.20 | 0 | **Jump** (trong vùng ✓ của bảng B; với E2 thực tế mọi d ≥ 0.2 m) **và** NIS dự phòng: chắc khi d ≥ 0.45 m (bay ngang) / 0.55 m (đang hạ); thấp hơn lọt 26% → 0.015% (d = 0.2 → 0.4 m) | bảng B, bảng F26 |
| Bay, d < 0.8 m (lỗ 3 cũ) | 0 < s < 1 s | **LowGap** ở mẫu đầu | luật khoảng trống |
| Bay, d ≥ 0.8 m | 0 < s < 1 s | NIS (tất định ≥ 31; ≥ 25 ở mẫu 10 khi đang hạ) → `Garbage`. s ≤ 0.18 s: 0 lọt. 0.3 ≤ s < 1 s ở d < 2 m: **còn lọt** tới 6.4% (ngang) / 16% (hạ), giới hạn 6 | bảng NIS, bảng F26 |
| Bay, mọi d | s ≥ 1 s | `Silence` | F25 |

**Tính lại cổng NIS (F26).** Script: `/tmp/claude-1000/-home-liam-drone-li4w/3c1b9a2c-7087-4d96-b2c5-767abc4691eb/scratchpad/arch5b/` `leak.py`, `gap.py` (dựa trên `judge5/{nis_sim,bound,det}.py` của giám khảo; chạy `python3 leak.py 20000`, `python3 gap.py 20000`; kết quả `leak_out.txt`, `gap_out.txt`). Mô hình:
- Rác bước +2.5 rad/s trên trục x, chất lượng cao, mẫu 100 Hz. v thật bất kỳ: bộ lọc dự đoán theo accel, nên chỉ sai số v̂ − v vào NIS.
- Sai số v̂ ban đầu ~ N(0, √P_v,ổn định) mỗi trục; sau khoảng trống s thì ~ N(0, √(P_v + 0.09·s)). Đi ngẫu nhiên theo `nav_acc_psd` giữa các mẫu. Đây đúng là mô hình của chính bộ lọc. Giám khảo không cho sai số lớn lên trong khoảng trống, nên số của giám khảo ở d ≥ 0.8 m thấp hơn.
- Nhận mẫu: v̂ += κ·e, b̂ −= (Δ/τ_v²)·e (kẹp 1 m/s²), P_v cập nhật, `gate_run_ = 0`. Đo: nhiễu 0.05 rad/s, lượng tử có mang phần dư (sai số mẫu k = (r_{k−1} − r_k)/T).
- Jump: chỉ ở mẫu rác đầu (sau đó rác hằng, không còn bước). Δu_x = 2.5 − x + hiệu nhiễu + hiệu lượng tử + nhiễu gyro. x là phần vật lý đặt **ngược chiều rác**: xấu nhất x = min(B − F + 0.03, 2.5) theo cận B(d) ở trên; thực tế E2 x = a/d·T + ω_z·V/d·T + 0.03 (phanh: a = 4.9 m/s², V = 2 m/s; bám: V = 2.3 m/s, a = cản 0.45 m/s²; yaw 0.3 hoặc π rad/s).
- \"Lọt\" = không khoá trong 0.19 s (19 mẫu) kể từ mẫu rác đầu, tức không về Angle trong 0.2 s. Trong mọi ô, \"lọt\" gần bằng \"có ≥ 1 mẫu rác được nhận\": một mẫu được nhận đặt `gate_run_ = 0`, kéo v̂ về phía rác, và gần như không bao giờ khoá sau đó (không khoá trong 3 s chênh ≤ 0.1%). Mẫu chỉ bị loại thì không cập nhật `last_fix_t_`, nên vẫn về Angle ở 0.185 s và khoá `Silence` ở 1 s.
- N = 20000 lần mỗi ô. \"0\" = 0/20000, tức < 1.5·10⁻⁴ ở 95%.

Bay ngang (ḋ = 0), không khoảng trống. Mỗi ô: trước F26 / sau F26. † = phần vật lý một mình ≥ J: chuyển động đó tự khoá oan bằng `Jump` trước khi có rác (R9), số trong ô là khi nó lỡ không khoá.

| d (m) | NIS tất định mẫu 1 / mẫu 10 trước / mẫu 10 sau | Không Jump | Jump, E1 | Jump, E2 phanh | E2 phanh + yaw π | E2 bám | E2 bám + yaw π | E2 xấu nhất (cận B) | E3 xấu nhất (cận B) |
|---|---|---|---|---|---|---|---|---|---|
| 0.10 | 7.9 / 3.9 / 7.9 | 99% / 93% | 0 / 0 | 0 / 0 | 28% / 26% | 0 / 0 | 0.07% / 0.07% | 99% / 93% † | 99% / 93% † |
| 0.15 | 16.6 / 8.5 / 16.6 | 89% / 64% | 0 / 0 | 0 / 0 | 0.03% / 0.02% | 0 / 0 | 0 / 0 | 89% / 64% † | 89% / 64% † |
| 0.20 | 26.8 / 14.3 / 26.8 | 62% / 26% | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 57% / 24% † | 61% / 26% † |
| 0.25 | 37.5 / 21.1 / 37.5 | 28% / 5.8% | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 4.3% / 0.98% | 28% / 6.2% † |
| 0.30 | 47.9 / 28.4 / 47.9 | 7.7% / 0.97% | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0.02% / 0 | 7.9% / 0.83% † |
| 0.35 | 57.6 / 35.8 / 57.6 | 1.3% / 0.11% | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0.92% / 0.055% † |
| 0.40 | 66.2 / 43.1 / 66.2 | 0.18% / 0.015% | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0.05% / 0 |
| 0.45 | 73.8 / 50.1 / 73.8 | 0.01% / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0.005% / 0 |
| 0.5, 0.8, 1.1, 2, 4 | 80.3 → 128.4 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |

Đang hạ (d giảm, kẹp 0.10 m), không Jump (ca Jump lỡ), trước / sau F26:

| d lúc rác bật (m) | 0.15 | 0.2 | 0.25 | 0.3 | 0.35 | 0.4 | 0.45 | 0.5 | 0.55 | 0.6 |
|---|---|---|---|---|---|---|---|---|---|---|
| hạ 0.84 m/s | 98% / 86% | 94% / 65% | 73% / 31% | 41% / 9.3% | 14% / 1.7% | 2.9% / 0.26% | 0.50% / 0.02% | 0.05% / 0 | 0.005% / 0 | 0 / 0 |
| hạ 1.2 m/s | 99% / 88% | 98% / 79% | 88% / 50% | 62% / 20% | 29% / 4.9% | 8.6% / 0.85% | 1.4% / 0.13% | 0.22% / 0.01% | 0.01% / 0 | 0 / 0 |

Rác sau khoảng trống s ở d ≥ 0.8 m (không Jump, không `LowGap`), sau F26. Mỗi ô: lọt 0.19 s / không khoá trong 3 s:

| d (m) | s ≤ 0.18 s | s = 0.3 | 0.5 | 0.7 | 0.9 | 0.99 |
|---|---|---|---|---|---|---|
| 0.8, ngang | 0 / 0 | 0 / 0 | 0.14% / 0.14% | 1.2% / 1.1% | 4.2% / 4.2% | 6.4% / 6.4% |
| 0.8, hạ 1.2 m/s | 0 / 0 | 0.04% / 0.005% | 0.9% / 0.075% | 4.4% / 0.13% | 11% / 0.34% | 16% / 0.55% |
| 0.9, ngang | 0 / 0 | 0 / 0 | 0.03% / 0.03% | 0.22% / 0.21% | 1.0% / 1.0% | 1.8% / 1.8% |
| 0.9, hạ 1.2 m/s | 0 / 0 | 0 / 0 | 0.12% / 0.005% | 1.0% / 0.05% | 3.5% / 0.095% | 5.4% / 0.15% |
| 1.1, ngang | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0.06% / 0.06% | 0.10% / 0.10% |
| 1.1, hạ 1.2 m/s | 0 / 0 | 0 / 0 | 0 / 0 | 0.04% / 0 | 0.17% / 0.01% | 0.38% / 0.05% |
| 2, 4 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 | 0 / 0 |

Trước F26 các ô này lớn hơn một chút (d = 0.8 m ngang, s = 0.99: 7.7%; hạ: 19%). Khi đang hạ, \"không khoá trong 3 s\" nhỏ hơn \"lọt 0.19 s\" vì d giảm làm rác còn lại trượt cổng và khoá muộn.

Khoá oan (không rác, không Jump, trong 3 s): d = 0.2 m 0.02% → 0.1%; d = 0.3 m 0.005% → 0.01%; từ 0.5 m 0 → 0. F26 tăng khoá oan rất ít ở d thấp; không ảnh hưởng TC5–TC9 (bay ở d ≈ 1.1 m).

Đọc kết quả:
- **F26 giảm lọt nhưng không đóng hết.** Lý do còn lọt không phải `P_v` tăng nữa, mà là sai số v̂ (√P_v ≈ 0.09 m/s) cùng cỡ với rác 2.5·d ở d nhỏ. Một mẫu lỡ qua cổng là đủ đặt `gate_run_ = 0` và kéo v̂ theo rác.
- **Jump làm việc chính.** E1 và E2 thực tế (phanh, bám, có hoặc không yaw π): 0 lọt ở mọi d ≥ 0.2 m. Chỉ lọt khi d ≤ 0.15 m mà có yaw π (26% ở d = 0.10, 0.02% ở 0.15 khi phanh). Ô d = 0.10 m của E2 thực tế không xảy ra được (h = 0, θ = 0 nên không phanh 4.9 m/s² được; ở h = 0.05 m nghiêng ≤ 24.8° chặn phanh ≈ 4.1 m/s²). Giữ lại vì bi quan, không che gì.
- **Vùng còn lại A (người dùng đã chấp nhận rủi ro ngày 2026-11-26; vùng hiếm: rất sát đất + cơ động mạnh):** rác bước khi bay liền mạch, chuyển động ngoài E1, và
  - d < 0.45 m khi bay ngang, d < 0.55 m khi đang hạ ≥ 0.84 m/s (nơi NIS dự phòng còn lọt > 0): lọt tới 93% (0.10), 64% (0.15), 26% (0.2), 5.8% (0.25), 0.97% (0.3), 0.11% (0.35), 0.015% (0.4) nếu Jump lỡ (cận xấu nhất);
  - với chuyển động E2 thực tế: chỉ d ≤ 0.15 m có yaw lớn (26% ở d = 0.10 khi phanh + yaw π; 0.07% khi bám + yaw π; 0.02% ở d = 0.15);
- **Giới hạn 5 (ngay sau khi đáp, cất cánh lại trong < 0.15 s):** đề xuất xếp cùng vùng A (rất sát đất), **chờ người dùng xác nhận**. Đây là cất cánh lại, không phải cơ động mạnh, nên không nằm trong lời chấp nhận ngày 2026-11-26.
- **Vùng còn lại B (CHƯA được chấp nhận, F26 phát hiện thêm):** khoảng trống 0.3 ≤ s < 1 s rồi rác ở d = 0.8 m tới < 2 m (giới hạn 6, §15.10).

Rác không còn được nhận ở d nhỏ trong các vùng trên, nên ca "nhận rác ở thấp rồi leo cao" không còn đường vào, trừ các giới hạn dưới đây.

**Giới hạn còn lại (nói thẳng, R15).**
1. **Rác tăng dần (ramp).** Bộ này chỉ bắt bước lớn hơn J + B trong một mẫu. Rác tăng ≤ J − F ≈ 0.36 rad/s mỗi mẫu (sim) thì không mẫu nào vượt, ví dụ lên 2.5 rad/s trong ≥ 70 ms. NIS bắt ramp nhanh so với τ_v = 0.3 s khi d ≥ 0.45 m (F26; thấp hơn xem bảng F26). Ramp chậm (cỡ giây) khi đang bay thì **không cơ chế nào bắt**; chỉ còn lọc chất lượng nếu SQUAL tụt, R1 của phi công và nón 30° (AT2). Trên đất, hiệu chuẩn bắt cả ramp (trung bình > 0.02 rad/s). **FlowSim chỉ sinh rác dạng bước** (fault 2 cộng hằng số từ mẫu đầu), nên không kịch bản nào thử ramp. Không sửa mô hình giả cho vừa. PMW3901 thật hỏng kiểu nào thì chưa biết (U4): sàn trơn, ánh sáng đổi có thể cho trôi dần.
2. **Bước nhỏ.** Bước nhỏ hơn J + B (≈ 2.3 rad/s ở d = 1.1 m PosHold, 1.9 rad/s trên đất, sim) có thể lọt bộ này; NIS vẫn kiểm theo m/s.
3. **Ngoài E1 khi d < 0.45 m (bay ngang) hoặc d < 0.55 m (đang hạ ≥ 0.84 m/s)** (F26 sửa từ "d < 0.2 m"): bay ngang nhanh sát đất, phanh hay yaw mạnh ở h ≲ 0.35 m, chạm đất khi còn trượt hoặc nảy. Jump không chứng minh bắt rác theo cận xấu nhất, và NIS dự phòng lọt 93% → 0.015% khi d = 0.10 → 0.40 m (bảng F26). Với chuyển động E2 thực tế, Jump bắt hết khi d ≥ 0.2 m; chỉ còn lọt ở d ≤ 0.15 m có yaw lớn. **Người dùng đã chấp nhận rủi ro ngày 2026-11-26** (vùng hiếm: rất sát đất + cơ động mạnh). Kiểm đo được: unit test F26 ở §8.2.
4. **Phần cứng thật:** E1 ở h = 2–5 cm vượt vì lệch thời gian gyro–flow (bảng). Nếu `flow.count_rad` thật là 0.021 (U1), một count là 2.1 rad/s ở 10 ms, sàn lượng tử 4.2 rad/s: bộ này không dùng được và sẽ khoá oan liên tục. `check_model.py` kiểm bất đẳng thức sàn (§2.7), nên báo ngay khi đổi số.
5. **Ngay sau khi đáp**, flow mất rồi có lại trên đất khi mẫu trước chưa yên: chuỗi bắt đầu lại, không kiểm. Rác bật đúng lúc đó rồi cất cánh lại không disarm trong < 0.15 s thì hiệu chuẩn chưa kịp chặn. Ca rất hẹp. Đề xuất xếp cùng vùng A, **chờ người dùng xác nhận** (§15.10). Unit test F26 đo và in kết quả (§8.2).
6. **Khoảng trống 0.3 ≤ s < 1 s rồi rác ở 0.8 ≤ d < 2 m** (F26 tìm ra khi tính sai số v̂ lớn lên trong khoảng trống): NIS lọt tới 6.4% (bay ngang) và 16% (đang hạ 1.2 m/s) ở d = 0.8 m, s = 0.99 s; 1.8% / 5.4% ở d = 0.9 m; 0.10% / 0.38% ở d = 1.1 m; 0 từ 2 m (bảng F26). Lúc rác tới, mode đã về Angle (`FlowLost` ở 0.185 s), nên đường lui AT3 vẫn ≤ 0.2 s. Nguy cơ là rác được nhận, `accepted_` đủ 5, và lần bấm R1 sau được nhận với v̂ sai. s ≤ 0.18 s (còn PosHold): 0 lọt. Unit test vùng B đo (§8.2). **Chưa được người dùng chấp nhận**: §15.10.

**Trôi vị trí (TC5).** Flow tích phân là độ dời góc, nên lượng tử có mang phần dư thì không tích luỹ, **miễn là không mẫu nào bị bỏ**. Bảng trên cho thấy mẫu 1 count luôn được nhận. Các nguồn trôi, mỗi trục, d = h + `range_offset_m` = 1.1 m, T = 30 s:
- nhiễu trắng khi bay: `σ_p ≈ d·σ_r·√(T_flow·T)` = 1.1 × 0.05 × √(0.01 × 30) ≈ 0.030 m (ngẫu nhiên);
- bias flow 0.003 rad/s: **đã trừ** nhờ hiệu chuẩn. Nếu không trừ thì `d·bias·T` = 0.099 m mỗi trục, và vì bias cộng vào cả hai trục nên hypot là 0.14 m;
- bias còn sót sau hiệu chuẩn: `d·T·σ_b` = 0.037 m (ngẫu nhiên) cộng lượng tử ≤ 0.0035 m (tất định);
- quãng phanh lúc vào PosHold: `v₀·0.75 s`.

Ngân sách xem §7.2.

### 4.3 Các vòng điều khiển ngang (`PositionController`)

```text
Hệ mũi H ↔ L:  x_L = rotate_z(x_H, ψ̂),  x_H = rotate_z(x_L, −ψ̂)

Move  (|stick| > 0):  v_sp = rotate_z(vel_max_xy·(stick_fwd, stick_right), ψ̂)     [m/s]
Brake (vừa thả cần):  v_sp = 0;  sang Hold khi |v̂| < brake_done_m_s hoặc t_brake > brake_max_s
Hold:                 lúc vào Hold chốt p_sp = p̂;  v_sp = sat(pos_kp·(p_sp − p̂), vel_max_xy)

PI vận tốc:  e_v = v_sp − v̂
             I += vel_ki·e_v·dt  (không tích khi a_sp đã bão hoà cùng chiều e_v),  |I| ≤ vel_i_limit   [m/s²]
             a_sp = sat(vel_kp·e_v + I, acc_max_xy)   (sat theo độ lớn vector, giữ hướng)            [m/s²]
Gia tốc → góc (trong H):  (a_f, a_r) = rotate_z(a_sp, −ψ̂)
             θ_sp = −atan(a_f / g)          (tới → chúi mũi = pitch âm)                             [rad]
             φ_sp =  atan(a_r·cos θ_sp / g)                                                      [rad]
             limit_tilt(φ_sp, θ_sp, max_tilt_sp_deg)                                             (AT2)
Bumpless (reset):  a₀ = rotate_z(( −g·tan θ_now , g·tan φ_now / cos θ_now ), ψ̂)
             I = sat(a₀, vel_i_limit);  pha = Brake;  KHÔNG cộng phần P (xem A §4.3: tránh lệch 0.3 m)
```

- `acc_max_xy = 4.9 m/s²` ứng với nghiêng atan(4.9/9.81) = 26.5°, thấp hơn 30°. Cộng lần kẹp cuối trong `FlightLoop`, AT2 có hai lớp.
- **Ngân sách TC6.** Trễ đáp ứng góc khoảng 1/att_kp ≈ 0.22 s, cộng vòng tốc độ quay và ESC (30 ms) thành khoảng 0.25 s. Phanh từ 1.5 m/s với `vel_kp` = 2 1/s đi được `v₀·(τ_lag + 1/vel_kp)` = 1.5 × 0.75 ≈ 1.1 m, dưới 1.5 m. Chốt khi |v̂| < 0.2 m/s thì vọt ngược khoảng 0.2/2 = 0.1 m, dưới 0.3 m. Biên pha vòng vận tốc ở 2 rad/s ≈ 90° − atan(2 × 0.25) ≈ 63°. Lực cản thật (0.2 N ở 1.5 m/s) chỉ phanh hộ khoảng 1%, không được dựa vào.
- **TC7.** Ở 2 m/s, lực cản rotor + thân ≈ 0.36 + 0.10 = 0.46 N, nên nghiêng ổn định chỉ khoảng 2°. Phần tích phân I lo phần này. Không có feed-forward lực cản (`drag_ff` của B bị bỏ).

### 4.4 Trễ ESC (plugin motor, 1 kHz) và chấm TC3

```text
ω_lệnh,i = rpm_to_rad_s(SafeCommand.rpm()[i])                                   [rad/s]
Plugin (mỗi bước Δt = 1 ms):  ω ← α·ω + (1 − α)·ω_lệnh,  α = exp(−Δt/τ),  τ = esc.tau_s
Đáp ứng bước:  ω(t) = ω₀ + (ω₁ − ω₀)(1 − e^(−(t − t_d)/τ))
Khớp ω_khớp = ω / rotorVelocitySlowdownSim  ⇒  rpm_true = |ω_khớp|·slowdown·60/(2π)          [vòng/phút]
Chấm (F15): t₆₃ − t₀ đo trực tiếp (gồm trễ thuần), t₀ = tem dòng rpm_cmd đổi, nội suy giữa 2 mẫu 5 ms;
       hồi quy ln(1 − y) trên y ∈ [0.1, 0.9] chỉ để chẩn đoán (tách τ khỏi trễ thuần)
```

Goal đo "đạt 63% **sau** `esc_tau_s`", nên chấm bằng t₆₃ trực tiếp, tính cả trễ thuần `t_d` (1 bước plugin ≈ 1 ms, `cmd_settle_us`). Độ dốc hồi quy không phụ thuộc `t_d`, nên khi t₆₃ trượt thì nó cho biết lỗi nằm ở τ hay ở trễ thuần. Với τ = 30 ms, đoạn y ∈ [0.1, 0.9] dài khoảng 66 ms, tức khoảng 13 mẫu ở 5 ms.

### 4.5 Lực cản thân, lực cản rotor và vận tốc giới hạn (TC4)

```text
Plugin BodyDrag (world):  F_b = −½·ρ·( CdA_xy·|v_xy|·v_xy ,  CdA_z·|v_z|·v_z )                  [N]
Lực cản rotor (plugin motor có sẵn, mỗi rotor):  F_r,i = −c_rd·|ω_i|·v_⊥                         [N]
  v_⊥ = thành phần vuông góc trục rotor; bay ngang khi nghiêng θ: phần ngang của v_⊥ = v·cos²θ
Cân bằng ở góc nghiêng θ giữ độ cao:
  m·g·tanθ = k_r·v + k_b·v²,   k_r = c_rd·cos²θ·Σ|ω_i|,   k_b = ½·ρ·CdA_xy
  v_lim = (−k_r + √(k_r² + 4·k_b·m·g·tanθ)) / (2·k_b)                                           [m/s]
  τ_v ≈ m / (k_r + 2·k_b·v_lim)                                                                 [s]
```

- Bộ chấm dùng θ̄ (nghiêng thật trung bình) và Σ|ω_i| **đo** từ `rpm_true`, trung bình trên cùng cửa sổ. m, ρ, CdA_xy, c_rd lấy từ `params.yaml` qua `gen_model.build`.
- Với số ở §6 và θ = 15°: m·g·tanθ = 3.57 N, ω_θ ≈ 560 rad/s, k_r ≈ 0.169 N·s/m, k_b = 0.024 N·s²/m². Ra **v_lim ≈ 9.2 m/s** và τ_v ≈ 2.2 s. Đạt 98% sau khoảng 10 s, đã bay khoảng 66 m. Phòng là 300 m.

### 4.6 Thrust → RPM (RB5) và hover (ĐỀ XUẤT, người dùng duyệt khi làm 6e)

```text
rpm = 0                                          nếu t ≤ 0 hoặc không hữu hạn   (STOP)
rpm = max(motor_rpm_min, motor_rpm_max·√min(t,1))  nếu t > 0
Sim:  k_F = max_thrust_n / ω_max²,  ω_max = motor_rpm_max·2π/60 = 869.2 rad/s
Hover: t_h = m·g/(4·T_max) = 1.358·9.81/(4·8.3) = 0.40  (TC2: 0.35–0.65);  ω_h = 551 rad/s (5260 vòng/phút)
ARMED (t = idle_thrust = 0.05): 1856 vòng/phút > motor_rpm_min
```

---

## 5. Bảng lớp an toàn

| Tình huống | Phản ứng | Khối | Mức | Thay đổi |
|---|---|---|---|---|
| Bấm KILL (L1) | Ngay trong chu kỳ bấm: `thrust = 0` và `rpm = 0` (STOP), về DISARMED, chế độ về Giữ góc | FSM luật 1 → SafetyGate | cắt | Thêm `rpm` trong SafeCommand. Rotor giảm dần theo `esc.tau_s` trong plugin motor (giống ESC thật), nhưng lệnh đã bằng 0 trong chu kỳ đó |
| Mọi lệnh motor | Chỉ `SafetyGate` tạo được `SafeCommand`. `rpm()` tính từ thrust đã kẹp | kiểu dữ liệu | chặn | Mới: không có hàm public nào đổi `MotorThrust` thành lệnh motor |
| Bộ giữ vị trí đòi nghiêng lớn | `acc_max_xy` (26.5°), rồi `limit_tilt` trong PositionController, rồi `limit_tilt` lần cuối ≤ 30° trong FlightLoop cho mọi chế độ | PositionController, FlightLoop | chặn | Mới (AT2) |
| Flow im lặng, chất lượng thấp, ngoài tầm, nghiêng > 35°, NaN, mất độ cao: không nhận mẫu nào quá `flow_timeout_s` (0.18 s) theo tem `FlowSample.t`; mode về Angle ≤ 0.185 s < 0.2 s | `nav_valid = false`, PosHold → Giữ góc, `FlowLost`, lý do ghi log. Không tự quay lại. Góc đặt về góc cần đòi **không có dải yên**, chỉ giới hạn 30°/s: cần ở giữa, từ 26.5° (Brake) về 0 trong ≤ 0.88 s; cần ngược hết, khoảng cách 56.5° trong ≤ 1.9 s (F20, R13) | NavEstimator, FSM, SetpointBlender | hạ cấp | Mới (AT3) |
| Đang bay, quá `flow_silence_lock_s` (1 s) không nhận mẫu nào (im lặng, chất lượng thấp, tầm, nghiêng, mất độ cao), tính từ `last_fix_t_` | `locked = true`, `lock_why = Silence`, **tới lần arm sau**; stderr "khoá optical flow: mất quá 1 s khi bay". Mode đã về Angle từ trước (≤ 0.185 s, dòng trên), nên đường lui AT3 không đổi. Flow có lại (sạch hay rác) đều trả `Locked`, R1 bị từ chối với lý do "bị khoá vì mất quá 1 s khi bay". Im lặng < 1 s: nhận lại như cũ | NavEstimator (`predict`), FSM | chặn | Mới (AT3, F25) |
| Flow rác chất lượng cao không phải bước (vd. sau khoảng trống ở d ≥ 0.8 m): trượt NIS liên tiếp `flow_lockout_n` mẫu. Cổng dùng `P_gate_` cố định trong chuỗi loại, không nới theo `P_v` (F26) | `locked = true` tới lần arm sau, PosHold → Giữ góc, `FlowLocked`. Góc đặt như dòng trên: không dải yên, slew 30°/s (F20) | NavEstimator, FSM, SetpointBlender | hạ cấp | Mới (AT3, G4) |
| Bấm R1 khi nav không hợp lệ hoặc đang khoá | Từ chối, `RefusedNoFlow`, ghi lý do (chưa hiệu chuẩn / khoá vì im lặng / khoá vì rác / khoá vì bước nhảy / khoá vì mất flow khi bay thấp / không hợp lệ) | FSM | chặn | Mới |
| Flow nhảy bước giữa hai mẫu liền nhau: một trục \|Δu\| > `flow_jump_max_rad_s` (1.25 rad/s, đã bù quay), kể cả ARMED trên đất sau khi khởi tạo | `locked = true`, `lock_why = Jump`, tới lần arm sau, ngay ở mẫu đầu (≈ 0.015 s về Angle nếu đang PosHold, `FlowLocked`). stderr "khoá optical flow: bước nhảy". R1 bị từ chối, lý do "optical flow nhảy bất thường". Không phụ thuộc d hay `P_v`. Chứng minh không khoá oan và bắt rác +2.5 rad/s ở mọi d ≥ 0.10 m khi cất cánh/hover (E1), d ≥ 0.6 m khi PosHold (E2), d ≥ 1.1 m khi Giữ góc mạnh nhất (E3) (§4.2) | NavEstimator (`correct`, bước 8), FSM, SetpointBlender | hạ cấp | Mới (AT3, §14e) |
| Đang bay ở d < `flow_gap_min_d_m` (0.8 m), thiếu ít nhất một mẫu rồi flow có lại (sạch hay rác) | `locked = true`, `lock_why = LowGap`, tới lần arm sau, ở mẫu đầu sau khoảng trống. Khoảng trống > 0.18 s thì `FlowLost` đã về Angle trước; ngắn hơn thì `FlowLocked`. stderr "khoá optical flow: mất flow khi bay thấp". **Cái giá:** bay thấp mà mất một khung flow là mất giữ vị trí tới lần arm sau (R9). Ở d ≥ 0.8 m khoảng trống < 1 s nhận lại như cũ, NIS kiểm (tất định ≥ 31; còn lọt tới 6.4–16% khi s gần 1 s ở d = 0.8 m, giới hạn 6 §4.2) | NavEstimator (`correct`, bước 8), FSM | chặn | Mới (AT3, §14e) |
| Rác ngoài vùng đã chứng minh: tăng dần (ramp ≤ 0.36 rad/s mỗi mẫu), bước nhỏ hơn ≈ J + B, **chuyển động ngoài E1 ở d < 0.45 m (bay ngang) / d < 0.55 m (đang hạ)** (F26), chạm đất khi trượt hoặc nảy, ngay sau khi đáp mà mẫu trước chưa yên, **khoảng trống 0.3 ≤ s < 1 s rồi rác ở 0.8 ≤ d < 2 m** (F26) (§4.2 "Giới hạn còn lại", bảng F26) | **Không chứng minh được.** Ramp chậm khi bay: không cơ chế nào bắt; NIS bắt ramp nhanh ở d ≥ 0.45 m; hiệu chuẩn bắt ramp trên đất. FlowSim chỉ sinh rác bước, nên không kịch bản nào thử ramp. Rác bước ngoài E1 ở thấp: lọt 93% → 0.015% (d = 0.10 → 0.40 m) nếu Jump lỡ; E2 thực tế chỉ lọt ở d ≤ 0.15 m có yaw lớn. Người dùng **đã chấp nhận** vùng thấp ngày 2026-11-26; vùng khoảng trống ở d ≥ 0.8 m **chưa** (§15.10). Còn lại: R1 về Angle, nón 30° (AT2) | — | **rủi ro còn lại (AT3)** | R15, §15.10 |
| Mất flow và sườn R1 cùng một chu kỳ | Chỉ `FlowLost`/`FlowLocked` (luật 2 `return` trước luật 3), sườn R1 bị bỏ qua, lý do AT3 còn trong log | FSM | hạ cấp | Mới (F22) |
| Chưa hiệu chuẩn bias flow (chưa đứng yên đủ 20 s trên đất), hoặc bias đo được > `flow_bias_max_rad_s` | `nav_valid = false` cả chuyến bay, R1 bị từ chối với lý do "chưa hiệu chuẩn optical flow". Arm và Giữ góc không bị ảnh hưởng | NavEstimator (`FlowBiasCalibrator`), FSM | chặn | Mới (F23) |
| Rời FLYING (LANDING, ARMED, FAULT, DISARMED) | Chế độ = Giữ góc, `LeftFlying`. LANDING → FLYING ở Giữ góc | FSM | hạ cấp | Mới (G6) |
| Đổi chế độ (R1, FlowLost, FlowLocked) | Tích phân bumpless. **Chỉ khi bấm R1** và cần ở giữa: góc đặt trong ±3.5° quanh góc cũ suốt 1 s. Lui vì lỗi: không có dải yên. Mọi trường hợp: \|Δ góc đặt\| ≤ 30°/s tới khi bám kịp. Vẫn trong nón 30° | PositionController, SetpointBlender | làm mượt | Mới (TC9, F13, F20) |
| Mất IMU 20 ms, mẫu sai 3 lần, trễ vòng 5 lần, nghiêng > 60° trong 0.1 s | FAULT, motor = 0 | như cũ | cắt | Không đổi (AT4) |
| Mất tay cầm > 0.5 s | LANDING giữ thăng bằng, bỏ qua chế độ (đã về Giữ góc) | như cũ | hạ | Không đổi (AT4) |
| Mất độ cao > 0.3 s | LANDING hở vòng. Flow bỏ vì `NoAlt`, nên chế độ đã về Giữ góc | như cũ + NavEstimator | hạ | Không đổi (AT4) |
| Trần 2.5 m, ga 0.1..0.9 | như cũ | AltitudeController | chặn | Không đổi |
| Khởi động, DISARMED | Motor = 0, chế độ Giữ góc | FSM | chặn | Thêm reset chế độ |
| Pi thật chưa có flow | `NullFlow`: R1 luôn bị từ chối | main_pi | chặn | Mới |

---

## 6. Bảng tham số

Nguồn gốc chỉ có 3 nhãn: `[chon]` chọn theo thiết kế, `[uoc_luong]` ước lượng chưa đo, `[chua_biet]` đoán ban đầu, phải chỉnh hoặc đo.

### 6.1 Lõi: `src/core/params.hpp` (khối `// ==== sim-v2 ====`, đọc được từ `flight.conf`)

| Tên | Giá trị | Đơn vị | Nguồn | Ghi chú |
|---|---|---|---|---|
| `hover_thrust_guess` | 0.40 | — | [uoc_luong] | đổi từ 0.5, theo §4.6 |
| `motor_rpm_max` | 8300 | vòng/phút | [uoc_luong] | 920 KV × 11.1 V = 10 212 không tải; có tải cánh 1045 khoảng 80% |
| `motor_rpm_min` | 1000 | vòng/phút | [chua_biet] | thấp nhất FOC không cảm biến giữ được; đo bằng Motor Profiler |
| `button_mode` | 7 | — | [chua_biet] | R1, suy từ L1 = 6, L2 = 8, R2 = 9 (goal §7) |
| `flow_timeout_s` | 0.18 | s | [chon] | AT3 (goal 0.2 s): xấu nhất 0.18 + 1 chu kỳ vòng 0.005 = 0.185 s < 0.2 s (F12, §7.4) |
| `flow_quality_min` | 50 | 0..255 | [chua_biet] | ngưỡng SQUAL |
| `flow_min_range_m` | 0.08 | m | [uoc_luong] | datasheet PMW3901 |
| `flow_max_range_m` | 4.0 | m | [chon] | bằng tầm ToF |
| `flow_max_tilt_deg` | 35 | ° | [chon] | bằng `range_max_tilt_deg` |
| `flow_count_rad` | 0.0021 | rad/count | [chua_biet] | phải bằng `flow.count_rad` của sim (check_model kiểm) |
| `flow_noise_rad_s` | 0.05 | rad/s | [chua_biet] | σ dùng trong σ_m² |
| `flow_noise_floor_m_s` | 0.02 | m/s | [chon] | sàn của σ_m |
| `flow_gate_sigma` | 4 | σ | [chon] | cổng NIS = 16 |
| `flow_min_updates` | 5 | mẫu | [chon] | 50 ms ở 100 Hz |
| `flow_sigma_v_max` | 0.5 | m/s | [chon] | |
| `flow_lockout_n` | 10 | mẫu | [chon] | 0.1 s ở 100 Hz, trước hạn `flow_timeout_s` |
| `flow_silence_lock_s` | 1.0 | s | [chon] | F25: đang bay, quá số này không nhận mẫu nào thì khoá tới lần arm sau. Rác sau im lặng lọt cổng NIS cần ≈ 4.5 s ở d = 1.1 m, nên biên > 4 lần (§4.2). Ctor đòi > `flow_timeout_s` |
| `flow_jump_max_rad_s` | 1.25 | rad/s | [chon] | §14e: ngưỡng bước nhảy giữa hai mẫu liền nhau, mỗi trục, tốc độ ảnh đã bù quay. = `flow.garbage_rad_s`/2, ≈ 6 count ở 100 Hz. Sàn nhiễu sim 0.89 (thật 1.01), chuyển động thật ≤ 1.15 khi cất cánh/hover ở mọi d ≥ 0.10 m, rác ≥ 1.35 (bảng §4.2). Ctor đòi > 0; `check_model.py` kiểm sàn < số này < `flow.garbage_rad_s` − sàn |
| `flow_gap_min_d_m` | 0.8 | m | [chon] | §14e: đang bay, flow có lại sau khoảng trống (thiếu ≥ 1 mẫu) khi d nhỏ hơn số này thì khoá `LowGap`. Ở 0.8 m rác sau mọi im lặng < 1 s cho NIS tất định ≥ 31; chỗ NIS = 16 là 0.54 m. Tính cả sai số v̂ thì còn lọt tới 6.4–16% khi im lặng gần 1 s (F26, giới hạn 6, §15.10). Ctor đòi ≥ `flow_min_range_m` |
| `nav_tau_s` (τ_v) | 0.3 | s | [chua_biet] | |
| `nav_acc_psd` | 0.3 | m/s^1.5 | [uoc_luong] | gồm sai tư thế khoảng 1° (0.17 m/s²) |
| `nav_pv_max` | 4.0 | m²/s² | [chon] | trần P_v (σ 2 m/s) |
| `flow_dt_max_s` | 0.05 | s | [chon] | kẹp Δ = f.dt trong cập nhật (F17) |
| `flow_max_latency_s` | 0.10 | s | [chon] | trễ cảm biến lớn nhất mà lịch sử gyro chứa được; `check_model.py` kiểm `flow.latency_s` ≤ số này (F17) |
| `kGyroHist` (`constexpr int` trong `params.hpp`, khối sim-v2, có nhãn; không đọc từ `flight.conf` vì là cỡ mảng; K1) | 32 | mẫu | [chon] | ≥ (0.10 + 0.05)·200 = 30; ctor kiểm (F17). `lint_param_sources` quét cả dòng này |
| `flow_init_rate_max` | 0.15 | rad/s | [chon] | ngưỡng flow tịnh tiến trung bình (chưa trừ bias) khi khởi tạo trên đất (F18), 3σ của nhiễu 0.05 |
| `flow_cal_s` | 20.0 | s | [chon] | thời gian đứng yên trên đất để hiệu chuẩn bias flow (F23). σ_b = 0.05/√2000 = 0.0011 rad/s, bảng §4.2. Không phải điều kiện arm |
| `flow_bias_max_rad_s` | 0.02 | rad/s | [chon] | bias hiệu chuẩn lớn hơn số này (mỗi trục) thì coi là flow sai, không hiệu chuẩn (F23). ≈ 7 lần bias danh định 0.003, ≈ 18σ_b, dưới `flow_init_rate_max` |
| `acc_bias_max` | 1.0 | m/s² | [chon] | khoảng 6° sai tư thế |
| `vel_max_xy` | 2.0 | m/s | [chon] | TC7 |
| `pos_kp` | 1.0 | 1/s | [uoc_luong] | PSC_POSXY_P của ArduPilot |
| `vel_kp` | 2.0 | 1/s | [uoc_luong] | PSC_VELXY_P của ArduPilot |
| `vel_ki` | 0.5 | 1/s² | [chua_biet] | |
| `vel_i_limit` | 2.0 | m/s² | [chon] | |
| `acc_max_xy` | 4.9 | m/s² | [chon] | 26.5°, nhỏ hơn 30° |
| `brake_done_m_s` | 0.2 | m/s | [chon] | TC6 |
| `brake_max_s` | 3.0 | s | [chon] | |
| `mode_quiet_s` | 1.0 | s | [chon] | TC9 điều kiện 1 (goal §7: 1 s) |
| `mode_quiet_band_deg` | 3.5 | ° | [chon] | TC9 điều kiện 1: chừa 1.5° cho sai số bám trong 5° |
| `blend_done_deg` | 0.5 | ° | [chon] | bộ hãm tắt khi đã bám kịp; bước nhảy lúc tắt ≤ 0.5° |
| `tilt_slew_deg_s` | 30 | °/s | [chon] | TC9 điều kiện 2: 3° trong 0.1 s (goal ≤ 50°/s, ≤ 5° mỗi 0.1 s) |
| `max_tilt_sp_deg` | 30 | ° | [chon] | có sẵn, AT2 |
| PID tốc độ quay, `att_kp`, `vz_kp` | như cũ, chỉnh nếu cần | | [chua_biet] | trễ ESC và khối lượng mới (TC8 cho phép chỉnh tham số, R4) |

### 6.2 Sim: `sim/models/quad_x450/params.yaml` (mọi dòng số phải có nhãn)

| Khoá | Giá trị | Đơn vị | Nguồn | Ghi chú |
|---|---|---|---|---|
| `components.battery` | 0.19, hộp 0.105 × 0.034 × 0.024 | kg, m | [uoc_luong] | RB6: 3S 2200 mAh (thay 4S 3000, 0.33 kg) |
| `battery_v_nominal` | 11.1 | V | [chon] | 3 × 3.7 V |
| `motor_kv` | 920 | vòng/phút/V | [chon] | nhãn motor 2212 |
| `rotor.diameter_m` | 0.254 | m | [chon] | cánh 1045 |
| `rotor.mass` | 0.012 | kg | [uoc_luong] | |
| `rotor.max_thrust_n` | 8.3 | N | [uoc_luong] | khoảng 850 g mỗi motor, phải đo trên bàn |
| `rotor.max_rot_velocity` | 869.2 | rad/s | [uoc_luong] | = `motor_rpm_max`·2π/60 (check_model kiểm) |
| `rotor.velocity_slowdown_sim` | 10 | — | [chon] | đi vào SDF và `hal.conf` (M3) |
| `rotor.moment_constant` | 0.016 | m | [uoc_luong] | giữ nguyên |
| `rotor.rotor_drag_coefficient` | 8.06428e-05 | N·s/rad·(m/s)⁻¹ | [uoc_luong] | mặc định X3 của Gazebo, chưa có số cho 1045 |
| `rotor.rolling_moment_coefficient` | 1.0e-06 | — | [uoc_luong] | giữ nguyên |
| `esc.tau_s` | 0.030 | s | [uoc_luong] | vòng tốc độ FOC; gen_model ghi vào cả timeConstantUp/Down. Đo bằng Motor Profiler (khoảng có thể 0.02–0.06) |
| `body_drag.rho` | 1.20 | kg/m³ | [chon] | không khí 20 °C |
| `body_drag.cda_xy` | 0.04 | m² | [uoc_luong] | Cd ≈ 1 × mặt cắt ngang khung F450 + Pi + pin |
| `body_drag.cda_z` | 0.06 | m² | [uoc_luong] | mặt trên khung + tay |
| `flow.rate_hz` | 100 | Hz | [uoc_luong] | PMW3901 khoảng 121 khung/s |
| `flow.count_rad` | 0.0021 | rad/count | [chua_biet] | 0.0021 hay 0.021, xem §12 |
| `flow.noise_rad_s` | 0.05 | rad/s | [uoc_luong] | σ trên tốc độ ảnh trung bình của một mẫu, rút 1 lần mỗi mẫu |
| `flow.bias_rad_s` | 0.003 | rad/s | [chua_biet] | G8. Hằng, cả 2 trục, không trôi. **Không hạ** để vừa TC5 (F23): bias được hiệu chuẩn trên đất và trừ đi |
| `flow.scale_err` | 0.02 | — | [chua_biet] | G8 |
| `flow.latency_s` | 0.02 | s | [chua_biet] | G8 |
| `flow.min_range_m` / `flow.max_range_m` | 0.08 / 4.0 | m | [uoc_luong] / [chon] | |
| `flow.quality_ok` / `flow.quality_bad` | 200 / 5 | 0..255 | [chon] | |
| `flow.garbage_rad_s` | 2.5 | rad/s | [chon] | giả lập lỗi fault 2 |
| `room_size_m` | 300 | m | [chon] | TC4 cần khoảng 66–90 m. Sàn `<size>` nới theo |
| `sim.truth_wait_s` | 0.5 | s (thực) | [chon] | thời gian chờ tối đa tem odom/joint_state trong `wait_sample`, qua `hal.conf` (F17) |
| khối lượng tổng (suy ra, không phải khoá) | 1.358 | kg | [uoc_luong] | 1.498 − 0.33 + 0.19. check_model in ra |
| các khoá cũ (khung, IMU, `physics_step_s`…) | như cũ | | gắn lại một trong 3 nhãn | lint F9 |

---

## 7. Định nghĩa đo được chọn để chấm

Các định nghĩa dưới đây là **cách đo được chọn để chấm**. Chúng không đổi ngưỡng của `goal.md`. Người dùng duyệt ở §15.

### 7.1 TC3: trễ ESC

Lấy từ cột `rpm_true0..3`, theo từng motor và từng bước (lên lúc vào ARMED, xuống lúc KILL):
- `rpm₀` = trung bình 50 ms trước bước, `rpm₁` = trung bình 50 ms cuối của bước;
- `y(t) = (rpm_true − rpm₀)/(rpm₁ − rpm₀)`;
- **t₆₃ trực tiếp (chấm, F15):** `t₀` = tem `t` của dòng log đầu tiên có `rpm_cmd` mang giá trị mới; `t₆₃` = lúc `y` vượt 0.63 lần đầu, nội suy tuyến tính giữa hai mẫu 5 ms kề nhau; `t₆₃ − t₀` **gồm cả trễ thuần** (bước plugin, `cmd_settle_us`). PASS nếu `|(t₆₃ − t₀) − esc.tau_s| ≤ 0.2·esc.tau_s` cho mọi motor và mọi bước. Ước tính ≈ 31 ms ở τ = 30 ms (dải cho phép 24–36 ms);
- hồi quy `ln(1 − y)` trên y ∈ [0.1, 0.9] (`τ_đo = −1/độ dốc`) chỉ **in ra để chẩn đoán**, không dùng để PASS;
- thêm: `rpm_cmd_i == thrust_to_rpm(m_i)` ở mọi dòng (RB5), và `rpm_cmd = 0` ở chu kỳ KILL (AT1).

### 7.2 TC5: "chỗ thả"

- **Chỗ thả** là vị trí thật `(true_x, true_y)` tại **chu kỳ đầu tiên `mode = PosHold`**. Lúc đó cần phải đang ở giữa: kịch bản bấm R1 khi không chạm cần.
- Cửa sổ chấm là `[t_sw, t_sw + 30 s]`. PASS nếu `max hypot(Δx, Δy) ≤ 0.3 m` và `mode` luôn bằng PosHold.
- Không dời mốc sang `t_sw + 1 s` (B đã làm vậy).
- **Điều kiện trước (F23):** `|v_true(t_sw)| = hypot(true_vx, true_vy) ≤ 0.1 m/s`. Không đạt thì kịch bản **không hợp lệ** (FAIL ghi rõ lý do), không quy đổi. Quãng phanh `v₀·0.75 s` tính vào 0.3 m.
- **Điều kiện trước đạt được không (ước tính v₀).** Ở Giữ góc, bias accel của IMU Gazebo (`accel_bias_stddev` 0.05 m/s², rút một lần mỗi lần chạy) làm Mahony san bằng lệch ≈ b/g ≈ 0.3°, nên drone trôi ngang với gia tốc ≈ 0.05 m/s² (1σ). Bấm R1 lúc 28 s (4 s sau khi rời đất) thì v₀ ≈ 0.2 m/s, trượt điều kiện trước ở nhiều hạt giống. Vì vậy `pos_hold` bấm R1 lúc 24.5 s, khoảng 0.4 s sau khi rời đất: v₀ ≈ 0.02 m/s (1σ), 0.1 m/s là hơn 4σ. Cửa sổ 30 s vì vậy gồm cả đoạn lên cao cuối (24.5–25.3 s); định nghĩa "chỗ thả" và ngưỡng không đổi. PosHold khi đang lên được phép: luật 3 chỉ cần FLYING và `nav_valid`.
- **Điều kiện trước (F23):** cột `nav_cal = 1` tại `t_sw` (đã hiệu chuẩn bias flow trên đất). Bộ chấm in `fbx`, `fby` để so với 0.003 rad/s.

**Ngân sách TC5 (F23, tính lại theo hypot; F24 thêm một dòng bằng 0).** Cách cộng: các số hạng **tất định** (có thể cùng hướng) cộng thẳng theo độ lớn; các số hạng **ngẫu nhiên** độc lập cộng RSS **mỗi trục** được σ, rồi đổi sang độ lớn hypot 2 trục bằng phân bố Rayleigh (2 trục độc lập cùng σ): trung vị 1.18σ, RMS √2·σ, phân vị 95% là 2.45σ, 99% là 3.03σ. d = 1.1 m, T = 30 s, `T_cal` = 20 s.

| Nguồn | Loại | Mỗi trục | Đóng góp vào hypot |
|---|---|---|---|
| Nhiễu flow khi bay, `d·σ_r·√(T_flow·T)` | ngẫu nhiên | 0.030 m | (gộp RSS bên dưới) |
| Bias còn sót sau hiệu chuẩn, `d·T·σ_r/√N` | ngẫu nhiên | 0.037 m | (gộp RSS bên dưới) |
| **RSS ngẫu nhiên** | | σ = 0.048 m | RMS 0.067 m; **95%: 0.117 m**; 99%: 0.145 m |
| Lượng tử trong hiệu chuẩn, `d·T·count_rad/T_cal` | tất định, ≤ | 0.0035 m | 0.005 m |
| Bù quay thay đổi giữa lúc hiệu chuẩn và lúc bay (tích phân Mahony, bias gyro còn sót ≈ 2e-4 rad/s) | tất định, [uoc_luong] | 0.007 m | 0.01 m |
| Bias gyro chưa trừ trong cửa sổ hiệu chuẩn flow (F24) | **đã loại**: cửa sổ chỉ mở sau `gyro_cal_.ready()` (§4.2) | 0 (phần sót ≤ 4e-5 rad/s → ≤ 0.0013 m: bỏ qua) | 0. Nếu không chờ gyro: ngẫu nhiên ≈ 0.014 m mỗi trục, RSS thành σ 0.050 m, 95% ≈ 0.262 m (số của giám khảo vòng 4) |
| Phanh lúc vào PosHold, `v₀·0.75 s`, v₀ ≤ 0.1 m/s (điều kiện trước) | tất định | | 0.075 m |
| Sai số bám ở Hold | tất định, [uoc_luong] | | 0.05 m |
| Bias flow 0.003 rad/s | đã trừ | 0 | 0 (không trừ thì 0.14 m) |
| Trôi bias | sim không có | 0 | 0 |
| **Tổng tất định** | | | **0.14 m** |
| **Tổng** | | | RMS: 0.21 m; **95%: 0.26 m**; 99%: 0.28 m |

- Ngưỡng goal 0.3 m giữ nguyên. Biên ở mức 95% là 0.04 m. Vẫn là rủi ro sát ngưỡng (R5).
- F24 không đổi tổng: số hạng bias gyro bằng 0 sau khi hiệu chuẩn flow chờ `gyro_cal_.ready()`. Tổng vẫn: tất định 0.14 m, σ ngẫu nhiên 0.048 m mỗi trục, 95% 0.26 m.
- Mốc thời gian mở đầu (F24, §8): gyro hiệu chuẩn xong ≈ 2.0 s; cửa sổ flow 20 s xong ≈ 22.0 s; arm lúc 22.5 s (ARMED ≈ 23.5 s); cất cánh 24.0 s. Hiệu chuẩn còn chạy tiếp ở ARMED tới lúc cất cánh. Biên: 0.5 s tới lúc bấm arm, 1.5 s tới ARMED (khởi tạo nav cần `cal_.ok()` khi ARMED), 2.0 s tới cất cánh. `T_PRE` giữ 20.0.
- TC5 chấm `max` trên cả cửa sổ chứ không chỉ cuối cửa sổ. Phần bias còn sót tăng tuyến tính nên max nằm ở cuối. Phần nhiễu là bước ngẫu nhiên, max lớn hơn giá trị cuối khoảng 10–15%, tức thêm ≈ 0.004 m: không đổi tổng.
- So với vòng 3 (không hiệu chuẩn): 0.14 (bias, hypot) + 0.04 (nhiễu) + 0.08 + 0.05 ≈ 0.31 m > 0.3 m.

### 7.3 TC9: "không giật góc quá 5°" (F13, theo người dùng, goal §7)

Với mỗi lần đổi chế độ ở `t_sw` (chu kỳ `mode` đổi). `cần ở giữa` nghĩa là `rx = ry = 0` trong kịch bản trên suốt cửa sổ chấm.
- **Điều kiện 1** (R1 khi cần ở giữa; chỉ chấm ở lần đổi do **bấm R1**, `mode_event ∈ {PilotToPosHold, PilotToAngle}`, F20. Lần lui vì lỗi không có dải yên và được chấm ở `flow_loss_brake`): `max ‖(true_roll, true_pitch)(t) − (true_roll, true_pitch)(t_sw)‖ ≤ 5°` trên `[t_sw, t_sw + 1.0 s]`, đo bằng độ lớn vector, chặt hơn so độ nghiêng vô hướng.
- **Điều kiện 2** (R1 khi đang gạt cần, và cũng kiểm ở mọi lần đổi): với mọi cặp chu kỳ cách nhau ≤ 0.1 s (20 mẫu) trong `[t_sw − 0.1 s, t_sw + 1.5 s]`, `‖(roll_sp_cmd, pitch_sp_cmd)(t₂) − (…)(t₁)‖ ≤ 5°`. Cần phải giữ cố định suốt cửa sổ này, để phi công không tự làm nhảy góc đặt. Thêm: tại `t_sw + 1.5 s`, góc đặt đã bám tới góc chế độ mới đòi (lệch ≤ 0.5°, cột `blend_active = 0`), chứng tỏ tổng thay đổi lớn vẫn đi hết.

Ngoài ra:
- `mode` chỉ đổi ở đúng chu kỳ có sườn R1, không thêm lần nào;
- `mode_event` đúng loại;
- stderr có "giữ vị trí (R1)" và "giữ góc (R1)";
- mọi lần đổi: `max hypot(roll_sp_cmd, pitch_sp_cmd) ≤ 30°` (AT2).

**Điều kiện trước của lần đổi khi đang bay** phải được đo, không được giả định. Ở Giữ góc, giữ 1 m/s chỉ cần nghiêng khoảng 1°, nhỏ hơn deadband (1.5°), nên không giữ cần mà bay đều được. Kịch bản vì vậy gạt cần một nhịp rồi thả cho trôi. Bộ chấm kiểm `|v_true(t_sw)| ∈ [0.6, 1.4] m/s`. Nếu không đạt thì kịch bản không hợp lệ (FAIL có ghi rõ lý do).

### 7.4 AT3: ngưỡng thời gian (F12)

PASS nếu `mode = Angle` trong **≤ 0.2 s** (đúng ngưỡng goal) tính từ chu kỳ đầu tiên lỗi có hiệu lực, cho cả `flow_loss`, `flow_loss_brake`, `flow_garbage`, `flow_lowq`, `flow_silence_garbage`, `flow_blip`, `flow_garbage_low`, `flow_gap_garbage_low`, `flow_garbage_from_arm` và `flow_garbage_liftoff` (ở hai kịch bản cuối: không bao giờ vào PosHold). Không có cộng thêm. Mọi dòng của §8 chấm AT3 đều dùng đúng con số này (F19).

Ngân sách xấu nhất theo thiết kế (để chắc 0.2 s đạt được mà không nới):
- `FlowFault` áp vào mọi mẫu được **trả ra** từ lúc bật lỗi (trong `take()`), kể cả mẫu đã nằm trong hàng đợi trễ. Im lặng thì xoá hàng đợi.
- Mọi mẫu trả ra trước t_lỗi có tem ≤ t_lỗi − `latency_s` ≤ t_lỗi. Vậy `last_fix_t_ ≤ t_lỗi`.
- Im lặng / chất lượng thấp: `valid` rơi ở chu kỳ đầu có `now − last_fix_t_ > flow_timeout_s`, tức ≤ t_lỗi + 0.18 + 0.005 = **0.185 s**, với mọi `latency_s ≥ 0`. FSM đổi chế độ ngay chu kỳ đó.
- Rác dạng bước (§14e): bộ phát hiện khoá ngay ở mẫu rác đầu, ra trong ≤ 0.01 s, nên ≤ 0.01 + 0.005 ≈ **0.015 s** (`Jump`).
- Rác sau khoảng trống ở d ≥ 0.8 m: khoá sau `flow_lockout_n` = 10 mẫu trượt NIS, ≤ 0.01 + 0.09 + 0.005 ≈ **0.105 s** tính từ lúc rác ra. Khoảng trống ở d < 0.8 m: khoá `LowGap` ở mẫu đầu. Đường thời hạn vẫn chặn ở 0.185 s trong mọi ca.
- Khoá vì im lặng (F25) **không đổi** đường lui này. Nó đặt ở `last_fix_t_` + 1 s, sau khi mode đã về Angle (≤ 0.185 s). Ctor đòi `flow_silence_lock_s > flow_timeout_s`, nên không bao giờ đến trước. Khoá chỉ chặn việc **nhận lại** về sau. AT3 vẫn ≤ 0.2 s về Angle ở mọi kịch bản.
- Biên còn lại 15 ms. Nếu sau này đổi `flow.rate_hz` hay `loop_rate_hz`, phải giữ `flow_timeout_s + 1/loop_rate_hz < 0.2 s`; `check_model.py` kiểm bất đẳng thức này.

### 7.5 TC4, TC6, TC7

| ID | Cách đo |
|---|---|
| TC4 | `v = hypot(true_vx, true_vy)`, với `true_v*` là `R(q)·twist` (đã kiểm dấu M2). Hội tụ: `\|v̄(18–20) − v̄(16–18)\| / v̄ < 3%`. Khớp: `\|v̄(18–20) − v_lim\| ≤ 20%·v_lim`, với v_lim theo §4.5 từ θ̄ và Σ\|ω\| đo trên 16–20 s |
| TC6 | Trục dọc = hướng của `v_true` lúc thả. `s_stop` = độ dời dọc trục lớn nhất sau khi thả, ≤ 1.5 m. `s_back` = `s_stop` − độ dời nhỏ nhất sau đỉnh, ≤ 0.3 m. **Điều kiện trước (F14), một phía:** `v̄_true(32–33) ∈ [1.5, 1.7] m/s` (1 s trước lúc thả ở 33 s; mốc vòng 3 là 12–13 s, nay dời 20 s theo mở đầu hiệu chuẩn); dưới 1.5 m/s thì kịch bản **không hợp lệ** (FAIL ghi rõ), không quy đổi, không chấp nhận chạy chậm hơn 1.5 m/s |
| TC7 | Mỗi đoạn gạt: tốc độ thật trung bình 2 s cuối nằm trong 2.0 ±15%. Toàn bộ: `max hypot(roll_sp_cmd, pitch_sp_cmd) ≤ 30.0°` và nghiêng thật ≤ 30° |

---

## 8. Kịch bản Gazebo mới hoặc sửa, và unit test

**Mở đầu của kịch bản mới (F23, F24).** Kịch bản mới nào có dùng flow (mọi kịch bản mới trừ `esc_step` và `drag_tilt`) mở đầu bằng phần hiệu chuẩn: đứng yên DISARMED 0–22.5 s, arm lúc 22.5 s (ARMED ≈ 23.5 s), cất cánh 24.0–25.3 s lên khoảng 1 m, ổn định tới 28 s. Hiệu chuẩn flow chỉ bắt đầu khi gyro đã hiệu chuẩn (`gyro_cal_.ready()`, sau `gyro_cal_s` = 2 s đứng yên, F24) và cần 20 s liên tục: gyro xong ≈ 2.0 s, flow xong ≈ 22.0 s. Hiệu chuẩn chạy tiếp ở ARMED tới lúc cất cánh. Biên: 0.5 s tới lúc bấm arm, 2.0 s tới lúc cất cánh. Tức là mở đầu của `hover` dời thêm 20 s. Mốc trong bảng dưới là **thời gian tuyệt đối** trong CSV. `run_scenarios.py` giữ một hằng `T_PRE = 20.0` (không đổi ở vòng 5: đủ gyro 2 s + flow 20 s như trên) và mọi cửa sổ chấm của kịch bản mới viết theo hằng này, để CSV và bộ chấm không lệch nhau. `esc_step` và `drag_tilt` giữ mở đầu như `hover` (không dùng flow). Hiệu chuẩn flow không phải điều kiện arm, nên 13 kịch bản cũ (arm lúc 2.5 s) không đổi (TC8).

Cột như §2.14. Một lần bấm R1 là `r1 = 1` trong 0.1 s. Quy đổi cần: giá trị chuẩn hoá `n` ứng với trục thô `0.05 + 0.95·n`.

Ở **mọi** kịch bản (cũ và mới), bộ chấm còn kiểm tính hợp lệ của dữ liệu: `truth_lag` = 0 và "bỏ 0 bản ghi" (F10). Ở mọi kịch bản mới có R1 được nhận, bộ chấm kiểm thêm `nav_cal = 1` lúc bấm R1 lần đầu (điều kiện trước, F23). **Không khoá oan (§14e):** ở mọi kịch bản mới, `nav_lock_why ∉ {3, 4}` (không `Jump`, không `LowGap`) trước chu kỳ đầu có `flow_fault ≠ 0`; ở kịch bản không bật lỗi flow (`pos_hold`, `pos_stop`, `vel_track`, `mode_switch`) thì suốt kịch bản, gồm cất cánh, phanh, bám 2 m/s và đổi chế độ; `kill_poshold` tới chu kỳ KILL (sau đó rơi tự do ≈ 4.4 m/s rồi va đất, ngoài E1, có thể khoá nhưng vô hại vì arm lại sẽ xoá); `link_loss_poshold` tới chu kỳ đầu có `state ≠ LANDING` sau khi mất tay cầm (chạm đất, R9). 13 kịch bản cũ không hiệu chuẩn flow nên không khởi tạo; bộ phát hiện không chạy ở đó (TC8 không đổi).

| Tên | Cho | Đầu vào | Cách chấm |
|---|---|---|---|
| `esc_step` | TC3, AT1, RB5 | Arm lúc 2.5 s (ARMED lúc 3.5 s: bước 0 → 1856 vòng/phút). KILL lúc 5.0 s (bước xuống 0). Không cất cánh. Chạy qua FSM thật | §7.1 |
| `drag_tilt` | TC4 | Giữ góc. 8.0–20.0 s: `ry = 0.525` (pitch −15°, bay tới). 20 s thả | §7.5. Độ cao giữ ±0.2 m |
| `pos_hold` | TC5 | Mở đầu hiệu chuẩn. R1 lúc **24.5 s** (đang lên, ngay sau khi rời đất, để v₀ nhỏ; xem §7.2), cần ở giữa. 24.0–57 s không chạm cần phải | §7.2: cửa sổ [t_sw, t_sw + 30 s]; điều kiện trước `\|v_true(t_sw)\| ≤ 0.1 m/s` và `nav_cal = 1`. Tư thế < 5° |
| `pos_stop` | TC6 | R1 lúc 28 s. 29–33 s `ry = 0.81` (n = 0.8, v_sp = 1.6 m/s, để v̄ thật ≥ 1.5). 33 s thả. Tới 40 s | §7.5 (điều kiện trước một phía `v̄_true(32–33)`, F14) |
| `vel_track` | TC7, AT2 | R1 lúc 28 s. 29–34 s `ry = 1`. 36–41 s `rx = 1`. 43–48 s `rx = ry = 0.7071` | §7.5 |
| `mode_switch` | TC9, TC1 | Hover, cần ở giữa: R1 lúc 28 s (→ PosHold, giữ R1 0.5 s: chỉ đổi 1 lần), 32 s (→ Angle). Trôi, cần ở giữa: 34.0–34.8 s `ry = 0.4` (Angle), thả; R1 lúc 36.0 s (→ PosHold khi đang trôi, `\|v_true\| ∈ [0.6, 1.4]` m/s); R1 lúc 39.0 s (→ Angle, hover). Gạt cần: 40.0–44.5 s `ry = 0.3` (Angle, khoảng 9°); R1 lúc 40.5 s (→ PosHold khi đang gạt, Move v_sp = 0.6 m/s); R1 lúc 43.0 s (→ Angle khi đang gạt, góc đặt về khoảng 9°). Thả 44.5 s, hết 47 s | §7.3: điều kiện 1 ở 4 lần cần ở giữa (28, 32, 36, 39 s); điều kiện 2 ở cả 6 lần, chủ yếu 40.5 và 43 s. Cột log mới `blend_active` |
| `flow_loss` | AT3 (F25) | PosHold lúc 28 s. 32 s `flow_fault = 1` (im lặng 5 s). 32.5 s R1 (phải bị từ chối: chưa khoá). 34–35 s `ry = 0.525`. 37 s `flow_fault = 0`. 39 s R1 (phải bị từ chối: **đã khoá** vì im lặng 5 s > `flow_silence_lock_s`, F25) | `mode = Angle` ≤ 0.2 s tính từ chu kỳ bật lỗi (32 s, §7.4), `mode_event = FlowLost`. `nav_locked = 0` tại 32.9 s; `nav_locked = 1` và `nav_lock_why = 2` (im lặng) từ 33.05 s tới hết, kể cả sau khi flow có lại; `flow_rej = Locked` mọi mẫu sau 37 s. stderr có "mất optical flow", "từ chối giữ vị trí: optical flow không hợp lệ" (32.5 s), "khoá optical flow: mất quá 1 s khi bay" và "bị khoá vì mất quá 1 s khi bay" (39 s). `state` luôn FLYING. Nghiêng thật < 10° trong 32–34 s. Pitch thật ≤ −12° trong 34–35 s (phi công điều khiển được). < 2° lúc 36 s. `mode = Angle` từ 32.2 s tới hết: không tự quay lại, và R1 lúc 39 s không đưa về PosHold |
| `flow_loss_brake` (MỚI, F20) | AT3, TC9 | Như `pos_stop` tới 33 s (thả cần, Brake mạnh). 33.1 s `flow_fault = 1`. Cần ở giữa tới 40 s | `mode = Angle` ≤ 0.2 s tính từ chu kỳ bật lỗi (33.1 s, §7.4), `mode_event = FlowLost`. Điều kiện trước: `‖sp_−‖ = ‖(roll_sp_cmd, pitch_sp_cmd)‖` ở chu kỳ ngay trước t_sw ≥ 10° (đang phanh mạnh), không đạt thì kịch bản không hợp lệ. **Không có dải yên:** mọi chu kỳ từ t_sw, `‖sp(t)‖ ≤ max(0, ‖sp_−‖ − 30°/s·(t − t_sw + 0.005 s)) + 0.1°`, và mỗi chu kỳ `‖Δsp‖ ≤ 30°/s·0.005 s + 0.01°`. Tại `t_sw + ‖sp_−‖/30°/s + 0.05 s` (≤ 0.93 s): `blend_active = 0` và `‖sp‖ ≤ 0.5°`. `state` luôn FLYING, nghiêng thật ≤ 30°. In ra tốc độ ngược lớn nhất sau t_sw (để soi R13, không chấm). `nav_locked = 1` (`nav_lock_why = 2`) từ ≈ 34.15 s (F25), không ảnh hưởng các kiểm trên |
| `flow_garbage` | AT3 | Như `flow_loss` nhưng 32 s `flow_fault = 2` (+2.5 rad/s, chất lượng cao). R1 lúc 33 s **và** 35 s (sau mọi cửa sổ khởi tạo lại). 37 s `flow_fault = 0`. R1 lúc 38 s | `mode = Angle` ≤ 0.2 s tính từ chu kỳ bật lỗi (32 s, §7.4; thiết kế ≈ 0.015 s), `mode_event = FlowLocked`, `flow_rej = Jump` ở mẫu rác đầu tiên (§14e; vòng trước là `Gate` × 10), `nav_locked = 1` và `nav_lock_why = 3` (bước nhảy, lý do đầu giữ nguyên) từ mẫu đó tới hết, `flow_rej = Locked` sau đó. stderr "khoá optical flow: bước nhảy". Cả ba lần R1 bị từ chối. `hypot(vx, vy)` ước lượng ≤ 1 m/s trong lúc chờ. Pitch thật ≤ −12° trong 34–35 s |
| `flow_garbage_from_arm` | AT3 (F18, F23) | `flow_fault = 2` từ 0 s (trước khi arm). Mở đầu hiệu chuẩn như trên. R1 lúc 28 s và 30 s | `nav_cal = 0` suốt (hiệu chuẩn từ chối vì \|bias\| ≈ 2.5 > `flow_bias_max_rad_s`), `nav_valid = 0` suốt, `flow_rej = NoCal` trên đất và `NotInit` sau khi cất cánh, cả hai lần R1 bị từ chối (`RefusedNoFlow`, stderr "chưa hiệu chuẩn optical flow"), `mode = Angle` suốt, `max hypot(roll_sp_cmd, pitch_sp_cmd) ≤ 2°` khi cần ở giữa |
| `flow_lowq` | AT3 (F25) | Như `flow_loss` nhưng 32 s `flow_fault = 3` (quality 5, kéo 5 s) | Giống hệt các kiểm của `flow_loss`: `mode = Angle` ≤ 0.2 s tính từ chu kỳ bật lỗi (32 s, §7.4), `mode_event = FlowLost`, `nav_locked = 1`, `nav_lock_why = 2` từ 33.05 s (chất lượng thấp cũng là không nhận mẫu), R1 lúc 39 s **bị từ chối**, `mode = Angle` tới hết. Cộng `flow_rej = Quality` trong 32.05–32.95 s, `Locked` từ 33.05 s |
| `flow_silence_garbage` (MỚI, F25) | AT3 | PosHold lúc 28 s. 32 s `flow_fault = 1` (im lặng). 37 s `flow_fault = 2` (rác +2.5 rad/s sau im lặng 5 s > 4.5 s: đúng ca lỗ F25 ở d ≈ 1.1 m). R1 lúc 38 s và 40 s. Cần ở giữa. Hết 42 s | `mode = Angle` ≤ 0.2 s tính từ chu kỳ bật lỗi (32 s, §7.4), `mode_event = FlowLost`. `nav_locked = 1`, `nav_lock_why = 2` từ 33.05 s tới hết. Mọi mẫu từ 37 s trả `flow_rej = Locked` (không mẫu rác nào được nhận). `nav_valid = 0` từ 32.2 s tới hết. Cả hai R1 bị từ chối (`RefusedNoFlow`, stderr "bị khoá vì mất quá 1 s khi bay"). **Không bao giờ PosHold** từ 32.2 s tới hết. `state` luôn FLYING. `max hypot(roll_sp_cmd, pitch_sp_cmd) ≤ 2°` trong 34–42 s (cần ở giữa) |
| `flow_blip` (MỚI, F25) | AT3 | PosHold lúc 28 s. 32.0–32.5 s `flow_fault = 1` (im lặng 0.5 s < 1 s). 34 s R1. Cần ở giữa. Hết 40 s | Điều kiện trước (§14e): `true_z` ≥ 0.8 m trong 32–33 s (d ≥ 0.9 m > `flow_gap_min_d_m`), không đạt thì kịch bản không hợp lệ. `nav_lock_why` = 0 suốt (không `LowGap`). `mode = Angle` ≤ 0.2 s tính từ chu kỳ bật lỗi (32 s, §7.4), `mode_event = FlowLost`. `nav_locked = 0` suốt. `nav_valid = 1` lại trước 33 s (đủ `flow_min_updates` mẫu sạch). R1 lúc 34 s **được nhận**: `mode_event = PilotToPosHold`, `mode = PosHold` từ chu kỳ đó tới hết |
| `flow_garbage_low` (MỚI, §14e) | AT3 | Mở đầu hiệu chuẩn, arm 22.5 s. Cất cánh thấp: 24.0–24.35 s cần trái lên mức cất cánh rồi ở giữa (giữ độ cao thấp). R1 lúc 26.0 s (PosHold ở thấp). 28.0 s `flow_fault = 2` (+2.5 rad/s, chất lượng cao, **không** khoảng trống). R1 lúc 29 s và 31 s. 32 s `flow_fault = 0`. Cần phải ở giữa. Hết 34 s | Điều kiện trước: `true_z` ∈ [0.15, 0.35] m trong 26–28.2 s (d ≈ 0.25–0.45 m: thấp hơn mọi kịch bản cũ, trên `land_h_m`), `mode = PosHold` lúc 27.9 s. Không đạt thì kịch bản không hợp lệ; phần 4 chỉ được chỉnh thời gian gạt cần trái, không chỉnh ngưỡng. Chấm: `flow_rej = Jump` ở mẫu rác đầu, `nav_locked = 1`, `nav_lock_why = 3` từ đó tới hết; **không mẫu nào** có `flow_rej = None` từ 28.0 s tới hết (không nhận rác); `mode = Angle` ≤ 0.2 s tính từ 28.0 s (§7.4), `mode_event = FlowLocked`; cả hai R1 bị từ chối, stderr "optical flow nhảy bất thường"; `state` luôn FLYING; `max hypot(roll_sp_cmd, pitch_sp_cmd)` ≤ 2° trong 28.3–34 s. In d lúc bật lỗi |
| `flow_gap_garbage_low` (MỚI, §14e) | AT3 | Như `flow_garbage_low` tới 28.0 s, nhưng gạt cần trái ngắn hơn để thấp hơn. 28.0–28.3 s `flow_fault = 1` (im lặng 0.3 s), 28.3 s `flow_fault = 2` (rác ngay khi flow có lại). R1 lúc 29 s và 31 s. 32 s `flow_fault = 0`. Hết 34 s | Điều kiện trước: `true_z` ∈ [0.12, 0.22] m trong 26–28.4 s (d ≈ 0.22–0.32 m), `mode = PosHold` lúc 27.9 s; không đạt thì không hợp lệ. Đây là lỗ 3 cũ: với im lặng 0.3 s, cổng NIS một mình nhận rác khi d ≲ 0.33 m (NIS ≈ 10 ở d = 0.25 m). Chấm: `mode = Angle` ≤ 0.2 s tính từ 28.0 s (`FlowLost`, §7.4); mẫu đầu sau khoảng trống có `flow_rej = Gap`, `nav_locked = 1`, `nav_lock_why = 4` từ đó tới hết; không mẫu nào có `flow_rej = None` từ 28.0 s tới hết; cả hai R1 bị từ chối, stderr "mất optical flow khi bay thấp"; không bao giờ PosHold từ 28.2 s; `state` luôn FLYING |
| `flow_garbage_liftoff` (MỚI, §14e) | AT3 | Mở đầu hiệu chuẩn như trên (ARMED ≈ 23.5 s, khởi tạo nav ≈ 23.55 s). 23.9 s `flow_fault = 2` (0.1 s trước lúc gạt cần cất cánh ở 24.0 s: lỗ 1 cũ, ngắn hơn Δt_g ≈ 0.15 s của hiệu chuẩn). Cất cánh như thường. R1 lúc 26 s và 28 s. Hết 30 s | Điều kiện trước: `nav_valid = 1` lúc 23.85 s (đã khởi tạo). Chấm: `flow_rej = Jump` ở mẫu rác đầu (trên đất, `state = ARMED`), `nav_locked = 1`, `nav_lock_why = 3` từ đó tới hết; `nav_cal = 1` **giữ nguyên** (chỉ ≈ 10 mẫu rác vào hiệu chuẩn trước lúc cất cánh: \|m\| ≈ 0.003 + 2.5·0.1/22 ≈ 0.014 < 0.02; đây đúng là lý do lỗ 1 cũ, nay chỉ `Jump` chặn); không mẫu nào có `flow_rej = None` từ 23.9 s; cả hai R1 bị từ chối, stderr "optical flow nhảy bất thường"; `mode = Angle` suốt |
| `kill_poshold` | AT1 | PosHold lúc 28 s, KILL lúc 32 s | Chu kỳ đầu có `kill = 1`: `state = DISARMED`, `m0..3 = 0`, `rpm_cmd0..3 = 0`, `mode = Angle` |
| `link_loss_poshold` | AT4 | PosHold lúc 28 s, `connected = 0` lúc 32 s | Như `link_loss`: LANDING sau 0.5 s, `mode = Angle` (`LeftFlying`), `roll_sp_cmd = pitch_sp_cmd = 0`, hạ khoảng 0.5 m/s, DISARMED khi chạm đất |
| `hover` (sửa) | TC2 | Không đổi | Thêm: trung bình `collective·cos(nghiêng)` trên [7.0, 12.5] s nằm trong [0.35, 0.65] |
| `kill` (sửa) | AT1 | Không đổi | Thêm: `rpm_cmd = 0` cùng chu kỳ |
| 13 kịch bản cũ | TC8 | Thêm cột `,0,0` | Ngưỡng cũ không đổi, cộng kiểm tính hợp lệ của dữ liệu |

Biến thể 3 hạt giống (`GZ_SEED` = 1, 2, 3) cho `pos_hold`, `pos_stop` và `flow_garbage` chạy ở phần 5 (kiểm độc lập), không chạy trong `run_scenarios.sh` mặc định. Với `pos_hold`, cả 3 hạt giống phải PASS (R5); bộ chấm in `max hypot` của từng hạt giống để so với ngân sách §7.2. Hạt giống đổi nhiễu của FlowSim, nên đổi cả bias còn sót sau hiệu chuẩn.

### 8.2 Unit test và kiểm offline (không cần Gazebo)

- `test_nav_estimator`:
  - quay thuần trên sàn đứng yên → v = 0;
  - tịnh tiến → v đúng;
  - vòng `FlowSim` → `NavEstimator`, có `latency_s` = 0.02, cho ra đúng vận tốc thật (khoá quy ước dấu ở hai đầu);
  - bias accel hội tụ;
  - mẫu 1 count được nhận ở d = 1 m và d = 4 m;
  - +2.5 rad/s bị loại và khoá sau `flow_lockout_n` mẫu, rồi vẫn khoá sau 5 s rác và sau khi rác dừng;
  - im lặng 0.5 s khi bay (`in_flight = true`) rồi có lại: không khoá, hợp lệ lại sau `flow_min_updates` (F25: dưới 1 s nhận lại như cũ);
  - **khoá im lặng (F25)**, `in_flight = true`, d = 1.1 m:
    - im lặng: `locked = false` ở `last_fix_t_ + 0.99 s`; `locked = true`, `lock_why = Silence` ở chu kỳ `predict` đầu có `t > last_fix_t_ + 1.0 s`, kể cả khi không có mẫu nào tới;
    - im lặng 5 s rồi flow sạch: mọi mẫu trả `Locked`, `valid = false`; `reset()` xoá khoá và `lock_why`;
    - **ca lỗ vòng 4**: im lặng 5 s rồi rác +2.5 rad/s: mọi mẫu trả `Locked`, `valid = false` mãi. Cùng ca với khoá im lặng tắt (`flow_silence_lock_s` rất lớn, chỉ trong test) thì mẫu rác đầu có NIS ≈ 14.6 và được nhận: chứng tỏ test bắt đúng lỗ;
    - chất lượng thấp 1.2 s → khoá `Silence`; nghiêng > 35° kéo 1.2 s → khoá `Silence`;
    - đã khoá vì rác rồi im lặng 2 s → `lock_why` vẫn là `Garbage`;
    - `in_flight = false` (ARMED trên đất), im lặng 5 s → không khoá;
    - chưa khởi tạo (`NotInit`), `in_flight = true` → không đặt khoá im lặng;
    - im lặng 0.5 s rồi rác ở d = 1.1 m → `Gate`, khoá `Garbage` sau `flow_lockout_n` mẫu (chuỗi bước nhảy bắt đầu lại sau khoảng trống ở d ≥ 0.8 m, §14e);
    - **hai ca lỗ cũ, nay phải khoá (§14e):** ở d = 0.3 m, im lặng 0.5 s rồi rác → mẫu đầu trả `Gap`, `lock_why = LowGap`, không mẫu rác nào được nhận; rác bật ở d = 0.1 m (đang bay, liền nhau) → mẫu đầu trả `Jump`, `lock_why = Jump`, rồi d tăng đều lên 1.1 m trong 1.3 s → vẫn khoá, v̂ không lệch. Mỗi ca có **biến thể tắt bộ phát hiện** (`flow_jump_max_rad_s` = 1e9, `flow_gap_min_d_m` = `flow_min_range_m`, chỉ trong test): rác được nhận, ở ca leo cao v̂ lệch ≈ 2.75 m/s và không khoá. Biến thể chứng tỏ test bắt đúng lỗ (R15 cũ);
    - rác +2.5 rad/s bắt đầu khi ARMED đứng yên trên đất, sau khi đã hiệu chuẩn (cal_t ≈ 22 s) và đã khởi tạo: sau ≤ 0.2 s thì `calibrated = false`, `valid = false`, kể cả sau khi cất cánh (cơ chế chặn rác trên đất, §4.2);
    - ctor ném `std::invalid_argument` khi `flow_silence_lock_s ≤ flow_timeout_s`, khi `flow_jump_max_rad_s ≤ 0`, khi `flow_gap_min_d_m < flow_min_range_m`;
  - **bộ phát hiện bước nhảy (§14e)**, nguồn là `FlowSample` dựng tay hoặc `FlowSim` thật, `in_flight = true` trừ khi ghi khác:
    - ngưỡng: không quay, hai mẫu liền nhau lệch đúng 5 count (1.05 rad/s) → nhận; 6 count (1.26 rad/s) → `Jump`. Lệch ở trục y cũng vậy (kiểm từng trục). Có quay: gyro ω̄ đổi 3 rad/s giữa hai mẫu, flow đổi đúng phần quay tương ứng → nhận (bù quay đúng);
    - sàn trên đất: ARMED đứng yên đã khởi tạo, `FlowSim` nhiễu 0.05, 10⁶ mẫu, 5 hạt giống → không `Jump`, \|Δu\| lớn nhất ≤ 0.63 rad/s;
    - **chuyển động thật cực trị không khoá:** quỹ đạo động học dựng tay → `FlowSim` (nhiễu, bias, sai tỉ lệ, trễ như sim) + gyro → `NavEstimator`, 50 hạt giống mỗi ca, không ca nào khoá: (a) E1 cất cánh từ d = 0.10 m, v_z = min(1.2, √(2·12.2·h)), V = 0.1 m/s, lắc ±10° ở 1 rad/s, lên 1.1 m; (b) E1 chạm đất ở 0.84 m/s, V = 0.1 m/s; (c) E2 ở d = 0.6 m và 1.1 m: tăng tốc từ 0 tới 2.3 m/s ở 30°, nghiêng đổi 2 rad/s, rồi phanh ngược 30°; (d) E3 ở d = 1.1 m: nghiêng 35°, 3.5 rad/s, yaw π rad/s, V = 3 m/s. Test in \|Δu\| lớn nhất mỗi ca để so với bảng B(d) §4.2;
    - **rác ở d nhỏ bị khoá:** E1 đang bay ở d = 0.10, 0.12, 0.15, 0.2 m, rác ±2.5 rad/s bật giữa hai mẫu liền nhau → `Jump` ở mẫu đầu, 50 hạt giống, không lần nào lọt;
    - **rác trên đất:** ARMED đã khởi tạo, rác bật → `Jump` ở mẫu đầu, sau đó `calibrated` rơi về false trong ≤ 0.3 s nếu vẫn đứng yên (hai cơ chế cùng chặn); rác bật 0.1 s trước khi `on_ground_still` thành false (cất cánh) → `Jump` ở mẫu đầu, `calibrated` **giữ true** (chỉ `Jump` chặn, lỗ 1 cũ); rác từ trước khi khởi tạo → không `Jump` (chưa khởi tạo), `NoCal`/`NotInit` như F18;
    - **khoảng trống:** d = 0.5 m, thiếu đúng 1 mẫu rồi flow sạch → `Gap`, `LowGap` (cái giá đã ghi); d = 1.1 m, thiếu 1 mẫu hoặc im lặng 0.5 s rồi flow sạch → nhận, không khoá (`flow_blip`); trên đất đứng yên ở hai đầu, im lặng 2 s rồi rác → `Jump`; ngay sau khi đáp (mẫu trước chưa yên), im lặng rồi flow sạch → chuỗi bắt đầu lại, không khoá;
    - **cổng NIS cố định trong chuỗi loại (F26):** `FlowSample` dựng tay, d = 0.2 m, v̂ = v thật, không nhiễu, rác +2.5 rad/s liền nhau, tắt Jump (`flow_jump_max_rad_s` = 1e9) → `last_nis()` của mẫu 1 đến mẫu 10 bằng nhau (26.8 ± 0.5), không mẫu nào được nhận, khoá `Garbage` ở mẫu 10. Cách cũ (cổng nới theo `P_v`) cho NIS mẫu 10 ≈ 14.3 và nhận rác, nên điều kiện "NIS bằng nhau, không nhận" bắt đúng lỗi F26. d = 1.1 m, 3 mẫu bị loại rồi im lặng 0.5 s rồi flow sạch → nhận lại (khoảng trống chốt lại `P_gate_ = P_v`), không khoá;
    - **rác ở d thấp ngoài E1, đo tỉ lệ lọt (F26):** quỹ đạo E2 dựng tay ở d cố định ∈ {0.15, 0.2, 0.25, 0.3, 0.35} m (bay ngang) → `FlowSim` (nhiễu 0.05, lượng tử, bias, sai tỉ lệ, trễ như sim) + gyro → `NavEstimator`. Bốn ca chuyển động: phanh 4.9 m/s² từ 2 m/s, yaw 0.3 rad/s; như trên với yaw π rad/s; bám 2.3 m/s, yaw 0.3; bám 2.3 m/s, yaw π. Accel đưa vào `predict` cộng sai số đi ngẫu nhiên đúng `nav_acc_psd` (0.3 m/s^1.5) để sai số v̂ khớp √P_v như script; không cộng thì sai số v̂ chỉ ≈ 0.007 m/s và ô tắt Jump ở d ≥ 0.2 m sẽ ra ≈ 0, không kiểm gì. Rác bước +2.5 rad/s trục x bật ở thời điểm ngẫu nhiên đều trong pha chuyển động. 2000 hạt giống cố định mỗi ô. Lần nào đã khoá (Jump oan) **trước** khi rác bật thì in riêng thành tỉ lệ khoá oan, và bỏ khỏi mẫu số. "Lọt" = trong các lần chưa khoá lúc rác bật, không khoá trong 0.19 s kể từ mẫu rác đầu; ngưỡng dưới đây tính trên 2000 lần, quy theo tỉ lệ khi mẫu số nhỏ hơn. Chạy hai lần: bật bộ phát hiện, và tắt (`flow_jump_max_rad_s` = 1e9). In tỉ lệ lọt mỗi ô. **Ngưỡng chấp nhận (từ `leak.py` của F26, không nới sau này):**
      - bật Jump: ô phanh + yaw π ở d = 0.15 m ≤ 4/2000 (script 0.02%); mọi ô khác ≤ 2/2000 (script 0/20000);
      - tắt Jump, mỗi ca chuyển động: d = 0.15 m ≥ 1000/2000 (script 64%; chứng tỏ test thấy lỗ); d = 0.2 m ≤ 580/2000 (script 26%, + 3σ); 0.25 m ≤ 148/2000 (5.8%); 0.3 m ≤ 33/2000 (0.97%); 0.35 m ≤ 7/2000 (0.11%). Script bi quan về sai số v̂ (cho √P_v), nên số thật phải thấp hơn; vượt cận trên là FAIL, vì khi đó mô hình F26 sai;
    - **rác sau khoảng trống ở d ≥ 0.8 m, đo tỉ lệ (vùng B, F26):** d ∈ {0.8, 0.9, 1.1} m, s ∈ {0.5, 0.99} s, bay ngang và đang hạ 1.2 m/s, `FlowSim` im lặng s rồi rác bước +2.5 rad/s, accel cộng sai số đi ngẫu nhiên `nav_acc_psd` như trên, 2000 hạt giống mỗi ô. In hai tỉ lệ: có nhận ≥ 1 mẫu rác, và không khoá trong 3 s. **Ngưỡng (từ `gap.py`, + 3σ, không nới), cho "có nhận ≥ 1 mẫu rác", ngang / đang hạ:** d = 0.8, s = 0.5: ≤ 8 / ≤ 31; d = 0.8, s = 0.99: ≤ 161 / ≤ 369, và ngang ≥ 95 (script 6.4%; chứng tỏ test thấy lỗ); d = 0.9, s = 0.5: ≤ 3 / ≤ 7; d = 0.9, s = 0.99: ≤ 54 / ≤ 139; d = 1.1, s = 0.5: ≤ 2 / ≤ 2; d = 1.1, s = 0.99: ≤ 7 / ≤ 16 (trên 2000);
    - **ngay sau khi đáp (giới hạn 5, F26):** chạm đất ở 0.5 m/s (mẫu trước chưa yên), im lặng 0.1 s, flow có lại kèm rác +2.5 rad/s, cất cánh lại sau 0.1 s, 200 hạt giống. In tỉ lệ không khoá trong 1 s. Không có ngưỡng: đây là lỗ đã ghi, chờ người dùng xác nhận (§15.10). Test giữ để thấy nếu hành vi đổi;
    - `lock_why` giữ lý do đầu: đã khoá `Silence` rồi bước nhảy → vẫn `Silence`; `reset()` xoá chuỗi (`jump_has_prev_ = false`): sau arm, mẫu đầu không bị so với mẫu của chuyến trước;
  - khởi tạo (F18): rác +2.5 rad/s từ lúc arm (đã hiệu chuẩn sạch trước đó) → không khởi tạo vì trung bình > `flow_init_rate_max`, `NotInit` sau khi `on_ground_still = false`; flow sạch trên đất, đã hiệu chuẩn, `armed = true` → khởi tạo v̂ = 0; không khởi tạo khi `armed = false` (DISARMED chỉ hiệu chuẩn) hoặc khi `on_ground_still = false`;
  - hết hạn đúng `flow_timeout_s` theo `FlowSample.t`, không theo lúc gọi;
  - **thời hạn xấu nhất (F12)**: mẫu nhận cuối có tem đúng bằng t_lỗi, `latency_s = 0`, vòng 5 ms → `valid` rơi ở chu kỳ đầu có `now > t_lỗi + 0.18`, tức ≤ t_lỗi + 0.185 s; cùng ca đó trong `test_flight_loop` thì `mode = Angle` ≤ t_lỗi + 0.2 s;
  - trôi 0.05 m/s trong 30 s → sai số vị trí ≤ 0.1 m;
  - **hiệu chuẩn bias (F23)**, nguồn là `FlowSim` thật (bias 0.003 rad/s hằng):
    - nhiễu 0, đứng yên trên đất 20 s → `calibrated = true`, `|flow_bias − 0.003| ≤ flow_count_rad/flow_cal_s` (≈ 1.1e-4) mỗi trục. Rồi "bay" ở d = 1.1 m, v thật = 0, 30 s: `hypot(p̂)` ≤ 0.01 m (nếu không trừ thì là 1.1 × 0.003 × 30 × √2 ≈ 0.14 m). Số đầu chứng tỏ bias được ước lượng, số sau chứng tỏ nó được trừ;
    - nhiễu 0.05 rad/s, 50 hạt giống: độ lệch chuẩn của `flow_bias` nằm trong 0.05/√2000 ±30%;
    - gyro mất yên giữa chừng (|rates| > `gyro_still_rad_s`) → cửa sổ xoá, chỉ `calibrated` sau 20 s yên **liên tục** kể từ lần mất yên;
    - **F24**: `on_ground_still = false` trong 2 s đầu (gyro chưa hiệu chuẩn) rồi `true`: mẫu 2 s đầu không vào cửa sổ, `calibrated` lên ở 22 s chứ không ở 20 s;
    - `reset()` (arm) không xoá `calibrated` và `flow_bias`;
    - rác +2.5 rad/s từ đầu → `calibrated = false`, mẫu trên đất trả `NoCal`, sau cất cánh trả `NotInit`, `valid = false` suốt;
    - cất cánh (`on_ground_still = false`) trước khi đủ 20 s → `calibrated = false`, `NotInit`, `valid = false`;
    - không có `Truth` trong test: chỉ `FlowSample`, gyro, độ cao (RB2).
- `test_position_controller`:
  - sai số 100 m → nghiêng ≤ 30°;
  - Brake → Hold chốt đúng chỗ;
  - reset bumpless: chu kỳ đầu lệch góc vào ≤ 5°, sau 5 s lệch vị trí ≤ 0.1 m;
  - gạt hết cần → v_sp = 2.0.
- `test_flight_state_machine` (thêm):
  - sườn R1 chỉ ở FLYING;
  - từ chối khi `!nav_valid`;
  - `FlowLost` và `FlowLocked`;
  - rời FLYING → Angle, gồm LANDING → FLYING vẫn Angle;
  - KILL thắng;
  - giữ R1 không đổi hai lần;
  - **F22**: `nav_valid` rơi và sườn R1 ở **cùng một chu kỳ** (đang PosHold) → chỉ `FlowLost`, lý do "mất optical flow", không có `RefusedNoFlow`; chu kỳ sau R1 vẫn giữ → không có sự kiện nào (vì `btn_prev_` đã cập nhật); cùng ca với `nav_locked` → `FlowLocked`;
  - **F23**: R1 khi `nav_calibrated = false` → `RefusedNoFlow`, lý do "chưa hiệu chuẩn optical flow".
  - **F25**: R1 khi `nav_locked`, `nav_lock_why = Silence` → `RefusedNoFlow`, lý do "bị khoá vì mất quá 1 s khi bay"; `Garbage` → lý do "optical flow sai, bị khoá tới lần arm sau"; PosHold và `nav_locked` với `Garbage` → `FlowLocked`, lý do "optical flow sai (bị khoá)".
  - **§14e**: R1 khi `nav_locked` với `Jump` → lý do "optical flow nhảy bất thường, bị khoá tới lần arm sau"; với `LowGap` → "mất optical flow khi bay thấp, bị khoá tới lần arm sau"; PosHold và `nav_locked` với `Jump` → `FlowLocked`, lý do "optical flow nhảy bất thường (bị khoá)"; với `LowGap` → `FlowLocked`, "mất optical flow khi bay thấp (bị khoá)"; `nav_calibrated = false` cùng `Jump` → lý do "chưa hiệu chuẩn" (thứ tự luật 3).
- `test_setpoint_blender` (F13, F20): bước 15° khi đang gạt cần → mọi cửa sổ 0.1 s ≤ 3.5°, tới đích, tắt không nhảy; `quiet = true` → suốt 1 s trong 3.5° quanh sp0, rồi đi tiếp ≤ 30°/s; chạm cần trong dải yên → bỏ dải yên; **`quiet = false` (lui vì lỗi) từ 26.5° về đích 0 → chu kỳ đầu đã giảm 0.15°, giảm đều 30°/s, tới 0 trong 0.883 s + 1 chu kỳ, không có đoạn giữ 1 s; từ 26.5° về đích −30° (cần ngược hết) → tới đích trong 1.883 s + 1 chu kỳ**; đầu ra luôn ≤ 30° (AT2) với đích ngẫu nhiên trong nón; `limited` đúng.
- `test_motor_rpm`: STOP ở t ≤ 0 và NaN, min RPM, √t, kẹp ở t > 1.
- `test_safety_gate` (thêm): `rpm()` = `thrust_to_rpm(thrust())`, `all_off().rpm() = 0`, KILL/DISARMED cho rpm = 0.
- `test_sim_models`:
  - `FlowSim` lượng tử hoá mang phần dư (tổng không trôi);
  - dấu (bay tới → flow.x < 0);
  - trễ đúng `latency_s`;
  - 4 loại `FlowFault`.
- `test_flight_loop` (sửa): hàm tạo có `FlowSource`; PosHold → Angle khi `ScriptedFlow` im lặng; **F20**: đang PosHold Brake với góc đặt ≈ 26.5°, `ScriptedFlow` im lặng → `mode = Angle` ≤ 0.2 s, `blender_.start` nhận `quiet = false`, góc đặt giảm ngay từ chu kỳ đổi (không có dải yên 1 s), tới 0 trong ≤ 0.9 s; cùng tư thế nhưng bấm R1 với cần ở giữa → có dải yên (`quiet = true`); **F23**: `ScriptedFlow` có bias, đứng yên DISARMED 20 s rồi arm → `nav.calibrated = true`; arm sau 5 s yên → R1 bị từ chối; **F24**: `ScriptedImu` có bias gyro 0.005 rad/s, `ScriptedFlow` có bias 0.003 rad/s, đứng yên DISARMED: không mẫu flow nào vào cửa sổ trước `gyro_cal_.ready()` (2 s), `nav.calibrated` lên ở ≈ 22 s (không phải 20 s), và `|flow_bias − 0.003| ≤ 2e-4` rad/s (không mang bias gyro); bump drone ở 10 s (gyro > 0.1 rad/s) → `ready()` rơi, cửa sổ xoá, `calibrated` chỉ lên sau 2 + 20 s yên kể từ đó; **F25**: đang FLYING, `ScriptedFlow` im lặng 1.2 s → `nav.locked = true`, `lock_why = Silence`, stderr có dòng khoá; cùng ca ở ARMED trên đất → không khoá; `nav_est_.predict` nhận `in_flight` đúng ở FLYING và LANDING; **§14e**: ARMED đã khởi tạo, `ScriptedFlow` bước +2.5 rad/s → `nav.locked`, `lock_why = Jump`, stderr "khoá optical flow: bước nhảy"; FLYING ở h = 0.3 m, `ScriptedFlow` im lặng 0.05 s → `lock_why = LowGap` ở mẫu đầu sau đó.
- `test_config` (thêm): mọi tên mới trong `double_fields()` / `int_fields()` đọc được, gồm `flow_cal_s`, `flow_bias_max_rad_s` (F23), `flow_silence_lock_s` (F25), `flow_jump_max_rad_s`, `flow_gap_min_d_m` (§14e); `kGyroHist` là `constexpr` trong `params.hpp` (K1).
- `test_poshold_closed_loop` (G10): NavEstimator + PositionController + chất điểm có lực cản (§4.5) + hệ bậc 1 cho góc (0.22 s) và ESC (30 ms), flow lấy từ `FlowSim` thật (bias 0.003 rad/s, nhiễu 0.05). Có pha đứng yên 20 s để hiệu chuẩn rồi mới cất cánh. Chạy dạng thu gọn của TC5–TC7, AT2, AT3; mọi ca và mọi hạt giống phải có `nav.lock_why` ∉ {Jump, LowGap} (không khoá oan khi cất cánh, phanh, bám 2 m/s, §14e); TC5 chạy 20 hạt giống, in phân vị 95% của `max hypot` để so với 0.26 m ở §7.2. Đây là cổng chỉnh tham số trước khi mở Gazebo.
- `bench_core` (RB3): chạy riêng phần thêm vào lõi 10⁶ lần, in ns/chu kỳ trung vị và p99.9. PASS trên PC nếu p99.9 ≤ 20 µs.
- Lint (ctest):
  - `lint_core_pure`: `grep -rE '#include.*gz/' src/core` rỗng, và `grep -n 'Truth\|truth' src/core/*.cpp` rỗng (RB1, RB2);
  - `lint_param_sources` (F9);
  - `lint_no_sqrt_in_hal`: `grep -n 'sqrt' src/hal/gz/gz_world.cpp` rỗng (RB5).
- `sim/tools/check_model.py` (thêm, cần Gazebo không giao diện, không đụng phần cứng). **Chỉ chạy trên một server Gazebo riêng** do chính nó mở, không bao giờ cùng lúc với `main_sim` hay trên phần cứng: nó gửi `Actuators` thẳng vào mô hình, không qua bộ điều khiển hay `SafetyGate`, nên chỉ là công cụ kiểm mô hình (K2, AT1). Hợp đồng cho `sim/check.sh`: trước khi gọi, kiểm không có `main_sim` hay server Gazebo nào khác đang chạy; có thì dừng và báo. Các kiểm:
  - phép thử ngược M1 (§2.4);
  - kiểm dấu M2: yaw 90°, đẩy +x world → `true_vx > 0`, `|true_vy| < 0.1·true_vx`;
  - JointStatePublisher: lệnh 500 rad/s ổn định → `rpm_true` = 500·60/2π ±2%;
  - các kiểm khớp ở §2.7.

---

## 9. Bảng truy vết

| ID | Khối / hàm | Trạng thái / chế độ | Test | Kịch bản Gazebo |
|---|---|---|---|---|
| TC1 | `PilotMapper` (Mode 2 giữ nguyên), FSM, khởi động ở Angle | mọi trạng thái | `test_pilot_mapper`, `test_flight_state_machine` | 13 kịch bản cũ, `mode_switch`; người dùng bay tay |
| TC2 | `params.yaml`, `gen_model.py`, `check_model.py`, `check_param_sources.py`, `hover_thrust_guess` | — | `lint_param_sources`, `sim/check.sh` | `hover` (ga hover 0.35–0.65) |
| TC3 | `esc.tau_s` → `MulticopterMotorModel`, `SafeCommand::rpm()`, `JointStatePublisher` → `Truth.rpm_true`, `wait_sample` (F10) | ARMED, KILL | `test_motor_rpm`, `check_model.py` (đọc khớp) | `esc_step` (§7.1) |
| TC4 | plugin `drone::BodyDrag`, lực cản rotor, `Truth.vel = R(q)·twist` | FLYING / Angle | `check_model.py` (thử ngược M1, dấu M2) | `drag_tilt` (§7.5) |
| TC5 | `NavEstimator` (`predict`, `correct`, `estimate`), `FlowBiasCalibrator` (hiệu chuẩn bias trên đất, F23; chỉ sau `gyro_cal_.ready()`, F24), `PositionController` (Hold), `FlowSim` (bias hằng) | DISARMED/ARMED đứng yên (hiệu chuẩn) → FLYING / PosHold / Hold | `test_nav_estimator` (bias được ước lượng và trừ; F24: mẫu trước khi gyro sẵn sàng bị bỏ), `test_flight_loop` (F24: bias gyro không vào bias flow), `test_poshold_closed_loop` (20 hạt giống) | `pos_hold` (§7.2: điều kiện trước \|v_true(t_sw)\| ≤ 0.1 m/s, `nav_cal = 1`; 3 hạt giống ở phần 5) |
| TC6 | `PositionController` Move → Brake → Hold | FLYING / PosHold | `test_position_controller`, `test_poshold_closed_loop` | `pos_stop` |
| TC7 | `PositionController` (Move), `vel_max_xy`, `limit_tilt` | FLYING / PosHold / Move | `test_position_controller` | `vel_track` |
| TC8 | toàn bộ; CSV 13 cột; cột log thêm vào cuối | — | `ctest` (mọi unit test, lint) | 13 kịch bản cũ với ngưỡng cũ |
| TC9 | FSM (sườn R1, `mode_event`), `PositionController::reset` (bumpless) + `freeze_i`, `SetpointBlender` (dải yên 3.5° / 1 s chỉ khi bấm R1, giới hạn 30°/s tới khi bám kịp) | FLYING Angle ↔ PosHold (cần ở giữa và cần đang gạt) | `test_setpoint_blender`, `test_flight_state_machine`, `test_position_controller` (bumpless), `test_poshold_closed_loop` (đổi chế độ khi trôi 1 m/s) | `mode_switch` (§7.3: điều kiện 1 ở 28/32/36/39 s, điều kiện 2 ở cả 6 lần); `flow_loss_brake` (lui vì lỗi không có dải yên, F20) |
| RB1 | lõi: `nav_estimator`, `position_controller`, `motor_rpm`; sim: `sim_models.*` ở `src/hal/gz/` (thư viện `drone_sim_models`, không gz), plugin ở `sim/plugins/` | — | `lint_core_pure`; build `drone_core` + `drone_sim_models` + `unit_tests` (gồm `test_sim_models`) với `DRONE_WITH_GZ=OFF` | — |
| RB2 | `FlightLoop` chỉ nhận `ImuSource`, `RangeSource`, `FlowSource`, `PilotInput`. `Truth` chỉ vào `Logger`. Hiệu chuẩn bias flow (F23) chỉ dùng `FlowSample`, gyro, độ cao ước lượng và trạng thái FSM, không dùng v thật | DISARMED/ARMED (hiệu chuẩn) | `lint_core_pure`; `test_flight_loop`, `test_nav_estimator` (hiệu chuẩn) chỉ dùng fake | mọi kịch bản PosHold (flow có nhiễu và bias) |
| RB3 | `NavEstimator`, `PositionController`, FSM, `thrust_to_rpm` | 200 Hz | `bench_core` (§10) | — |
| RB4 | `params.hpp` (khối sim-v2, gồm `flow_silence_lock_s` và `constexpr kGyroHist`, K1), `params.yaml`, `hal.conf` sinh ra | — | `test_config`, `lint_param_sources`, `check_model.py` (kiểm khớp) | — |
| RB5 | `thrust_to_rpm`, `SafetyGate::apply` → `SafeCommand::rpm()`, `GzWorld::write` chỉ đọc `rpm()` | — | `test_motor_rpm`, `test_safety_gate`, `lint_no_sqrt_in_hal` | `esc_step` (kiểm `rpm_cmd`) |
| RB6 | `params.yaml`: `components.battery` 0.19 kg, `rotor.diameter_m` 0.254 | — | `check_model.py` in tổng 1.358 ±0.01 kg | `hover` |
| AT1 | FSM luật 1, `SafetyGate`, `rpm = 0` (STOP) | mọi trạng thái | `test_flight_state_machine`, `test_safety_gate` | `kill` (sửa), `kill_poshold`, `esc_step` |
| AT2 | `acc_max_xy`, `limit_tilt` × 2 (PositionController, FlightLoop) | PosHold, Angle | `test_position_controller` (100 m) | `vel_track`; mọi kịch bản mới: `max hypot(roll_sp_cmd, pitch_sp_cmd) ≤ 30°` |
| AT3 | `NavEstimator` (`last_fix_t_` theo tem, `flow_timeout_s` 0.18 s, NIS, `flow_min_updates`, khoá vì rác, khoá vì im lặng > `flow_silence_lock_s` khi bay (F25), bộ phát hiện bước nhảy rad/s và luật khoảng trống khi bay thấp (§14e), khởi tạo trên đất, hiệu chuẩn với kẹp `flow_bias_max_rad_s`), FSM luật 2 thắng luật 3 (F22), `SetpointBlender` không dải yên khi lui vì lỗi (F20) | PosHold → Angle | `test_nav_estimator` (gồm thời hạn xấu nhất, rác từ đầu, khoá im lặng và ca im lặng 5 s rồi rác, F25; ngưỡng bước nhảy, chuyển động thật cực trị không khoá, rác ở d nhỏ, khoảng trống, §14e; cổng NIS cố định trong chuỗi loại và tỉ lệ lọt E2 ở d = 0.15–0.35 m bật/tắt Jump, F26), `test_flight_state_machine` (lỗi và R1 cùng chu kỳ; lý do khoá), `test_setpoint_blender` (`quiet = false`), `test_flight_loop` (mất flow lúc Brake; khoá im lặng chỉ khi bay) | `flow_loss`, `flow_loss_brake`, `flow_garbage`, `flow_garbage_from_arm`, `flow_lowq`, `flow_silence_garbage`, `flow_blip`, `flow_garbage_low`, `flow_gap_garbage_low`, `flow_garbage_liftoff` (§7.4: ≤ 0.2 s); kiểm "không khoá oan" ở mọi kịch bản mới (§8) |
| AT4 | luật FSM cũ giữ nguyên, rời FLYING → Angle | — | `test_flight_state_machine` | `imu_loss`, `link_loss`, `range_loss`, `ceiling`, `motor_fail`, `link_loss_poshold` |

---

## 10. Chi phí CPU (RB3, Pi 4 Cortex-A72 1.5 GHz)

| Phần | Tần số | Phép tính mỗi lần | Ước lượng trên Pi 4 |
|---|---|---|---|
| `NavEstimator::predict`: xoay f (khoảng 30 flop), 2 trục × 6 flop, P_v, đẩy gyro vào vòng, 1 so sánh khoá im lặng (F25) | 200 Hz | khoảng 50 flop | 0.1 µs |
| `NavEstimator::correct`: dựng R, trung bình gyro theo cửa sổ (≤ 32 mẫu), xoay, σ_m², NIS, 2 trục; bước nhảy (§14e): 2 hiệu, 4 so sánh | 100 Hz | khoảng 160 flop | 0.3 µs |
| `PositionController::update`: 2 × sin/cos(ψ), 2 × atan, 1 × cos, 3 × hypot/sqrt | 200 Hz | khoảng 10 hàm libm + 60 flop | 0.6–1 µs |
| FSM chế độ, `limit_tilt`, slew, `thrust_to_rpm` (4 × sqrt) | 200 Hz | khoảng 30 flop | 0.1 µs |
| `FlowBiasCalibrator::add` (2 cộng, 1 so sánh, 1 chia khi đủ 20 s), trừ bias | 100 Hz | khoảng 10 flop | < 0.05 µs |
| **Tổng phần thêm vào lõi** | | | **khoảng 1–2 µs, chừng 1% ngân sách 0.2 ms** |

Không cấp phát động, không khoá, không chặn. Lịch sử gyro là mảng cố định. Bằng chứng: `bench_core` (§8.2). Đo trên Pi chỉ làm khi người dùng cho phép (ngoài phạm vi goal này).

---

## 11. Rủi ro

| # | Loại | Rủi ro | Cách giảm |
|---|---|---|---|
| R1 | thời gian / build | Plugin `BodyDrag` không build hoặc không nạp được với gz vendor của ROS (tên target, ABI, `GZ_SIM_SYSTEM_PLUGIN_PATH`) | Tên target đã kiểm ở `/opt` (§2.4). Đây là **bước đầu** của kế hoạch: build, nạp, thử ngược M1. Không có đường lui wrench (M1). Nếu thất bại thì dừng và báo |
| R2 | đồng bộ | Odometry, joint_state, IMU đi các topic khác nhau, không đảm bảo thứ tự. Lệnh motor (topic) và lệnh bước (service) cũng vậy | Hợp đồng chờ tem ở §2.6. `truth_lag` có trong log và bộ chấm FAIL nếu > 0. `cmd_settle_us` giữ nguyên, bảo đảm lệnh motor tới plugin trước bước kế tiếp. TC3 chấm t₆₃ trực tiếp nên trễ thuần **tính vào** t₆₃: ngân sách ≈ 1 ms (1 bước plugin) trong dải cho phép ±6 ms (20% của 30 ms). Hồi quy `ln(1 − y)` chỉ để chẩn đoán (F15, F21) |
| R3 | đúng đắn | Topic hoặc trường của `JointStatePublisher` khác giả định (topic mặc định, `axis1.velocity`) | `check_model.py` đọc 500 rad/s ±2% ở bước 1. Topic kiểm bằng `gz topic -l` |
| R4 | an toàn / ổn định | Trễ ESC 30 ms làm mất khoảng 35–40° pha ở tần số cắt vòng tốc độ quay. 13 kịch bản cũ có thể vọt quá ngưỡng | TC8 cho phép chỉnh tham số: giảm `rate_rp_kp`/`att_kp`, chạy `step_roll`/`step_pitch` trước. **Không** hạ `esc.tau_s` để cho vừa (đó là chỉnh vật lý) |
| R5 | chính xác | **TC5 sát ngưỡng.** Không hiệu chuẩn thì bias 0.003 rad/s ở cả 2 trục cho 0.14 m (hypot), tổng ≈ 0.31 m > 0.3 m. Có hiệu chuẩn 20 s (F23): tổng tất định 0.14 m (phanh 0.075, bám Hold 0.05, lượng tử 0.005, bù quay 0.01) cộng phần ngẫu nhiên σ = 0.048 m mỗi trục (nhiễu khi bay 0.030, bias còn sót 0.037), ra **RMS 0.21 m, phân vị 95% 0.26 m, 99% 0.28 m**. Biên ở 95% chỉ 0.04 m. Khoảng 5% số lần chạy có thể FAIL, nên xác suất cả 3 hạt giống ở phần 5 cùng PASS chỉ khoảng 0.95³ ≈ 86% dù ngân sách đúng (≈ 14% cổng phần 5 trượt vì ngẫu nhiên) | Ngân sách §7.2. Điều kiện trước \|v_true(t_sw)\| ≤ 0.1 m/s và `nav_cal = 1`. `test_poshold_closed_loop` chạy 20 hạt giống trước Gazebo. Phần 5 chạy 3 hạt giống `pos_hold`: đây là bằng chứng yếu cho mức 95% (3 lần PASS chỉ loại được tỉ lệ FAIL rất lớn), nên ghi rõ trong báo cáo. Nếu FAIL vì bias còn sót thì được tăng `flow_cal_s` (đổi tham số thiết kế, không đổi vật lý). **Không** hạ `flow.bias_rad_s` hay `flow.noise_rad_s`. Nếu vẫn FAIL thì báo người dùng |
| R6 | thời gian | Kịch bản dài hơn (30–60 s), 16 kịch bản mới có thêm 20 s mở đầu hiệu chuẩn (F23; gồm `flow_silence_garbage`, `flow_blip` của F25 và `flow_garbage_low`, `flow_gap_garbage_low`, `flow_garbage_liftoff` của §14e), joint_state 1 kHz, phòng 300 m: `run_scenarios` chậm khoảng 3 lần | Chấp nhận (ưu tiên cuối là tốc độ mô phỏng) |
| R7 | mất dữ liệu | Ring buffer của Logger: thêm 53 cột, bản ghi dài gấp đôi | Bộ chấm FAIL nếu bỏ > 0 bản ghi. Tăng `kCapacity` nếu cần |
| R8 | đúng đắn | Yaw trôi làm hệ L xoay. Sai tư thế thành bias gia tốc | Ước lượng b̂. Sim không có từ trường, nên yaw chỉ trôi do bias gyro còn lại |
| R9 | sẵn sàng | Hai khoá giữ tới lần arm sau. (a) Khoá vì rác: một lần nhiễu thật (bay qua mép bàn, đổi mặt sàn) có thể khoá giữ vị trí cả chuyến bay. (b) **Khoá vì im lặng (F25)**: khi bay, mọi lần không nhận mẫu nào quá 1 s đều khoá, gồm im lặng, chất lượng thấp (sàn trơn, tối), ngoài tầm, nghiêng > 35°, mất độ cao. (c) **Khoá vì bước nhảy (§14e)**: khoá oan khi chuyển động thật vượt cận ở bảng §4.2: PosHold nhanh dưới h ≈ 0.5 m, Giữ góc mạnh (35°, 3.5 rad/s, yaw π rad/s, 3 m/s) dưới h ≈ 1 m, cất cánh nghiêng hay trượt ngang khi còn chạm đất, chạm đất trượt hoặc nảy. Một nhiễu đơn lẻ > 6σ cũng khoá (≈ 2e-4 lần mỗi chuyến 10 phút với nhiễu sim). Trên drone thật thêm lệch thời gian gyro–flow (U6). Khoá lúc chạm đất còn giữ khi cất cánh lại không disarm (reset chỉ ở DISARMED → ARMED). (d) **Khoá vì khoảng trống khi bay thấp (§14e)**: ở d < 0.8 m (h ≲ 0.7 m), mất **một** khung flow là khoá. **Cái giá:** các khoá này đều phải hạ cánh, disarm và arm lại mới giữ vị trí được nữa; Giữ góc vẫn bay bình thường | Chọn có ý thức (an toàn > giữ vị trí), người dùng chốt cho F25 và chọn bộ phát hiện bước nhảy (§14e). `flow_lockout_n`, `flow_silence_lock_s`, `flow_jump_max_rad_s`, `flow_gap_min_d_m` là tham số. Kịch bản chấm "không khoá oan" ở mọi kịch bản mới (§8). Lý do khoá ghi rõ (stderr, cột `nav_lock_why`, lời từ chối R1). Người dùng duyệt (§15) |
| R10 | đúng đắn | Hệ của `twist.angular` (giả định thân FLU như `twist.linear`, M2 chỉ đo phần linear) | `check_model.py` kiểm dấu: quay yaw dương → `true_wz` khớp đạo hàm `true_yaw` |
| R12 | an toàn | Rác flow hằng số có từ lúc hiệu chuẩn: ≤ `flow_bias_max_rad_s` (0.02 rad/s) thì bị coi là bias và bị trừ (vô hại khi nó còn hằng); lớn hơn thì hiệu chuẩn từ chối, R1 bị từ chối cả chuyến bay. Nếu rác nhỏ đó tắt khi đang bay thì là một bước nhảy ≤ 0.02·d m/s (≈ 0.02 m/s ở 1 m), PosHold trôi chậm. Trên drone thật: nếu drone bị xách tay đi mà không quay (gyro yên) thì flow tịnh tiến bị học thành bias; kẹp 0.02 rad/s chặn phần lớn trường hợp này | Giới hạn vốn có khi chỉ có một cảm biến vận tốc. Bước nhảy lớn bị NIS bắt. Phi công bấm R1 về Angle. Ghi cho bước làm drone thật (có thể thêm điều kiện độ cao ≈ 0 khi hiệu chuẩn) |
| R11 | an toàn | Luật chế độ ghi `reason_` cùng chu kỳ với luật trạng thái | Luật chế độ chạy sau và không ghi đè khi trạng thái vừa đổi (§2.11) |
| R13 | an toàn | Lui vì lỗi flow (F20) giữ slew 30°/s nên góc đặt không về ngay. Mất flow lúc Brake mạnh (26.5°), cần ở giữa: góc đặt về 0 trong ≈ 0.88 s, drone còn phanh thêm khoảng g·tan(θ) trung bình × 0.88 s ≈ 2 m/s, nên có thể bay ngược ≈ 0.5 m/s khi phanh từ 1.5 m/s. Phi công giữ hết cần ngược chiều: 56.5° mất ≈ 1.9 s | Chọn có ý thức: không có bước 26.5° trong một chu kỳ, không lật (luôn trong nón 30°), phi công lái được ngay (góc đặt bám cần ở 30°/s). Không có dải yên 1 s. `flow_loss_brake` đo thời gian và in tốc độ ngược. Chưa có kịch bản Gazebo phi công gạt ngược hết cần ngay lúc lui lỗi khi phanh (K3): ca này chỉ có unit test `test_setpoint_blender`; ghi là **việc của phần 5** (kiểm độc lập chạy thêm một lần, đo thời gian tới góc đòi và tốc độ lùi, không chấm ngưỡng). Nếu người dùng muốn trả góc ngay khi lỗi (bỏ slew) thì chỉ đổi một nhánh trong `FlightLoop` (§15) |
| R14 | sẵn sàng | Phải đứng yên trên đất 20 s mới giữ vị trí được (F23). Cất cánh sớm hơn thì R1 bị từ chối cả chuyến bay | Lý do từ chối ghi rõ trong log. Giữ góc không bị ảnh hưởng. `flow_cal_s` là tham số; người dùng duyệt (§15) |
| R15 | an toàn | **Rác flow ở độ cao thấp (F25, lỗ AT3).** Vòng 5 trước §14e: cổng NIS (m/s) mù với rác +2.5 rad/s ở d nhỏ: (1) rác ≈ 0.15 s cuối trước cất cánh; (2) bay ở d < 0.15 m, không im lặng; (3) mất flow s < 1 s rồi rác khi d < 0.26–0.54 m. **Đã bịt bằng §14e** (người dùng chọn): (1) bộ phát hiện bước nhảy chạy cả ARMED trên đất; (2) bộ phát hiện bắt ở mọi d ≥ 0.10 m khi chuyển động trong E1; (3) luật khoảng trống khoá `LowGap` khi d < 0.8 m. **Còn lại, không chứng minh được:** rác tăng dần chậm hơn ≈ 0.36 rad/s mỗi mẫu (khi bay không cơ chế nào bắt; FlowSim chỉ sinh rác bước nên kịch bản không thử); bước nhỏ hơn ≈ J + B; **chuyển động ngoài E1 ở d < 0.45 m (bay ngang) / d < 0.55 m (đang hạ ≥ 0.84 m/s)** (F26 sửa từ d < 0.2 m: cổng NIS dự phòng lọt 93%, 64%, 26%, 5.8%, 0.97%, 0.11%, 0.015% ở d = 0.10, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4 m nếu Jump lỡ; E2 thực tế chỉ lọt ở d ≤ 0.15 m có yaw lớn, 26% ở d = 0.10) hoặc chạm đất trượt/nảy đúng lúc rác bật (mục này **người dùng đã chấp nhận rủi ro ngày 2026-11-26** (vùng hiếm: rất sát đất + cơ động mạnh)); ngay sau khi đáp, mất flow rồi rác và cất cánh lại trong < 0.15 s (đề xuất xếp cùng, **chờ xác nhận**); **khoảng trống 0.3 ≤ s < 1 s rồi rác ở 0.8 ≤ d < 2 m** (F26: ở d = 0.8 m, s = 0.99 s không khoá trong 3 s 6.4% ngang / 0.55% đang hạ, nhận rác tạm thời tới 16% khi hạ; mode đã về Angle, nguy cơ là R1 sau được nhận với v̂ sai) — **chưa chấp nhận**, §15.10; phần cứng thật ở h = 2–5 cm (lệch thời gian gyro–flow, U6) và nếu `count_rad` = 0.021 (U1). Rác nào đã lọt thì hậu quả như cũ: leo cao làm vận tốc giả lớn dần, PosHold bay đi | §4.2 bảng "ai bắt rác ở đâu". Unit test lỗ cũ đổi thành "phải khoá", kèm biến thể tắt bộ phát hiện (§8.2). Cổng NIS cố định `P_gate_` trong chuỗi loại (F26); unit test F26 đo tỉ lệ lọt E2 ở d = 0.15–0.35 m, bật/tắt Jump, ngưỡng cố định (§8.2). Kịch bản `flow_garbage_low`, `flow_gap_garbage_low`, `flow_garbage_liftoff`. `check_model.py` kiểm sàn < J < 2.5 − sàn. Ramp và phần cứng thật: R1 của phi công về Angle, nón 30° (AT2); đo PMW3901 thật (U4, U6) |

---

## 12. Còn chưa biết (chỉ đổi số, không đổi kiến trúc)

| # | Cái gì | Ảnh hưởng | Cách đo |
|---|---|---|---|
| U1 | `flow.count_rad`: 0.0021 hay 0.021 rad/count | TC5–TC7, σ_m; sàn lượng tử của bộ phát hiện bước nhảy (0.021 thì không dùng được, §4.2) | Mở mã firmware Bitcraze (`thetapix`) hoặc datasheet. Sau này dịch tay một quãng đã biết |
| U2 | `esc.tau_s` thật, `motor_rpm_min` | TC3, R4 | Motor Profiler hoặc bàn thử (bước 6e, người dùng làm) |
| U3 | `T_max`, `rpm_max` thật của 2212/920 KV + 1045 ở 3S | TC2 | Bàn đo lực đẩy |
| U4 | CdA thân, nhiễu, bias (và bias có trôi theo thời gian, nhiệt độ hay không), quality, trễ của PMW3901 thật | TC4, TC5. Bias trôi thì cộng `d·ḃ·(T_cal/2 + T)` vào ngân sách §7.2 | Sau khi có phần cứng: để yên trên đất vài phút, ghi flow |
| U5 | Số nút R1 thật | TC9, bay tay | Người dùng bay thử, sửa `config/flight.conf` |
| U6 | Lệch thời gian khung PMW3901 so với IMU (δ, giả định ≤ 2.5 ms), ω̇ lớn nhất thật (giả định 150 rad/s²), kiểu hỏng thật của PMW3901 (bước hay trôi dần) | Sàn và biên của bộ phát hiện bước nhảy (§4.2): cột "thật" | Ghi flow, gyro cùng tem khi lắc drone trên tay và khi bay; đo \|Δu\| lúc đứng yên và lúc cất cánh |

---

## 13. File dự kiến thêm / sửa (cho phần 3)

**Mới:**
- `sim/plugins/CMakeLists.txt`, `sim/plugins/body_drag/BodyDrag.cc`
- `src/core/nav_estimator.{hpp,cpp}`, `src/core/position_controller.{hpp,cpp}`, `src/core/setpoint_blender.{hpp,cpp}`, `src/core/motor_rpm.{hpp,cpp}`
- `src/hal/gz/sim_models.{hpp,cpp}` (`FlowSim`, `FlowSimOptions`, `FlowFault`)
- `src/hal/fake/null_flow.hpp`
- `tests/unit/test_nav_estimator.cpp`, `test_position_controller.cpp`, `test_setpoint_blender.cpp`, `test_motor_rpm.cpp`, `test_sim_models.cpp`, `test_poshold_closed_loop.cpp`, `bench_core.cpp`
- `tests/lint/check_param_sources.py`, `tests/lint/core_is_pure.sh`
- `tests/sim/scenarios/`: `esc_step`, `drag_tilt`, `pos_hold`, `pos_stop`, `vel_track`, `mode_switch`, `flow_loss`, `flow_garbage`, `flow_garbage_from_arm`, `flow_lowq`, `flow_loss_brake`, `flow_silence_garbage`, `flow_blip`, `flow_garbage_low`, `flow_gap_garbage_low`, `flow_garbage_liftoff`, `kill_poshold`, `link_loss_poshold` (18 CSV)
- `sim/models/quad_x450/hal.conf` (sinh ra, không sửa tay)

**Sửa:**
- `CMakeLists.txt`:
  - `add_subdirectory(sim/plugins)` giữa dòng 11 và dòng 15;
  - thêm 4 file nguồn vào `drone_core`;
  - thư viện tĩnh mới `drone_sim_models` (`src/hal/gz/sim_models.cpp`, link `drone_core`, không gz, cờ đầy đủ, **luôn build**, đặt ngoài `if(DRONE_WITH_GZ)`); `drone_gz` và `unit_tests` link vào (F16);
  - thêm test mới, `bench_core`, các test lint;
  - `drone_gz` link thêm `gz-msgs10` (đã có) để có `gz.msgs.Model`.
- `src/core/math.hpp`, `types.hpp`, `params.hpp` (khối sim-v2, `double_fields`/`int_fields`, `constexpr kGyroHist`), `safety_gate.{hpp,cpp}`, `pilot_mapper.cpp`, `flight_state_machine.{hpp,cpp}`, `flight_loop.{hpp,cpp}`
- `src/hal/interfaces.hpp`; `src/hal/gz/gz_world.{hpp,cpp}`:
  - bỏ `omega_max`;
  - thêm joint_state, `Truth.vel`, đồng bộ, `FlowSim`, `poll_flow`, `set_flow_fault`.
- `src/hal/fake/scripted_pilot.{hpp,cpp}` (13 cột, R1)
- `src/app/main_sim.cpp` (đọc `hal.conf`, `set_flow_fault`, `FlightLoop` có `FlowSource`), `main_pi.cpp` (`NullFlow`), `logger.{hpp,cpp}` (cột mới)
- `sim/models/quad_x450/params.yaml`:
  - 3S, 1045, `esc.tau_s`, `body_drag.*`, `flow.*`, `rotor.velocity_slowdown_sim`, `room_size_m: 300`;
  - mọi nhãn chuyển sang dạng có ngoặc.
- `sim/tools/gen_model.py`:
  - xoá `motorSpeedPubTopic`;
  - slowdown lấy từ yaml;
  - `timeConstantUp/Down = esc.tau_s`;
  - thêm plugin BodyDrag và JointStatePublisher;
  - `hal.conf`;
  - `<size>` của sàn theo `room_size_m`.
- `sim/tools/check_model.py` (§8.2), `sim/check.sh` (build plugin, lint), `sim/server.sh`, `sim/run.sh` (`GZ_SIM_SYSTEM_PLUGIN_PATH`)
- `tests/sim/run_scenarios.py`:
  - 18 hàm chấm mới (một hàm cho mỗi kịch bản mới), hằng `T_PRE = 20.0` cho mở đầu hiệu chuẩn;
  - sửa `check_hover`, `check_kill`;
  - kiểm `truth_lag` và số bản ghi bị bỏ ở mọi kịch bản.
- `tests/sim/run_scenarios.sh` (build plugin)
- 13 CSV cũ (thêm `,0,0`)
- `tests/unit/test_flight_loop.cpp`, `test_flight_state_machine.cpp`, `test_safety_gate.cpp`, `test_pilot_mapper.cpp`, `test_config.cpp`

**Không sửa:** `docs/goal.md`, `docs/requirements.md`, phần cứng thật, Pi.

---

## 14. Phản hồi vòng 1 (F1–F11 của [[arch-review]])

| # | Đã sửa thế nào | Ở mục |
|---|---|---|
| F1 | Bỏ hẳn: `DragCoeffs`/`body_drag()` trong HAL, publish `wrench/*`, `Truth.drag`, cột `drag_x..z`, nút ALW, R1 cũ của A. Thêm plugin `drone::BodyDrag` (thẻ `link_name`, `rho`, `cda_xy`, `cda_z` sinh từ yaml), không có đường lui. Build: `add_subdirectory(sim/plugins)` giữa dòng 11 và 15 (trước `-Werror`), có lý do. `GZ_SIM_SYSTEM_PLUGIN_PATH` trong `server.sh`, `run.sh`, `check_model.py`. Phép thử ngược M1 bằng rơi tự do, là bước đầu. Bộ chấm `drag_tilt` dùng đúng công thức plugin cộng lực cản rotor có cos²θ, θ̄ thật và Σ\|ω\| đo | §2.4, §4.5, §7.5, §8, R1 |
| F2 | Thêm `JointStatePublisher` cho 4 khớp. `rpm_true = \|ω_khớp\|·slowdown·60/2π`, ánh xạ theo tên. Xoá `motorSpeedPubTopic` và mọi subscribe `motor_speed`. Slowdown đi yaml → SDF + `hal.conf`. Bộ chấm từng dùng hồi quy G3; **đã thay bằng F15** (vòng 3: chấm t₆₃ trực tiếp, hồi quy chỉ để chẩn đoán) | §2.5, §4.4, §7.1 |
| F3 | `esc.tau_s` là một khoá, `gen_model` ghi vào cả `timeConstantUp/Down`. Xoá `EscLag`, `rpm_esc`. `esc_step` chạy qua FSM thật (ARMED idle rồi KILL) | §2.5, §4.4, §8 |
| F4 | `Truth.vel = q.rotate(flu_to_frd(twist.linear))`. FlowSim nhận `v_body_frd`. Bỏ câu "hoặc twist đã ở world". `check_model.py` kiểm dấu M2 (yaw 90°, đẩy +x world → `true_vx > 0`, `true_vy ≈ 0`) | §2.1, §2.6, §8.2 |
| F5 | NIS theo phương sai (`P_v` + σ_m², có bảng số chứng minh 1 count được nhận và +2.5 rad/s bị loại ở d = 1 m và 4 m), `flow_min_updates`, `σ_v` tối đa, **cộng khoá vì rác** để rác hằng số không lọt lại. Có `flow_garbage` (fault 2, R1 lúc 13, 15, 18 s) và `flow_lowq` (fault 3). Có unit test | §2.8, §4.2, §8 |
| F6 | `last_fix_t_ = FlowSample.t` của mẫu được nhận. `valid` theo `now − last_fix_t_`. Ngưỡng chấm: **vòng 3 đổi thành ≤ 0.2 s (F12)** | §2.8, §7.4 |
| F7 | Rời FLYING → `mode = Angle` (`LeftFlying`), R1 chỉ có tác dụng ở FLYING, LANDING → FLYING ở Angle. Sửa stateDiagram §3.3. Thêm `kill_poshold`, `link_loss_poshold` | §2.11, §3.3, §8 |
| F8 | **Đã thay ở vòng 3 bằng định nghĩa của người dùng (F13, §7.3).** Bản vòng 2 từng định nghĩa "giật": cửa sổ 0.15 s, cả att_sp lẫn tilt thật ≤ 5°, cộng cửa sổ 1.0 s lúc hover. `mode_switch` có hai lần đổi khi đang bay, điều kiện trước \|v\| đo được 0.6–1.4 m/s (nhịp gạt rồi trôi, vì deadband) | §7.3, §8 |
| F9 | Lint chỉ nhận 3 nhãn. Áp cho toàn bộ yaml (chuyển nhãn cũ) và khối `sim-v2` trong `params.hpp`. Chạy trong `sim/check.sh` và ctest. Đủ khoá mới: `esc.tau_s`, `body_drag.*`, `flow.*` (gồm bias/scale/latency), `flow_gate_sigma`, `flow_min_updates`, `flow_lockout_n`, `nav_acc_psd`… | §2.7, §6 |
| F10 | Đưa vào hợp đồng: `wait_sample` chờ tem odometry **và** joint_state ≥ tem IMU. Bộ đếm `truth_lag` vào log. Bộ chấm FAIL ở mọi kịch bản nếu lệch > 0 hoặc bỏ bản ghi > 0 | §2.6, §8 |
| F11 | Cập nhật hết theo bản ghép: sơ đồ 3.1 (BodyDrag, JointStatePublisher trong Gazebo, motor tau = `esc.tau_s`, không còn EscLag/ALW), 3.2 (không còn bước wrench, có chờ tem), bảng an toàn (KILL: rotor giảm theo `esc.tau_s` trong plugin), bảng tham số (`esc.tau_s`, `body_drag.*` vào plugin, slowdown), truy vết TC3/TC4/AT3, rủi ro (bỏ R1 cũ, thêm "plugin không build", R3 joint_state), danh sách file (`sim/plugins/*`, `CMakeLists.txt`) | §3, §5, §6, §9, §11, §13 |

---

## 14b. Phản hồi vòng 2 (F12–F18 của [[arch-review]])

| # | Đã sửa thế nào | Ở mục |
|---|---|---|
| F12 | Chấm AT3 **≤ 0.2 s** (đúng goal), bỏ 0.215 s. Hạ `flow_timeout_s` xuống 0.18 s [chon] và chốt `FlowFault` áp lúc `take()`, nên `last_fix_t_ ≤ t_lỗi` với mọi trễ: xấu nhất 0.185 s (im lặng / chất lượng thấp), khoảng 0.105 s (rác). Unit test thời hạn xấu nhất. `check_model.py` kiểm `flow_timeout_s + 1/loop_rate_hz < 0.2` | §2.8, §6.1, §7.4, §8.2, §9 |
| F13 | Người dùng chốt ở goal §7: (1) cần ở giữa thì nghiêng thay đổi ≤ 5° trong 1 s; (2) cần đang gạt thì góc đặt không nhảy > 5° trong bất kỳ 0.1 s nào. Thiết kế: `SetpointBlender` với dải yên 3.5° quanh góc cũ suốt 1 s khi cần ở giữa (điều kiện 1), giới hạn tốc độ vector 30°/s tới khi bám kịp, không giới hạn thời gian nên không có bước nhảy lúc tắt (điều kiện 2, ≤ 3.5° mỗi 0.1 s). AT2 giữ nhờ tổ hợp lồi trong nón 30° và `limit_tilt` cuối. PosCtl `freeze_i` chống windup. Thay `mode_blend_s` bằng `mode_quiet_s`, `mode_quiet_band_deg`, `blend_done_deg`. `mode_switch` đo cả hai điều kiện (4 lần cần ở giữa, 2 lần đang gạt), có unit test `test_setpoint_blender` | §2.9b, §2.12, §3.2, §5, §6.1, §7.3, §8, §9 |
| F14 | Điều kiện trước TC6 một phía: `v̄(12–13) ∈ [1.5, 1.7] m/s`, dưới 1.5 thì kịch bản không hợp lệ. Lệnh cần đổi thành `ry = 0.81` (v_sp = 1.6 m/s) để chạy thật đạt ≥ 1.5 | §7.5, §8 |
| F15 | Chấm TC3 bằng t₆₃ trực tiếp từ tem dòng `rpm_cmd` đổi, nội suy giữa 2 mẫu, gồm trễ thuần, trong `esc.tau_s` ±20%. Hồi quy chỉ để chẩn đoán | §0.2 G3, §4.4, §7.1 |
| F16 | Thư viện tĩnh `drone_sim_models` (không gz, cờ đầy đủ, luôn build); `drone_gz` và `unit_tests` link vào; build test được với `DRONE_WITH_GZ=OFF` | §1, §2.6, §9 RB1, §13 |
| F17 | `sim.truth_wait_s` vào `params.yaml` → `hal.conf`; `flow_dt_max_s`, `flow_max_latency_s` vào `params.hpp`; `kGyroHist` = 32 ghi trong bảng, ctor kiểm đủ chỗ; `check_model.py` kiểm `flow.latency_s ≤ flow_max_latency_s` | §2.6, §2.7, §2.8, §4.2, §6 |
| F18 | Chỉ khởi tạo khi ARMED trên đất, đứng yên: v̂ = 0, cần `flow_min_updates` mẫu có flow tịnh tiến trung bình ≤ 0.15 rad/s. Đã cất cánh mà chưa khởi tạo thì nav không hợp lệ tới lần arm sau (`NotInit`). Thêm kịch bản `flow_garbage_from_arm` và unit test. Giới hạn còn lại ghi ở R12 | §2.8, §3.3, §4.2, §8, §11 |

## 14c. Phản hồi vòng 3 (F19–F23 của [[arch-review]])

| # | Đã sửa thế nào | Ở mục |
|---|---|---|
| F19 | Mọi dòng chấm AT3 ở §8 (`flow_loss`, `flow_garbage`, `flow_lowq`, cộng `flow_loss_brake` mới) ghi "`mode = Angle` ≤ 0.2 s tính từ chu kỳ bật lỗi (§7.4)". `flow_lowq` ghi đủ kiểm, không còn "như `flow_loss`" để thừa hưởng số cũ. Không có cộng thêm. Con số cũ chỉ còn trong dòng lịch sử F12 (§14b), nói rõ là đã bỏ | §7.4, §8 |
| F20 | `SetpointBlender::start(t, last_roll, last_pitch, quiet)` với `quiet = centred && mode_event ∈ {PilotToPosHold, PilotToAngle}`. Lui vì lỗi (FlowLost, FlowLocked) không có dải yên, chỉ slew 30°/s: cần ở giữa 26.5° → 0 trong ≈ 0.88 s; cần ngược hết 56.5° trong ≈ 1.9 s. Ghi số vào bảng an toàn §5 và rủi ro mới R13. Kịch bản mới `flow_loss_brake` (bật `flow_fault = 1` lúc 33.1 s, ngay sau khi thả cần ở 33 s, Brake mạnh) chấm góc đặt giảm đều từ chu kỳ đổi và về 0 trong thời gian đã ghi. Ca mới trong `test_setpoint_blender` và `test_flight_loop`. Điều kiện 1 của TC9 chỉ chấm ở lần đổi do bấm R1 | §2.9b, §2.12, §3.2, §5, §7.3, §7.4, §8, §8.2, §9, §11 R13 |
| F21 | R2: trễ thuần tính vào t₆₃, ngân sách ≈ 1 ms trong dải ±6 ms, `cmd_settle_us` bảo đảm lệnh tới trước bước, hồi quy chỉ để chẩn đoán. Dòng F2 ở §14 ghi rõ hồi quy G3 đã được F15 thay | §11 R2, §14 F2 |
| F22 | §3.1 có nút `SetpointBlender` và `limit_tilt` cuối (PC/MAP → BLEND → LIM → ATT, FSM `mode_event` → BLEND), thêm `FlowBiasCalibrator` và mũi tên trạng thái FSM → NAV. Luật chế độ §2.11 loại trừ nhau: bước 0 cập nhật `btn_prev_` trước, luật 2 thắng và `return` trước luật 3, nên `RefusedNoFlow` không ghi đè `FlowLost`/`FlowLocked`; có unit test. Bảng chủ sở hữu §2.0 thêm trạng thái khởi tạo (`initialized_`, `init_sum_`, `init_n_`, `last_fix_t_`) và trạng thái hiệu chuẩn (không bị `reset()` xoá). stateDiagram của NavEstimator thêm `NotInit` (đã cất cánh mà chưa khởi tạo) và "chưa hiệu chuẩn" | §2.0, §2.11, §3.1, §3.3, §8.2 |
| F23 | Người dùng chọn **phương án a**: hiệu chuẩn bias flow khi đứng yên trên đất (`FlowBiasCalibrator`). Đã kiểm mô hình: bias của FlowSim là hằng, cả 2 trục, không trôi, nên hiệu chuẩn lấy hết; còn sót σ_r/√N = 0.0011 rad/s với `flow_cal_s` = 20 s, cộng lượng tử ≤ 1 count/20 s. Bảng §4.2 cho thấy cửa sổ 2 s còn tệ hơn không hiệu chuẩn. Ngân sách TC5 tính lại theo hypot: tất định cộng thẳng (0.14 m), ngẫu nhiên RSS mỗi trục (σ 0.048 m) rồi đổi sang hypot bằng Rayleigh: RMS 0.21 m, **95%: 0.26 m**, 99%: 0.28 m; ngưỡng 0.3 m giữ nguyên. R5 sửa đúng số, ghi là rủi ro sát ngưỡng, 3 hạt giống ở phần 5 (FlowSim lấy hạt giống từ `GZ_SEED`). Bộ chấm `pos_hold` kiểm điều kiện trước `\|v_true(t_sw)\| ≤ 0.1 m/s` và `nav_cal = 1`. **Không** hạ `flow.bias_rad_s`. Không hiệu chuẩn được thì R1 bị từ chối với lý do riêng, arm và Giữ góc không đổi (TC8). Hiệu chuẩn chỉ dùng cảm biến giả (RB2). Kẹp `flow_bias_max_rad_s` để rác +2.5 rad/s từ đầu không bị học thành bias. Tham số mới `flow_cal_s`, `flow_bias_max_rad_s` có nhãn [chon]. Kịch bản mới có dùng flow thêm mở đầu đứng yên 20 s, nên mọi mốc của chúng dời 20 s (mốc trong §14, §14b là của vòng trước). Riêng `pos_hold` bấm R1 lúc 24.5 s, ngay sau khi rời đất, vì ở Giữ góc bias accel làm drone trôi ≈ 0.05 m/s², bấm muộn thì không đạt v₀ ≤ 0.1 m/s (§7.2) | §0, §1, §2.0, §2.1, §2.6, §2.8, §2.11, §2.13, §3, §4.1, §4.2, §5, §6, §7.2, §8, §9, §10, §11 R5/R12/R14, §12 U4, §15 |

## 14d. Phản hồi vòng 4 (F24, F25, K1–K4 của [[arch-review]])

Cách sửa F24, F25 do người dùng chốt, đưa qua kiến trúc sư trưởng. Kiến trúc sư chỉ sửa trong phạm vi đó.

| # | Đã sửa thế nào | Ở mục |
|---|---|---|
| F24 | `on_ground_still` thêm `gyro_cal_.ready()`: hiệu chuẩn flow chỉ chạy khi bias gyro đã đặt (cùng chu kỳ, bước 1, trước bước flow). Trước đó cửa sổ xoá ở mọi mẫu, nên mọi mẫu trước khi gyro hiệu chuẩn xong bị bỏ. `ready()` rơi ở DISARMED (drone bị chạm) thì cửa sổ cũng xoá; ở ARMED `ready()` giữ true. Ngân sách TC5 thêm dòng bias gyro = 0 (phần sót ≤ 4e-5 rad/s, bỏ qua); tổng không đổi: tất định 0.14 m, σ 0.048 m mỗi trục, **95%: 0.26 m**. Không sửa thì 0.014 m mỗi trục, 95% ≈ 0.262 m. Mốc mở đầu: gyro xong ≈ 2 s, flow xong ≈ 22 s, arm 22.5 s, cất cánh 24.0 s; biên 0.5 s tới arm, 2.0 s tới cất cánh; `T_PRE` giữ 20.0. Lời văn §8 sửa cho khớp. stateDiagram nhãn N_CAL → N_INIT ghi chờ gyro. Unit test mới trong `test_nav_estimator` và `test_flight_loop` | §1, §2.0, §2.8, §2.12, §3.1, §3.2, §3.3, §4.2, §7.2, §8, §8.2, §9 |
| F25 | **Khoá vì im lặng**: đang bay (FLYING/LANDING), quá `flow_silence_lock_s` = 1.0 s [chon] không nhận mẫu nào (tính từ `last_fix_t_`) → `locked_`, `lock_why_ = Silence`, tới lần arm sau, như khoá vì rác. Kiểm trong `predict()` mỗi chu kỳ (thêm tham số `in_flight`), theo thời gian, không phụ thuộc d. Ctor đòi `flow_silence_lock_s > flow_timeout_s`. Lý do bằng số: lỗ cần im lặng ≈ 4.5 s ở d = 1.1 m (`P_v` tăng 0.09 m²/s² mỗi s; rác cho NIS ≈ 14.6 < 16 sau 5 s), nên 1 s có biên > 4 lần; sau 1 s ở d = 1.1 m NIS ≈ 48.6. Bảng theo d trong [0.08, 4] m ở §4.2: im lặng ≥ 1 s thì khoá ở mọi d; im lặng < 1 s thì NIS loại rác khi d ≥ 0.54 m. **Ở d nhỏ không chứng minh được**, ghi rõ: d < 0.54 m sau im lặng gần 1 s, và d < 0.15 m ngay cả không im lặng (lỗ có từ trước). Không có cơ chế bước nhảy nào khác chặn khi đang bay. Rác bắt đầu trên đất (sớm hơn ≈ 0.15 s trước cất cánh) bị hiệu chuẩn chặn (`cal_ok = false`). Lỗ còn lại liệt kê đủ ở §4.2: rác nhận ở d nhỏ rồi leo cao thì vận tốc giả lớn dần (2.75 m/s ở 1.1 m) mà cổng không bắt (đã mô phỏng bộ lọc, NIS ≤ 10.5); chỉ còn R1 của phi công và nón 30°. Ghi R15, §15.10 để người dùng quyết. Bỏ câu cũ "im lặng không gây khoá … `P_v` lớn lên nên cổng rộng ra". Im lặng < 1 s vẫn nhận lại. Lý do log: kiểu `NavLockWhy`, cột `nav_lock_why` (53 cột), stderr lúc khoá, lời từ chối R1 riêng; `FlowLocked` với Silence không xảy ra vì `FlowLost` luôn đến trước (≤ 0.185 s < 1 s). AT3 vẫn ≤ 0.2 s về Angle: khoá không đổi đường lui. Kịch bản: `flow_loss` nay mong R1 sau khi flow có lại **bị từ chối**; `flow_lowq` cũng vậy; thêm `flow_silence_garbage` (im lặng 5 s rồi rác → không bao giờ PosHold) và `flow_blip` (im lặng 0.5 s → R1 được nhận). Unit test tương ứng. Cái giá ghi ở R9, §15.4. Lỗ d nhỏ ghi ở đây đã bịt ở §14e | §0, §1, §2.0, §2.1, §2.8, §2.11, §2.12, §2.13, §3.1, §3.2, §3.3, §4.1, §4.2, §5, §6.1, §7.4, §8, §8.2, §9, §10, §11 R7/R9/R15, §13, §15 |
| K1 | `kGyroHist` = 32 chuyển thành `constexpr` trong `params.hpp` (khối sim-v2), có nhãn [chon], lint quét được | §2.8, §6.1, §9 RB4 |
| K2 | Ghi rõ `check_model.py` chỉ chạy trên server Gazebo riêng, không cùng `main_sim` hay phần cứng; `check.sh` kiểm trước khi gọi | §8.2 |
| K3 | Không thêm kịch bản. Ghi là việc của phần 5 (chạy thêm, đo, không chấm ngưỡng); hiện chỉ có unit test | §11 R13 |
| K4 | Dòng mở đầu §0 sửa thành "sửa đủ F1–F25 của bốn vòng chấm" | §0 |

## 14e. Phản hồi lỗ d nhỏ (vòng 5, trước khi chấm)

Kiến trúc sư tự tìm lỗ (commit 58ccb10, R15 cũ): cổng NIS tính bằng m/s nên mù với rác +2.5 rad/s ở d nhỏ. Người dùng chọn: **bộ phát hiện bước nhảy flow theo giới hạn vật lý, tính bằng rad/s**, khoá tới lần arm sau như khoá rác, lý do mới. Kiến trúc sư chỉ sửa trong phạm vi đó.

| Hạng mục | Đã làm thế nào | Ở mục |
|---|---|---|
| Luật | So hai mẫu liền nhau (qua bước 2–7) của tốc độ ảnh đã bù quay, chưa trừ bias, từng trục: \|Δu\| > `flow_jump_max_rad_s` → `Jump`, khoá. Chạy khi `initialized_`, kể cả ARMED trên đất. Không dùng `P_v`. Bước 8 của §4.1, trước NIS | §2.8, §4.1, §4.2 |
| Ngưỡng | J = 1.25 rad/s [chon] = 2.5/2 (≈ 6 count). Sàn nhiễu sim 0.89 (lượng tử 0.42, nhiễu 6σ 0.42, gyro 0.014, sai tỉ lệ 0.03, lệch thời gian 0), thật 1.01. Trên đất 0.63 (Monte Carlo 1.8·10⁷ mẫu). Chuyển động thật theo d (chặn trên, mọi cực đại cùng lúc): E1 cất cánh/hover ≤ 1.15 ở mọi d ≥ 0.10 m, nên 1.15 < 1.25 < 1.35; E2 PosHold ≤ 1.20 từ d ≥ 0.6 m; E3 Giữ góc mạnh nhất ≤ 1.23 từ d ≥ 1.1 m | §4.2 bảng B(d), §6.1 |
| d rất nhỏ, cất cánh | Không cần sàn độ cao: khi không chạm đất, nghiêng bị hình học chặn (0° ở h = 0, 8.6° ở 2 cm), và V ≤ 0.1 m/s khi cất cánh, nên E1 qua ở mọi d. d < 0.10 m không xảy ra khi bay | §4.2 |
| Khoảng trống | Qua khoảng trống s, cận là F + s·P(d)/T; vượt 1.25 ngay ở 1 mẫu thiếu khi PosHold d ≤ 0.8 m. Nên: d ≥ `flow_gap_min_d_m` = 0.8 m [chon] thì NIS kiểm (≥ 31 với mọi s < 1 s; F26 sửa: chỉ là số tất định, Monte Carlo còn lọt khi s gần 1 s, §14f); d < 0.8 m thì khoá `LowGap` ở mẫu đầu, dù sạch hay rác; trên đất yên ở hai đầu thì kiểm như liền nhau. Cái giá: bay thấp mất một khung flow là mất giữ vị trí tới lần arm sau | §2.8, §4.2, §5, R9 |
| Rác trên đất | Hiệu chuẩn và kiểm khởi tạo giữ nguyên. Sau khi khởi tạo, bộ phát hiện bắt trước ở mẫu đầu; mẫu rác vẫn vào hiệu chuẩn nên `cal_ok` cũng rơi nếu drone còn trên đất ≥ Δt_g ≈ 0.15 s. Rác bật sát lúc cất cánh (lỗ 1 cũ) thì `cal_ok` giữ 1, chỉ `Jump` chặn. Không mâu thuẫn. `flow_garbage_from_arm` không có bước, vẫn kết thúc ở `NoCal`/`NotInit` | §4.2, §8 |
| Giới hạn còn lại | Ramp chậm hơn ≈ 0.36 rad/s mỗi mẫu (FlowSim chỉ sinh bước; không sửa mô hình giả), bước nhỏ hơn J + B, ngoài E1 sát đất, ngay sau khi đáp, phần cứng thật ở h = 2–5 cm, `count_rad` = 0.021 | §4.2, §5, R15, U1, U6 |
| Kiểu, log, FSM | `FlowReject::Jump`, `Gap`; `NavLockWhy::Jump` (3), `LowGap` (4); lời luật 2, luật 3, stderr; trạng thái chuỗi `jump_*` trong bảng chủ sở hữu, `reset()` xoá | §2.0, §2.1, §2.11, §2.12, §2.13, §3.3 |
| Kịch bản | Mới: `flow_garbage_low` (rác ở h ≈ 0.15–0.35 m, PosHold), `flow_gap_garbage_low` (im lặng 0.3 s rồi rác ở thấp: lỗ 3 cũ), `flow_garbage_liftoff` (rác 0.1 s trước cất cánh: lỗ 1 cũ). Sửa: `flow_garbage` nay khoá `Jump` ở mẫu đầu (≈ 0.015 s), `flow_blip` thêm điều kiện h ≥ 0.8 m. Mọi kịch bản mới chấm "không khoá oan"; 13 kịch bản cũ không khởi tạo nav nên không đổi | §7.4, §8, §9, §13 |
| Unit test | Ngưỡng 5/6 count, sàn trên đất, chuyển động thật cực trị (E1, E2, E3) không khoá, rác ở d = 0.10–0.2 m bị khoá, khoảng trống (thấp: khoá; cao: nhận lại; trên đất: kiểm), hai ca lỗ cũ đổi thành "phải khoá" kèm biến thể tắt bộ phát hiện, lý do FSM, `check_model.py` kiểm sàn < J < 2.5 − sàn | §2.7, §8.2 |

## 14f. Phản hồi vòng 5 (F26 của [[arch-review]])

Người dùng chốt cách sửa: cố định `P_v` của cổng NIS trong lúc loại liên tiếp, tính lại bằng số, chấp nhận vùng còn lại ở rất sát đất. Kiến trúc sư chỉ sửa trong phạm vi F26, không thêm cơ chế khác.

| Hạng mục F26 | Đã làm thế nào | Ở mục |
|---|---|---|
| Cổng cố định | `P_gate_`: bằng `P_v` khi `gate_run_ = 0`; giữ nguyên khi `gate_run_ > 0`. Mẫu đầu sau khoảng trống ở d ≥ 0.8 m (nhánh 3) chốt lại `P_gate_ = P_v`, `gate_run_` giữ nguyên. `P_v` của ước lượng vẫn tăng như cũ. Không đụng khoá `Silence` (theo thời gian, mẫu bị loại không cập nhật `last_fix_t_`), `LowGap` và `Jump` (trước cổng, không dùng `P_v`). Nhận lại sau khoảng trống ở d ≥ 0.8 m như cũ, vì cổng được chốt lại theo `P_v` đã tăng | §2.0, §2.8, §4.2 |
| Tính lại (1) | Câu "NIS ≥ 26.8 khi d ≥ 0.2 m" sai: NIS mẫu 10 cũ = 14.3 ở d = 0.2 m. Sau F26, NIS tất định giữ 26.8 cả chuỗi, nhưng Monte Carlo vẫn lọt 26% ở d = 0.2 m (trước 62%), 0.97% ở 0.3 m (trước 7.7%), 0 từ 0.45 m. Lý do còn lọt: sai số v̂ cùng cỡ rác 2.5·d. Bảng đủ 13 mức d, bật/tắt Jump, E1/E2/E3 và E2 thực tế, đang hạ, khoảng trống | §4.2 "Tính lại cổng NIS (F26)" |
| Biên sau khoảng trống | Tất định ở mẫu 10, d = 0.8 m, s = 0.99 s: 31.4 bay ngang (≈ 2 lần), 25.0 đang hạ 1.2 m/s (≈ 1.6 lần; không cố định 23.4). Tính cả sai số v̂ lớn lên trong khoảng trống: ở d = 0.8 m, s = 0.99 s còn không khoá trong 3 s 6.4% (ngang) / 0.55% (đang hạ; trước F26 1.5%), và có nhận rác tạm thời 16% khi đang hạ. Giám khảo ra 0.14% (đang hạ, không khoá) vì không cho sai số v̂ lớn lên. Đây là phát hiện mới, ghi giới hạn 6; có unit test đo | §4.2, §5, R15, §15.10 |
| Vùng còn lại (2, 3) | A: ngoài E1, d < 0.45 m ngang / 0.55 m đang hạ: **người dùng đã chấp nhận rủi ro ngày 2026-11-26**. Giới hạn 5 (ngay sau khi đáp) đề xuất xếp cùng, chờ xác nhận. B: khoảng trống 0.3 ≤ s < 1 s ở 0.8 ≤ d < 2 m: **chưa chấp nhận**, đưa ra đòn bẩy bằng số | §4.2, §5, R15, §15.10 |
| Kiểm đo được (3) | Unit test: NIS bằng nhau trong chuỗi loại; tỉ lệ lọt E2 (phanh, bám, yaw 0.3 và π) ở d = 0.15–0.35 m, bật/tắt Jump, 2000 hạt giống, ngưỡng cố định lấy từ script; rác sau khoảng trống ở d = 0.8–1.1 m (vùng B), có ngưỡng; ngay sau khi đáp (in, không ngưỡng). Accel cộng sai số `nav_acc_psd` để test đo đúng cái script tính; khoá oan trước khi rác bật tính riêng | §8.2, §9 |
| §13 | "15 hàm chấm mới" sửa thành 18, khớp 18 CSV mới | §13 |
| Script | `leak.py`, `gap.py` trong scratchpad `arch5b/` (ngoài repo), dựa trên `judge5/` | §4.2 |

## 15. Cần người dùng duyệt (không chặn cổng)

1. **Công thức thrust → RPM cho bước 6e** (§2.2, §4.6): `rpm = max(motor_rpm_min, rpm_max·√t)`, với t ≤ 0 thì STOP. Đây là đề xuất. `requirements.md` mới chốt đơn vị. Cần duyệt khi làm 6e.
2. **Cách đo "chỗ thả" của TC5** (§7.2): vị trí thật ở chu kỳ đầu PosHold, cửa sổ 30 s, quãng phanh tính vào ngưỡng.
3. **Định nghĩa "giật" của TC9:** đã được người dùng chốt (goal §7) và đưa vào thiết kế (§2.9b, §7.3). Không còn chờ. Nếu muốn đổi `mode_quiet_band_deg` (3.5°) hay `tilt_slew_deg_s` (30°/s) thì đó là chọn tham số, không đổi ngưỡng.
4. **Khoá tới lần arm sau** (§4.2, R9): khoá vì rác, và từ vòng 5 khoá vì mất flow quá `flow_silence_lock_s` = 1 s khi bay (F25, người dùng đã chốt cách sửa), khoá vì bước nhảy và vì khoảng trống khi bay thấp (§14e, người dùng đã chọn). An toàn hơn, nhưng một lần nhiễu thật hoặc mất flow lâu sẽ làm mất giữ vị trí tới khi hạ cánh và arm lại. Còn cần duyệt con số 1 s (nhỏ hơn thì ít lỗ ở d thấp hơn nhưng dễ khoá hơn, xem mục 10).
5. **`flow.count_rad`** 0.0021 so với 0.021 (U1). Cần kiểm theo mã Bitcraze.
6. **`button_mode = 7`** (R1). Cần kiểm khi bay thử.
7. **Thêm kiểm tính hợp lệ của dữ liệu** (`truth_lag` = 0, không bỏ bản ghi) vào 13 kịch bản cũ. Ngưỡng cũ không đổi.
8. **Hiệu chuẩn bias flow 20 s trên đất** (F23, R14): phương án a người dùng đã chọn. Còn cần duyệt con số `flow_cal_s` = 20 s (ngắn hơn thì TC5 mất biên, bảng §4.2) và kẹp `flow_bias_max_rad_s` = 0.02 rad/s.
9. **Lui vì lỗi flow giữ slew 30°/s** (F20, R13): không có dải yên, nhưng góc đặt về chậm tới 0.9 s (cần ở giữa) hoặc 1.9 s (cần ngược hết). Nếu muốn trả góc ngay thì báo.
10. **Rác flow ở độ cao thấp (R15, F25): người dùng đã chọn** phương án (c), bộ phát hiện bước nhảy theo rad/s, khoá tới lần arm sau (§14e). Còn cần duyệt hai con số: `flow_jump_max_rad_s` = 1.25 rad/s (biên hai phía chỉ 0.10 rad/s ở d = 0.12 m khi cất cánh, §4.2) và `flow_gap_min_d_m` = 0.8 m (cái giá: dưới h ≈ 0.7 m, mất một khung flow là khoá; hạ về 0.6 m thì biên NIS chỉ còn 1.2 lần). Và chấp nhận giới hạn còn lại: rác tăng dần chậm thì khi bay không cơ chế nào bắt (FlowSim không sinh ramp), phần cứng thật cần đo lệch thời gian gyro–flow (U6). Nếu sau này cần biên rộng hơn ở thấp hoặc trên phần cứng thật: trừ phần đổi tốc độ ảnh dự đoán từ accel (≈ −a_xy·T/d) trước khi so. Kiến trúc sư không làm vì thêm nhiều số [uoc_luong] và không phải cách người dùng chọn.
    - **F26, vùng còn lại A: người dùng đã chấp nhận rủi ro ngày 2026-11-26** (vùng hiếm: rất sát đất + cơ động mạnh). Ranh giới: rác bước khi bay liền mạch, chuyển động ngoài E1, d < 0.45 m bay ngang hoặc d < 0.55 m đang hạ ≥ 0.84 m/s. Nếu Jump lỡ (cận xấu nhất), cổng NIS (đã cố định `P_gate_`) lọt 93% / 64% / 26% / 5.8% / 0.97% / 0.11% / 0.015% ở d = 0.10 / 0.15 / 0.2 / 0.25 / 0.3 / 0.35 / 0.4 m, 0/20000 từ 0.45 m. Với E2 thực tế (phanh 4.9 m/s², bám 2.3 m/s, yaw tới π), Jump bắt hết khi d ≥ 0.2 m; lọt 26% ở d = 0.10 và 0.02% ở d = 0.15 khi phanh + yaw π. Kiểm: unit test F26 (§8.2), ngưỡng cố định. **Chờ xác nhận:** giới hạn 5 (ngay sau khi đáp, flow mất rồi có lại kèm rác, cất cánh lại trong < 0.15 s) không phải cơ động mạnh; kiến trúc sư đề xuất xếp cùng vùng A, unit test chỉ in kết quả.
    - **F26, vùng còn lại B: CHƯA được chấp nhận, cần người dùng quyết.** Khoảng trống 0.3 ≤ s < 1 s rồi rác bước ở 0.8 ≤ d < 2 m. Không khoá trong 3 s, tức rác được nhận hẳn (bảng F26, §4.2): d = 0.8 m, s = 0.99 s: 6.4% bay ngang, 0.55% đang hạ 1.2 m/s (có nhận rác tạm thời: 16% khi đang hạ); d = 0.9 m: 1.8% / 0.15%; d = 1.1 m: 0.10% / 0.05%; d ≥ 2 m: 0. Kiểm đo được: unit test vùng B (§8.2). **Cổng AT3 còn ⚠️ tới khi người dùng chấp nhận vùng này hoặc chọn đòn bẩy.** s ≤ 0.18 s: 0 ở mọi d. Mode đã về Angle trước khi rác tới, nên AT3 (≤ 0.2 s) vẫn đạt theo chữ goal. Nguy cơ: rác được nhận, lần R1 sau được nhận với v̂ sai, PosHold bay đi tới khi phi công bấm R1 lại. Số này dựa trên giả định sai số v̂ ~ √P_v (mô hình của chính bộ lọc, `nav_acc_psd` [uoc_luong]); sim thật có thể ít hơn. Các đòn bẩy (đều là số người dùng đã chốt, kiến trúc sư không tự đổi): (a) chấp nhận như vùng A; (b) hạ `flow_silence_lock_s` về 0.5 s: lọt lớn nhất còn 0.14% ngang / 0.9% đang hạ ở d = 0.8 m (đổi F25: mất flow 0.5 s khi bay là khoá); (c) nâng `flow_gap_min_d_m` lên 0.9 m: còn 1.8% / 5.4% (cao hơn 0.9 m thì phạm điều kiện trước h ≥ 0.8 m của `flow_blip`); (b) + (c): 0.03% / 0.12%.

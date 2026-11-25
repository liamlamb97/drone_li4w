---
tags: [ung-vien, drone_li4w, thang]
---
# Ứng viên A: tối giản, các tầng lồng nhau, vật lý giả nằm cả trong HAL

Đáp ứng: [[TC1]] [[TC2]] [[TC3]] [[TC4]] [[TC5]] [[TC6]] [[TC7]] [[TC8]] [[TC9]] [[RB1]] [[RB2]] [[RB3]] [[RB4]] [[RB5]] [[RB6]] [[AT1]] [[AT2]] [[AT3]] [[AT4]]

Nguồn: [[goal]], `docs/probes.md`, `docs/requirements.md`, `docs/design/controller_architecture.html`, mã ở nhánh `bs/sim-v2` ngày 2026-11-25.

## 0. Tóm tắt một đoạn

Lõi có thêm 3 khối nhỏ:
- `NavEstimator`: lọc bù bậc 2, gồm accel xoay về hệ ngang và vận tốc đo từ optical flow (đã bù gyro, nhân khoảng cách tới sàn). Vị trí là tích phân vận tốc.
- `PositionController`: P vị trí → PI vận tốc → gia tốc đặt → roll/pitch đặt.
- `thrust_to_rpm()`: dùng chung cho sim và ESC thật.

Chế độ Giữ góc / Giữ vị trí là trạng thái con, do `FlightStateMachine` giữ (bắt sườn nút R1 và tự về Giữ góc khi mất flow).

Mọi vật lý giả nằm phía HAL Gazebo, gồm trễ ESC, lực cản thân và optical flow giả. Chúng được viết thành ba class thuần (không phụ thuộc gz) trong `src/hal/gz/sim_models.*` để unit test được, còn `GzWorld` chỉ nối dây.

Bộ điều khiển chính không đổi: Mahony, vòng góc P, vòng tốc độ PID, mixer, SafetyGate, giữ độ cao.

---

## 1. Phương án và lý do

| Quyết định | Chọn | Lý do | Bỏ qua |
|---|---|---|---|
| Ước lượng ngang | Lọc bù bậc 2 mỗi trục (v, bias accel), vị trí = ∫v | Cùng kiểu với `AltitudeEstimator` đã chạy tốt, ~60 phép tính mỗi chu kỳ, dễ unit test. Có bias vì 1° sai tư thế cho ra g·δ ≈ 0.17 m/s² bias gia tốc ngang | EKF 6–9 trạng thái: chính xác hơn nhưng khó kiểm, tốn CPU, không cần cho TC5 (0.3 m / 30 s) |
| Khung toạ độ ngang | Hệ L = NED theo yaw ước lượng của Mahony (gốc ở chỗ bật nguồn) | Không có la bàn. Yaw trôi chậm chỉ làm hệ L xoay chậm, vị trí vẫn tự nhất quán | Hệ đất thật: không có cảm biến tuyệt đối |
| Điều khiển ngang | P vị trí → PI vận tốc → a đặt → (φ, θ) đặt trong hệ mũi | Tầng lồng nhau chuẩn (ArduPilot/PX4), ra đúng (roll_sp, pitch_sp) mà `AttitudeController` đang nhận, nên không phải đụng vòng góc | Điều khiển trực tiếp lực đẩy vector: phải sửa vòng góc |
| Dừng khi thả cần | Ba pha Move → Brake → Hold, chốt điểm giữ khi \|v̂\| < 0.2 m/s | Nếu chốt ngay lúc thả cần ở 1.5 m/s thì drone vượt qua rồi kéo lùi lại > 0.3 m (trượt TC6) | Chốt tức thì |
| Chỗ đặt chế độ | Trong `FlightStateMachine`, là trạng thái con `HorizMode` | FSM đã có trạng thái, đã có `reason()` in ra stderr và log. Bắt sườn R1 cần trạng thái, mà `PilotMapper::update` là `const` | Class `ModeSelector` riêng: thêm một nơi ghi lý do |
| Trễ ESC | Lọc bậc 1 trên RPM đặt, class `EscLag` trong HAL, gọi ở `GzWorld::write`. Đặt hằng số trễ của plugin motor ≈ bước vật lý (0.001 s) | Một chỗ duy nhất có trễ. Log được RPM sau lọc. Unit test được | Để trễ trong plugin (`timeConstantUp/Down = esc_tau_s`): không cần code, chạy 1 kHz. **Giữ làm phương án dự phòng** nếu TC3 lệch vì lấy mẫu 5 ms (xem rủi ro R3) |
| Lực cản thân | `BodyDrag` trong HAL tính từ twist odometry, gửi lực qua plugin `apply-link-wrench` (dạng persistent: xoá rồi đặt lại mỗi chu kỳ) | Không phải viết plugin Gazebo. Lực bậc 2 theo vận tốc, đổi chậm, nên giữ 5 ms là đủ | Plugin hệ thống C++ riêng: chính xác ở từng bước 1 ms, nhưng phải build thêm. **Phương án dự phòng** nếu phép đo M1 cho thấy wrench persistent không thay thế được |
| Optical flow giả | `FlowSim` trong HAL, tính từ twist thân, tốc độ quay thật và khoảng cách thật. Có lượng tử hoá kiểu PMW3901 (mang phần dư), nhiễu Gauss, chất lượng, giới hạn tầm | Cùng chỗ với ToF giả. Lõi chỉ thấy `FlowSample` giống cảm biến thật | Cảm biến camera Gazebo + thuật toán flow thật: nặng, chậm, không cần |
| Thrust → RPM | Hàm thuần `to_rpm(const SafeCommand&, const Params&)` trong lõi | Sim và `MotorSink` CAN sau này gọi cùng một hàm (RB5). Hàm chỉ nhận `SafeCommand` nên không có đường tắt né SafetyGate | Mỗi HAL tự đổi |

---

## 2. Hợp đồng interface (cho coder)

Quy ước chung giữ nguyên: thân FRD, đất NED, SI, `q` quay thân → NED. Đổi trục Gazebo (FLU) chỉ trong `src/hal/gz/`.

### 2.1 Kiểu mới trong `src/core/math.hpp` và `src/core/types.hpp`

```cpp
// math.hpp
struct Vec2 { double x = 0, y = 0; /* +, -, *, norm(), finite() như Vec3 */ };
// Xoay (x, y) quanh trục z một góc psi: hệ mũi ↔ hệ L.
inline Vec2 rotate_z(const Vec2& v, double psi);
// Giới hạn góc nghiêng TỔNG: nếu hypot(roll, pitch) > max thì co đều cả hai (AT2).
// Dùng ở PilotMapper, PositionController và lần kẹp cuối trong FlightLoop.
inline void limit_tilt(double& roll, double& pitch, double max_rad);

// types.hpp
// Một mẫu optical flow nhìn xuống (kiểu PMW3901), đã đổi sang rad và hệ thân FRD.
struct FlowSample {
  double t = 0;     // s, theo Clock: cuối khoảng tích phân
  double dt = 0;    // s, độ dài khoảng tích phân (> 0)
  Vec2 flow;        // rad, góc dịch chuyển ẢNH mặt đất trong dt, theo trục x/y thân.
                    //   Quy ước: bay tới (+x) trên sàn phẳng → flow.x < 0;
                    //   ngóc mũi (ω_y > 0) đứng yên → flow.x < 0 (xem 4.1)
  int quality = 0;  // 0..255 (kiểu SQUAL), 0 = vô nghĩa
};

enum class HorizMode : uint8_t { Angle, PosHold };   // khởi động: Angle
enum class PosPhase : uint8_t { Move, Brake, Hold }; // pha bên trong PosHold

// Ước lượng ngang, hệ L (NED xoay theo yaw Mahony, gốc ở chỗ bật nguồn).
struct NavEstimate {
  Vec2 pos;            // m
  Vec2 vel;            // m/s
  Vec2 acc_bias;       // m/s^2, đã trừ khỏi accel ngang
  bool valid = false;  // có mẫu flow được chấp nhận trong flow_timeout_s
};

struct PilotCmd {
  // ... các trường cũ giữ nguyên (roll_sp, pitch_sp vẫn tính cho chế độ Giữ góc) ...
  double stick_fwd = 0;      // -1..1, cần phải dọc, đẩy lên = + (bay tới); sau deadband
  double stick_right = 0;    // -1..1, cần phải ngang, phải = +; hypot(fwd, right) ≤ 1
  bool mode_button = false;  // R1 đang bấm (mức, không phải sườn)
};

using MotorRpm = std::array<double, kMotors>;  // vòng/phút; 0 = STOP

struct Truth {                 // chỉ để log và chấm; lõi KHÔNG BAO GIỜ đọc (RB2)
  Euler att{NAN, NAN, NAN};
  double alt = NAN;
  Vec3 pos{NAN, NAN, NAN};     // m, world NED-giống (x, -y, -z của Gazebo)
  Vec3 vel{NAN, NAN, NAN};     // m/s, cùng hệ
  MotorRpm rpm_cmd{};          // vòng/phút, to_rpm(SafeCommand)
  MotorRpm rpm_esc{};          // vòng/phút, sau EscLag (gửi xuống Gazebo)
  MotorRpm rpm_true{};         // vòng/phút, đọc từ topic motor_speed/<i>
  Vec3 drag{NAN, NAN, NAN};    // N, world NED, lực cản thân đã gửi
  Vec2 flow_rate_true{NAN, NAN}; // rad/s, flow chưa nhiễu (để soi)
};
```

### 2.2 HAL: interface mới

```cpp
// src/hal/interfaces.hpp
class FlowSource {
 public:
  virtual ~FlowSource() = default;
  // Không chặn. Mẫu mới kể từ lần gọi trước; nullopt nếu chưa có hoặc cảm biến im lặng.
  // Mẫu chất lượng kém VẪN trả về (quality thấp), lõi tự quyết định bỏ.
  virtual std::optional<FlowSample> poll() = 0;
};
```

- `GzWorld` thêm `public FlowSource`. Vì `RangeSource::poll()` và `FlowSource::poll()` trùng tên, `GzWorld` cung cấp hai adapter nhỏ: `world.range()` và `world.flow()`, mỗi cái trả `RangeSource&` / `FlowSource&`. Đây là chỗ duy nhất phải đổi cách gọi trong `main_sim`.
- `main_pi.cpp` dùng `NullFlow` (luôn `nullopt`) cho tới khi có PMW3901 thật. Vì vậy trên Pi, bấm R1 luôn bị từ chối, an toàn.
- `GzWorld` có thêm `set_flow_fault(int)`: 0 = bình thường, 1 = im lặng, 2 = quality 0. Đây là giả lập lỗi cho kịch bản.

### 2.3 Thrust → RPM dùng chung (RB5): `src/core/motor_rpm.hpp`

```cpp
// Lực đẩy chuẩn hoá t (0..1) → RPM đặt cho ESC. T = k_F·ω² ⇒ rpm = rpm_max·√t.
// t ≤ 0 (hoặc không hữu hạn) → 0 = STOP (ESC thả motor).
// t > 0 → max(motor_rpm_min, rpm_max·√t): FOC không cảm biến không giữ được tốc độ gần 0.
double thrust_to_rpm(double t, const Params& p);
// Chỉ nhận SafeCommand: mọi đường ra motor (sim và CAN) vẫn qua SafetyGate (AT1).
MotorRpm to_rpm(const SafeCommand& cmd, const Params& p);
```

- `GzWorld::write`: `rpm = to_rpm(cmd, params)`, rồi `ω_cmd = rpm·2π/60` (rad/s). Motor bị giả lập hỏng nhận 0. Sau đó `ω_esc = EscLag.step(ω_cmd, Δt)`, rồi publish `Actuators`.
- `GzOptions::omega_max` **bị xoá**. Chỉ còn một nguồn sự thật là `Params::motor_rpm_max`, và `params.yaml: rotor.max_rot_velocity` phải bằng nó (rad/s). `sim/check.sh` thêm một bước kiểm khớp: đọc `motor_rpm_max` trong `params.hpp` bằng regex, so với yaml, lệch > 1 rpm thì FAIL.
- `MotorSink` CAN ở bước 6e gọi đúng `to_rpm()` rồi đóng khung.

### 2.4 Mô hình vật lý giả: `src/hal/gz/sim_models.hpp` (thuần, không include gz)

```cpp
class EscLag {                 // trễ vòng tốc độ FOC, bậc 1
 public:
  EscLag(double tau_s);
  // ω_out += (1 − e^(−Δt/τ))·(ω_cmd − ω_out), mỗi motor. Δt = imu_period_s = 0.005 s.
  std::array<double,4> step(const std::array<double,4>& w_cmd, double dt);
};

struct DragCoeffs { double rho, cda_xy, cda_z; };
// Lực cản thân, hệ world NED: F_i = −½·ρ·CdA_i·|v_i|·v_i (xy dùng chung |v_xy|).
Vec3 body_drag(const Vec3& v_world, const DragCoeffs& c);

class FlowSim {                // PMW3901 giả
 public:
  FlowSim(const FlowSimOptions& o, uint32_t seed);
  // Gọi mỗi chu kỳ 5 ms với giá trị thật: v_body (FRD, m/s), w_body (FRD, rad/s),
  // d = khoảng cách sensor → sàn dọc trục z thân (m).
  void accumulate(const Vec3& v_body, const Vec3& w_body, double d, double dt);
  // Đến kỳ (flow_period_s) thì trả mẫu: lượng tử hoá theo count_rad, mang phần dư,
  // cộng nhiễu, gán quality; reset bộ cộng dồn.
  std::optional<FlowSample> take(double now, int fault);
};
```

`GzWorld` sở hữu `EscLag esc_`, `FlowSim flow_sim_`, `DragCoeffs drag_`. Nó subscribe thêm 4 topic `/<model>/motor_speed/<i>` (lấy `rpm_true`) và publish `gz::msgs::EntityWrench` tới `/world/indoor/wrench/clear` rồi `/world/indoor/wrench/persistent`. Entity là `quad_x450::base_link`, lực ở hệ world (ENU của Gazebo, nên phải đổi lại từ NED), offset 0. Việc gửi xảy ra trong `write()`, trước `cmd_settle_us`, cùng lúc với lệnh motor.

Tham số sim đi từ `params.yaml` sang C++ bằng file sinh ra: `gen_model.py` ghi `sim/models/quad_x450/hal.conf` (dạng `key = value`), `main_sim` đọc file này vào `GzOptions`. Như vậy chỉ còn một nguồn số liệu, và RB4 được thoả.

### 2.5 Lõi: khối mới

```cpp
// src/core/nav_estimator.hpp  — chủ sở hữu: FlightLoop
class NavEstimator {
 public:
  explicit NavEstimator(const Params& p);
  // Mỗi chu kỳ IMU hợp lệ. accel: lực riêng thân; rates: gyro đã trừ bias (Estimator).
  // Dự đoán v, p và cộng dồn ∫ω dt cho bù flow.
  void predict(const Quat& q, const Vec3& accel, const Vec3& rates, double dt);
  // Mỗi mẫu flow. Trả true nếu được chấp nhận (quality, tầm, nghiêng, cổng sai lệch).
  bool correct(const FlowSample& f, const Quat& q, const AltEstimate& alt);
  NavEstimate estimate(double now) const;   // valid = now − last_fix_t ≤ flow_timeout_s
  Vec2 last_meas() const;                    // v đo từ flow, hệ L (log)
};

// src/core/position_controller.hpp  — chủ sở hữu: FlightLoop
struct PosCtlOut {
  double roll_sp = 0, pitch_sp = 0;  // rad, đã limit_tilt
  Vec2 pos_sp, vel_sp, acc_sp;       // hệ L; m, m/s, m/s^2
  PosPhase phase = PosPhase::Hold;
};
class PositionController {
 public:
  explicit PositionController(const Params& p);
  // Vào PosHold (đổi chế độ, hoặc cất cánh khi đang PosHold): không giật.
  // Tích phân I = gia tốc ứng với góc đặt hiện tại (KHÔNG bù phần P); pha = Brake.
  // Bước nhảy của phần P do giới hạn tốc độ đổi góc trong FlightLoop hấp thụ.
  void reset(const NavEstimate& nav, double yaw, double roll_now, double pitch_now);
  PosCtlOut update(const PilotCmd& pilot, const NavEstimate& nav, double yaw, double dt);
};
```

### 2.6 PilotMapper

- Tính thêm `stick_fwd = −axis(pitch)`, `stick_right = axis(roll)` (cùng deadband; nếu hypot > 1 thì co lại về 1). `roll_sp/pitch_sp` giữ nguyên, nhưng đoạn co tổng 30° chuyển sang dùng `limit_tilt()`.
- `mode_button = raw.button(p.button_mode)`, với `button_mode = 7` (R1, [chua_biet] theo goal §7).
- Vẫn là `const`, không giữ trạng thái.

### 2.7 FlightStateMachine: chế độ và fallback AT3

- `FsmInput` thêm `bool nav_valid`. Bên trong FSM có thêm `HorizMode mode_ = Angle`, `bool mode_btn_prev_`, `double nav_bad_since_`, và hàm `HorizMode mode() const`.
- Thứ tự luật trong `update()`: (1) KILL, (2) lỗi an toàn, (3) luật trạng thái như cũ, rồi **(4) luật chế độ**. KILL và FAULT luôn thắng, giống hiện nay (AT1, AT4).
- Luật chế độ:
  - Ở `Disarmed` hoặc `Fault`: `mode_ = Angle` (khởi động và mỗi lần arm đều bắt đầu ở Giữ góc).
  - Sườn lên của R1 khi ở `Armed`, `Flying` hoặc `Landing`:
    - Đang Angle và `nav_valid`: sang PosHold, lý do "giữ vị trí (R1)".
    - Đang Angle mà `!nav_valid`: giữ Angle, lý do "từ chối giữ vị trí: optical flow không hợp lệ".
    - Đang PosHold: sang Angle, lý do "giữ góc (R1)".
  - Đang PosHold mà `!nav_valid`: sang Angle, lý do "mất optical flow → giữ góc". Không tự quay lại PosHold khi flow có lại; phi công phải bấm R1.

  Ngưỡng 0.2 s nằm sẵn trong `nav_valid` (`flow_timeout_s`), nên FSM không cần bộ đếm riêng.
- `reason_` dùng chung cho cả lý do đổi trạng thái lẫn đổi chế độ. `main_sim` đã in mỗi lần `reason` đổi, nên log stderr có lý do (AT3 "log ghi lý do").
- LANDING vẫn giữ thăng bằng (roll = pitch = 0) bất kể chế độ (AT4 không đổi).

### 2.8 FlightLoop::step: thay đổi

```text
ctor thêm FlowSource& flow; thành viên mới: NavEstimator nav_est_, PositionController pos_ctl_,
         HorizMode prev_mode_, double blend_until_, double last_roll_sp_, last_pitch_sp_.
1. IMU hợp lệ: ... alt_est_.predict(...); nav_est_.predict(est.q, accel, est.rates, dt)
3. sau ToF:   if (f = flow_.poll()) { r.flow = *f; r.flow_new = true;
                                      r.flow_used = nav_est_.correct(*f, est.q, r.alt); }
              r.nav = nav_est_.estimate(r.t); r.v_meas = nav_est_.last_meas();
              FsmInput{..., nav_valid = r.nav.valid}; state = fsm_.update(in); r.mode = fsm_.mode();
              nếu (state hoặc mode đổi) và Flying và PosHold: pos_ctl_.reset(r.nav, yaw, last_*_sp_)
              nếu mode đổi: blend_until_ = t + mode_blend_s
4. Flying: (roll_sp, pitch_sp) = mode==PosHold ? pos_ctl_.update(...) : pilot
           nếu t < blend_until_: giới hạn tốc độ đổi góc đặt ≤ tilt_slew_deg_s (so với last_*_sp_)
           limit_tilt(roll_sp, pitch_sp, max_tilt_sp)        // AT2: lần kẹp cuối, mọi chế độ
           ghi r.roll_sp_cmd, r.pitch_sp_cmd; last_*_sp_ = ...
   Landing: như cũ (0, 0)
5. SafetyGate → MotorSink như cũ
```

Cổng an toàn và đường KILL không đổi. `to_rpm` nằm sau `SafeCommand`, ở trong HAL.

### 2.9 CycleRecord và log

Thêm vào `CycleRecord`: `HorizMode mode; bool flow_new, flow_used; FlowSample flow; NavEstimate nav; Vec2 v_meas; PosCtlOut pos; double roll_sp_cmd, pitch_sp_cmd;`.

Logger **thêm cột vào cuối** (DictReader của `run_scenarios.py` đọc theo tên, nên kịch bản cũ không vỡ):

`mode,flow_new,flow_used,flow_x,flow_y,flow_q,nav_valid,px,py,vx,vy,bx,by,vmx,vmy,pos_phase,px_sp,py_sp,vx_sp,vy_sp,ax_sp,ay_sp,roll_sp_cmd,pitch_sp_cmd,true_x,true_y,true_z,true_vx,true_vy,true_vz,rpm_cmd0..3,rpm_esc0..3,rpm_true0..3,drag_x,drag_y,drag_z`

### 2.10 Kịch bản CSV

`Scenario::load` hiện đòi **đúng 11 cột**. Đổi thành 13 cột: `...,range_ok,r1,flow`, trong đó `r1` = nút R1 và `flow` = 1 bình thường / 0 im lặng / 2 quality 0. Viết một script một lần để thêm `,0,1` vào 13 file CSV cũ (theo nguyên tắc chuyển hết chỗ gọi, không giữ đường tương thích). `ScriptedPilot::to_raw` đặt bit `button_mode`. `main_sim` gọi `world.set_flow_fault(row.flow)`.

---

## 3. Sơ đồ

### 3.1 Kiến trúc tổng thể

```mermaid
flowchart LR
  subgraph GZ["Gazebo gz sim 8.15 (1 kHz)"]
    PHY["Vật lý + va chạm"]
    MOT["MulticopterMotorModel x4<br/>tau plugin = 0.001 s<br/>rotor drag"]
    IMUS["Cảm biến IMU 200 Hz"]
    ODO["OdometryPublisher 200 Hz<br/>pose + twist"]
    ALW["ApplyLinkWrench<br/>persistent"]
  end
  subgraph HAL["HAL Gazebo: src/hal/gz (FLU sang FRD/NED chỉ ở đây)"]
    GW["GzWorld<br/>Imu/Range/Flow/MotorSink/Clock"]
    ESC["EscLag<br/>bậc 1, esc_tau_s"]
    DRG["body_drag()<br/>½ρCdA|v|v"]
    FS["FlowSim<br/>PMW3901 giả"]
    TOF["ToF giả (có sẵn)"]
  end
  subgraph CORE["Lõi thuần: src/core (200 Hz)"]
    EST["Estimator Mahony"]
    ALT["AltitudeEstimator"]
    NAV["NavEstimator MỚI<br/>v, bias, p"]
    MAP["PilotMapper<br/>+stick_fwd/right, R1"]
    FSM["FlightStateMachine<br/>+HorizMode"]
    PC["PositionController MỚI"]
    ALTC["AltitudeController"]
    ATT["AttitudeController"]
    RATE["RateController"]
    MIX["Mixer"]
    GATE["SafetyGate"]
    RPM["to_rpm() MỚI<br/>dùng chung với ESC thật"]
  end
  LOG["Logger + Truth<br/>(chỉ log, chấm)"]

  IMUS --> GW
  ODO --> GW
  GW --> TOF
  GW --> FS
  GW --> DRG --> ALW --> PHY
  GW -- "ImuSample" --> EST
  GW -- "ImuSample" --> ALT
  GW -- "ImuSample" --> NAV
  TOF -- "RangeSample" --> ALT
  FS -- "FlowSample" --> NAV
  EST --> NAV
  ALT --> NAV
  MAP --> FSM
  NAV -- "nav_valid" --> FSM
  FSM -- "mode" --> PC
  NAV --> PC
  MAP --> PC
  PC -- "roll/pitch sp" --> ATT
  MAP -- "roll/pitch sp Giữ góc" --> ATT
  ALT --> ALTC --> MIX
  ATT --> RATE --> MIX --> GATE
  GATE -- "SafeCommand" --> RPM --> ESC --> MOT --> PHY
  GW -. "Truth" .-> LOG
  CORE -. "CycleRecord" .-> LOG
```

### 3.2 Vòng lặp chính (một chu kỳ 5 ms)

```mermaid
flowchart TD
  A["wait_sample(): Gazebo bước 5 ms<br/>FlowSim.accumulate(truth) trong HAL"] --> B{"Mẫu IMU hợp lệ?"}
  B -- "có" --> C["Mahony.update<br/>Alt.predict<br/>Nav.predict(q, f, ω, dt)"]
  B -- "không" --> D["bad_samples++"]
  C --> E["Đo chu kỳ, overrun"]
  D --> E
  E --> F["range.poll → Alt.correct"]
  F --> G["flow.poll → Nav.correct<br/>(quality, tầm, nghiêng, cổng)"]
  G --> H["PilotMapper → PilotCmd<br/>+stick_fwd, stick_right, R1"]
  H --> I["FSM.update<br/>KILL &gt; FAULT &gt; trạng thái &gt; chế độ"]
  I --> J{"Đổi state hoặc mode?"}
  J -- "vào PosHold" --> K["PosCtl.reset bumpless<br/>blend_until = t + 0.5 s"]
  J -- "không" --> L{"FLYING?"}
  K --> L
  L -- "PosHold" --> M["PosCtl.update<br/>P vị trí, PI vận tốc, a → góc"]
  L -- "Angle" --> N["Góc đặt = cần phải x 30°"]
  L -- "LANDING" --> O["Góc đặt = 0"]
  M --> P["Giới hạn tốc độ đổi góc nếu t &lt; blend_until<br/>limit_tilt ≤ 30° (AT2)"]
  N --> P
  O --> P
  P --> Q["AltCtl → collective<br/>AttCtl → RateCtl → Mixer"]
  Q --> R["SafetyGate.apply"]
  R --> S["GzWorld.write: to_rpm → EscLag<br/>→ Actuators; body_drag → wrench"]
  S --> T["Logger.push(CycleRecord, Truth)"]
```

### 3.3 State machine (có chế độ ngang)

```mermaid
stateDiagram-v2
  [*] --> Disarmed
  state "DISARMED (mode = Giữ góc)" as Disarmed
  state "ARMED" as Armed
  state "LANDING (góc đặt = 0)" as Landing
  state "FAULT (motor = 0)" as Fault
  Disarmed --> Armed: arm hợp lệ
  Armed --> Disarmed: disarm, mất tay cầm, tự disarm
  Armed --> Flying: cần trái lên
  state Flying {
    state "Giữ góc" as FAngle
    state "Giữ vị trí" as FPos
    [*] --> FAngle
    FAngle --> FPos: R1 và flow hợp lệ
    FAngle --> FAngle: R1 mà flow hỏng, từ chối, ghi lý do
    FPos --> FAngle: R1
    FPos --> FAngle: flow không hợp lệ quá 0.2 s (AT3)
  }
  Flying --> Landing: mất tay cầm hoặc mất độ cao
  Flying --> Armed: đã đáp
  Landing --> Flying: phi công lấy lại điều khiển
  Landing --> Disarmed: chạm đất hoặc hết giờ
  Armed --> Fault: lỗi IMU, vòng lặp, nghiêng
  Flying --> Fault: lỗi IMU, vòng lặp, nghiêng quá 60 độ
  Landing --> Fault: lỗi IMU, vòng lặp, nghiêng
  Fault --> Disarmed: xác nhận lỗi
  Armed --> Disarmed: KILL
  Flying --> Disarmed: KILL
  Landing --> Disarmed: KILL
```

Ghi chú: chế độ (`HorizMode`) được giữ qua ARMED → FLYING và LANDING → FLYING. Trong ARMED cũng bấm R1 chọn trước được. Khi vào DISARMED hoặc FAULT thì chế độ về Giữ góc.

Pha bên trong Giữ vị trí:

```mermaid
stateDiagram-v2
  state "Move: v đặt theo cần" as Move
  state "Brake: v đặt = 0" as Brake
  state "Hold: chốt p đặt, P vị trí" as Hold
  [*] --> Brake: reset khi vào PosHold
  Brake --> Hold: tốc độ ước lượng dưới 0.2 m/s hoặc quá 3 s
  Brake --> Move: gạt cần phải
  Hold --> Move: gạt cần phải
  Move --> Brake: thả cần phải
```

---

## 4. Thuật toán lõi (có đơn vị)

### 4.1 Optical flow → vận tốc (NavEstimator.correct)

Ký hiệu: `R` = ma trận của `q` (thân → NED), `c = R₂₂` = cos(nghiêng). `ω̄` (rad/s) = trung bình gyro đã trừ bias trong khoảng của mẫu, tức `Σ ω·dt / Σ dt` cộng dồn từ các chu kỳ kể từ mẫu flow trước.

```text
Mô hình (sàn phẳng, điểm giữa ảnh, sensor ở gốc thân):
  r_x = −v_bx/d − ω_y        r_y = −v_by/d + ω_x          [rad/s]
  (kiểm dấu: đứng yên, ngóc mũi ω_y>0 → ảnh trôi về −x; bay tới v_bx>0 → ảnh trôi về −x)

Khoảng cách dọc trục z thân:  d = (h + range_offset_m) / c                      [m]
Tốc độ góc ảnh:               r = flow / dt                                       [rad/s]
Vận tốc thân đo được:         v_bx = −d·(r_x + ω̄_y)   v_by = −d·(r_y − ω̄_x)      [m/s]
Thành phần z thân lấy từ độ cao (NED, xuống = +):
                              v_bz = (−v_z,alt − R₂₀·v_bx − R₂₁·v_by) / R₂₂
Sang hệ L:                    v_meas = (R·v_b)ₓᵧ                                  [m/s]
```

Bỏ mẫu (không cập nhật `last_fix_t`, nên đếm vào thời hạn AT3) nếu có một trong các điều kiện sau:
- `quality < flow_quality_min`;
- `!alt.valid`;
- `range = d < flow_min_range_m`;
- `c < cos(flow_max_tilt_deg)`;
- `dt ≤ 0`;
- có giá trị không hữu hạn;
- `|v_meas − v̂| > gate`, với `gate = flow_innov_gate_m_s + 3·d·flow_count_rad/dt` [m/s]. Cổng nới theo độ phân giải: một count ứng với `d·flow_count_rad/dt` m/s. Nếu cổng cố định nhỏ hơn bước lượng tử thì các mẫu 1 count bị bỏ, phần dư mang theo không còn triệt tiêu, và trôi chậm thành vô hình. Với 0.0021 rad/count, d = 1 m, dt = 0.01 s thì một count = 0.21 m/s, gate ≈ 2.6 m/s.

Nếu ước lượng đang không hợp lệ thì mẫu tốt đầu tiên được lấy luôn: `v̂ = v_meas`, giữ `p̂` và `b̂`.

### 4.2 Bộ lọc bù ngang (mỗi trục N, E, độc lập)

```text
Dự đoán (200 Hz, dt ≈ 0.005 s):
  a = (R·f_b)ₓᵧ − b̂          [m/s²]   (NED: trọng lực không có thành phần ngang)
  p̂ += v̂·dt + ½·a·dt²        [m]
  v̂ += a·dt                  [m/s]
Hiệu chỉnh (mỗi mẫu flow được nhận, Δ = t − t_fix_trước, kẹp ≤ flow_timeout_s):
  e = v_meas − v̂
  v̂ += (2/τ_v)·e·Δ
  b̂ −= (1/τ_v²)·e·Δ           kẹp |b̂| ≤ acc_bias_max
```

Đa thức đặc trưng là `s² + (2/τ_v)s + 1/τ_v²`, nghiệm kép tại `1/τ_v`, tắt dần tới hạn (cùng kiểu bộ lọc độ cao bậc 3 đã có). Vị trí không được hiệu chỉnh (dead reckoning). Sai số vị trí là ∫ sai số vận tốc. Flow tích phân chính là độ dời góc, nên nhiễu lượng tử có mang phần dư không tích luỹ, **với điều kiện không mẫu nào bị bỏ** (vì vậy cổng ở 4.1 phải rộng hơn một count). Khi đó trôi vị trí chủ yếu do nhiễu trắng: `σ_p ≈ d·σ_r·√(T_flow·T)` = 1 m × 0.05 rad/s × √(0.01·30) ≈ 0.03 m trong 30 s. Unit test khoá điều này: FlowSim trôi 0.05 m/s trong 30 s → NavEstimator, sai số vị trí ≤ 0.1 m.

### 4.3 Các vòng điều khiển ngang (PositionController)

```text
Hệ mũi H (tới, phải) ↔ L:  x_L = rotate_z(x_H, ψ̂),  x_H = rotate_z(x_L, −ψ̂)

Move  (|stick| > 0):  v_sp = rotate_z(vel_max_xy·(stick_fwd, stick_right), ψ̂)      [m/s]
Brake (vừa thả cần):  v_sp = 0;  sang Hold khi |v̂| < brake_done_m_s hoặc t_brake > brake_max_s
Hold:                 lúc vào Hold chốt p_sp = p̂;  v_sp = sat(pos_kp·(p_sp − p̂), vel_max_xy)

PI vận tốc:  e_v = v_sp − v̂
             I += vel_ki·e_v·dt   (không tích khi a đã bão hoà cùng chiều), |I| ≤ vel_i_limit   [m/s²]
             a_sp = sat(vel_kp·e_v + I, acc_max_xy)                                              [m/s²]
Gia tốc → góc (trong H):  (a_f, a_r) = rotate_z(a_sp, −ψ̂)
             θ_sp = −atan(a_f / g)          (tới → chúi mũi = pitch âm)
             φ_sp =  atan(a_r·cos θ_sp / g)
             limit_tilt(φ_sp, θ_sp, max_tilt_sp_deg)                                            (AT2)
Bumpless (reset):  a₀ = rotate_z(( −g·tan θ_now , g·tan φ_now / cos θ_now ), ψ̂)
             I = sat(a₀, vel_i_limit);  pha = Brake
             (KHÔNG trừ phần P: nếu I = a₀ + vel_kp·v̂ thì khi v̂ về 0, I giữ lực đẩy theo hướng trôi cũ,
              xả với τ = vel_kp/vel_ki = 4 s, và để lại lệch vị trí ≈ I/(vel_kp·pos_kp), khoảng 0.3 m nếu đang trôi 0.3 m/s.
              Bước nhảy của phần P, ví dụ 0.3 m/s × 2 = 0.6 m/s² ≈ 3.5°, do giới hạn 30°/s hấp thụ, dưới 5° của TC9.)
```

Giới hạn `acc_max_xy = 4.9 m/s²` tương ứng nghiêng atan(4.9/9.81) = 26.5°, thấp hơn 30°. Thêm lần kẹp cuối trong FlightLoop nữa, nên AT2 có hai lớp.

Kiểm tra nhanh TC6: trễ đáp ứng góc khoảng τ_att ≈ 1/att_kp ≈ 0.22 s, cộng vòng tốc độ và ESC thành khoảng 0.25 s. Phanh từ 1.5 m/s với vel_kp = 2 1/s đi được khoảng `v₀·(τ_lag + 1/vel_kp)` = 1.5 × 0.75 ≈ 1.1 m, dưới 1.5 m. Chốt khi |v̂| < 0.2 m/s thì vọt ngược khoảng 0.2/2 = 0.1 m, dưới 0.3 m. Biên pha của vòng vận tốc ở tần số cắt 2 rad/s ≈ 90° − atan(2·0.25) ≈ 63°.

Kiểm tra nhanh TC7: ở 2 m/s, lực cản tổng 0.36 + 0.10 = 0.46 N, nên nghiêng ổn định chỉ ≈ 2°. Phần tích phân I lo phần này.

### 4.4 Trễ ESC (EscLag, HAL)

```text
ω_cmd,i = to_rpm(SafeCommand)_i · 2π/60                         [rad/s]
ω_esc,i[k+1] = ω_esc,i[k] + (1 − e^(−Δt/τ_esc))·(ω_cmd,i − ω_esc,i[k]),  Δt = 0.005 s
Plugin motor: timeConstantUp = timeConstantDown = 0.001 s (≈ một bước vật lý), coi như tức thời
Rời rạc hoá chính xác, tính trước khi publish: khối 5 ms đầu đã mang giá trị liên tục của t + 5 ms,
nên rpm_true lấy mẫu ở lưới nằm trên đường cong liên tục, sai khoảng 1 ms (plugin) ≈ 3% ở τ = 30 ms.
```

Điều quan trọng hơn là mốc t0. Phải ghim t0 vào `t` của dòng log mà `rpm_cmd` đổi. Lệch một dòng là 5 ms, tức −17% ở τ = 30 ms (rủi ro R3).

### 4.5 Lực cản thân (HAL) và vận tốc giới hạn cho TC4

```text
v_w = R_gz(q)·twist_body   (hoặc twist đã ở world, xem M2)         [m/s]
F_drag = −½·ρ·(CdA_xy·|v_xy|·v_xy ,  CdA_z·|v_z|·v_z)              [N], world
Lực cản rotor của plugin (có sẵn, mỗi rotor):  F_r = −c_rd·ω_i·v_⊥   [N]
  v_⊥ = thành phần vuông góc trục rotor. Bay ngang khi nghiêng θ: phần ngang của v_⊥ = v·cos²θ
```

Cân bằng ở góc nghiêng θ giữ độ cao (T·cosθ = m·g):

```text
m·g·tanθ = k_r·v + k_b·v²,   k_r = 4·c_rd·ω_θ·cos²θ,  ω_θ = ω_hover/√cosθ,  k_b = ½·ρ·CdA_xy
v_lim = (−k_r + √(k_r² + 4·k_b·m·g·tanθ)) / (2·k_b)
Hằng số thời gian quanh v_lim:  τ_v = m / (k_r + 2·k_b·v_lim)
```

Với số trong bảng 6 và θ = 15°: m·g·tanθ = 3.57 N, ω_θ = 560 rad/s, k_r = 0.181 × 0.933 = 0.169 N·s/m, k_b = 0.024 N·s²/m². Ra **v_lim ≈ 9.2 m/s**, τ_v ≈ 2.2 s, đạt 98% sau khoảng 10 s, đã bay khoảng 66 m. Mô hình lực cản thân ở trên là xấp xỉ dùng chung CdA_xy cho mọi góc; bộ chấm dùng đúng công thức mà `body_drag()` dùng. Hai thành phần lực cản xấp xỉ bằng nhau, nên công thức chấm phải có cả hai. Bộ chấm dùng θ thật trung bình đo được, không dùng 15° danh định.

Hệ quả: phòng 20 m không đủ chỗ. Đặt `room_size_m: 300`, mặt sàn tương ứng.

### 4.6 Thrust → RPM (RB5)

```text
rpm = 0                                   nếu t ≤ 0   (STOP)
rpm = max(motor_rpm_min, motor_rpm_max·√t) nếu t > 0
Sim: k_F = max_thrust_n / ω_max²,  ω_max = motor_rpm_max·2π/60
```

Hover: t_h = m·g/(4·T_max) = 1.358 × 9.81 / (4 × 8.3) = **0.40**, nằm trong khoảng 0.35–0.65 của TC2. ω_h = 551 rad/s (5260 vòng/phút). Ở ARMED (t = 0.05) ra 1856 vòng/phút, cao hơn `motor_rpm_min`.

---

## 5. Bảng lớp an toàn

| Tình huống | Phản ứng | Khối | Mức | Thay đổi |
|---|---|---|---|---|
| Bấm KILL (L1) | Motor = 0 ngay trong chu kỳ bấm, về DISARMED, chế độ về Giữ góc | FSM → SafetyGate → `to_rpm` = 0 (STOP) | cắt | Chỉ thêm `to_rpm` sau SafeCommand. EscLag làm rotor quay chậm dần (giống ESC thật), lệnh vẫn = 0 trong chu kỳ đó |
| Mọi lệnh motor | Phải là `SafeCommand`. `to_rpm` chỉ nhận `SafeCommand` | kiểu dữ liệu | chặn | mới: hàm RPM không có overload nhận `MotorThrust` |
| Bộ giữ vị trí đòi nghiêng lớn | `acc_max_xy` (26.5°), rồi `limit_tilt` trong PositionController, rồi `limit_tilt` lần cuối trong FlightLoop ≤ 30° | PositionController, FlightLoop | chặn | mới (AT2) |
| Flow im lặng, quality thấp, ngoài tầm, nghiêng > 35°, NaN, lệch dự đoán, mất độ cao: quá 0.2 s | `nav_valid = false`, PosHold → Giữ góc, ghi lý do "mất optical flow → giữ góc", không tự quay lại | NavEstimator, FSM | hạ cấp | mới (AT3) |
| Bấm R1 khi flow không hợp lệ | Từ chối, ghi lý do | FSM | chặn | mới |
| Đổi chế độ | Tích phân bumpless + giới hạn tốc độ đổi góc 30°/s trong 0.5 s | PositionController, FlightLoop | làm mượt | mới (TC9) |
| Mất IMU 20 ms / mẫu sai 3 lần / trễ vòng 5 lần / nghiêng > 60° trong 0.1 s | FAULT, motor = 0 | như cũ | cắt | không đổi (AT4) |
| Mất tay cầm > 0.5 s | LANDING giữ thăng bằng (bỏ qua chế độ) | như cũ | hạ | không đổi |
| Mất độ cao > 0.3 s | LANDING hở vòng; flow cũng vô hiệu nên chế độ về Giữ góc | như cũ + NavEstimator | hạ | không đổi |
| Trần 2.5 m, ga 0.1..0.9 | như cũ | AltitudeController | chặn | không đổi |
| Khởi động, DISARMED | Motor = 0, chế độ Giữ góc | FSM | chặn | thêm reset chế độ |
| Pi thật chưa có flow | `NullFlow` → R1 luôn bị từ chối | main_pi | chặn | mới |

---

## 6. Bảng tham số

### 6.1 Lõi: `src/core/params.hpp` (mới hoặc đổi)

| Tên | Giá trị | Đơn vị | Nguồn | Ghi chú |
|---|---|---|---|---|
| `hover_thrust_guess` | 0.40 | — | [uoc_luong] | đổi từ 0.5, theo 4.6 |
| `motor_rpm_max` | 8300 | vòng/phút | [uoc_luong] | 920 KV × 11.1 V = 10 212 vòng/phút không tải; có tải cánh 1045 khoảng 80% → 8300. Đo bằng bàn đo lực đẩy |
| `motor_rpm_min` | 1000 | vòng/phút | [chua_biet] | mức thấp nhất FOC không cảm biến giữ được; đo bằng Motor Profiler |
| `button_mode` | 7 | — | [chua_biet] | R1, suy ra từ L1=6, L2=8, R2=9 (goal §7) |
| `flow_timeout_s` | 0.2 | s | [chon] | AT3 |
| `flow_quality_min` | 50 | 0..255 | [chua_biet] | ngưỡng SQUAL |
| `flow_min_range_m` | 0.08 | m | [uoc_luong] | tầm gần nhất PMW3901 (80 mm), theo datasheet |
| `flow_max_tilt_deg` | 35 | ° | [chon] | bằng `range_max_tilt_deg` |
| `flow_innov_gate_m_s` | 2.0 | m/s | [chon] | cộng thêm 3 count, xem 4.1 |
| `flow_count_rad` | 0.0021 | rad/count | [chua_biet] | độ phân giải cảm biến, chỉ dùng để nới cổng; phải bằng `flow.count_rad` của sim |
| `nav_tau_s` (τ_v) | 0.3 | s | [chua_biet] | |
| `acc_bias_max` | 1.0 | m/s² | [chon] | ≈ 6° sai tư thế |
| `vel_max_xy` | 2.0 | m/s | [chon] | TC7 |
| `pos_kp` | 1.0 | 1/s | [uoc_luong] | PSC_POSXY_P của ArduPilot |
| `vel_kp` | 2.0 | 1/s | [uoc_luong] | PSC_VELXY_P của ArduPilot |
| `vel_ki` | 0.5 | 1/s² | [chua_biet] | |
| `vel_i_limit` | 2.0 | m/s² | [chon] | |
| `acc_max_xy` | 4.9 | m/s² | [chon] | 26.5°, nhỏ hơn 30° |
| `brake_done_m_s` | 0.2 | m/s | [chon] | TC6 |
| `brake_max_s` | 3.0 | s | [chon] | |
| `mode_blend_s` | 0.5 | s | [chon] | TC9 |
| `tilt_slew_deg_s` | 30 | °/s | [chon] | TC9 |
| `max_tilt_sp_deg` | 30 | ° | [chon] | có sẵn, AT2 |
| PID tốc độ quay | như cũ | | [chua_biet] | có thể phải chỉnh lại vì trễ ESC (TC8 cho phép) |

### 6.2 Sim: `sim/models/quad_x450/params.yaml` (mới hoặc đổi)

| Tên | Giá trị | Đơn vị | Nguồn | Ghi chú |
|---|---|---|---|---|
| `battery` (thay LiPo 4S 3000) | 0.19, hộp 0.105×0.034×0.024 | kg, m | [uoc_luong] | RB6: 3S 2200 mAh, khoảng 0.19 kg |
| `battery_v_nominal` | 11.1 | V | [chon] | 3 × 3.7 V |
| `motor_kv` | 920 | vòng/phút/V | [chon] | nhãn motor 2212 |
| `rotor.diameter_m` | 0.254 | m | [chon] | cánh 1045 (10″) |
| `rotor.mass` | 0.012 | kg | [uoc_luong] | |
| `rotor.max_thrust_n` | 8.3 | N | [uoc_luong] | ≈ 850 g mỗi motor, mức thường gặp của 2212/920 KV + 1045 ở 3S. Chưa mở bảng hãng, phải đo |
| `rotor.max_rot_velocity` | 869.2 | rad/s | [uoc_luong] | = `motor_rpm_max` (kiểm khớp trong check.sh) |
| `rotor.time_constant_up/down` | 0.001 | s | [chon] | trễ thật nằm ở EscLag |
| `rotor.moment_constant` | 0.016 | m | [uoc_luong] | giữ nguyên |
| `rotor.rotor_drag_coefficient` | 8.06e-5 | N·s/rad·(m/s)⁻¹ | [uoc_luong] | mặc định X3 của Gazebo, chưa có số cho 1045 |
| `esc.tau_s` | 0.030 | s | [uoc_luong] | vòng tốc độ FOC của MCSDK; đo bằng Motor Profiler / bàn đo (khoảng có thể 0.02–0.06) |
| `body_drag.rho` | 1.20 | kg/m³ | [chon] | không khí 20 °C |
| `body_drag.cda_xy` | 0.04 | m² | [uoc_luong] | Cd ≈ 1 × mặt cắt ngang khung F450 + Pi + pin |
| `body_drag.cda_z` | 0.06 | m² | [uoc_luong] | mặt trên khung + tay |
| `flow.rate_hz` | 100 | Hz | [uoc_luong] | PMW3901 khoảng 121 khung/s, đọc 100 Hz |
| `flow.count_rad` | 0.0021 | rad/count | [chua_biet] | Hai cách hiểu: 4.2°/35 ≈ 0.0021 (hằng số `thetapix` của firmware Bitcraze theo trí nhớ, CHƯA mở để kiểm) hoặc FOV 42°/35 pixel ≈ 0.021 (thô gấp 10 lần). Chọn 0.0021; nếu là 0.021 thì nhiễu lượng tử ≈ 2 m/s mỗi mẫu ở 1 m, phải hạ tần số đọc hoặc tăng τ_v |
| `flow.noise_rad_s` | 0.05 | rad/s | [uoc_luong] | σ nhiễu trắng trên tốc độ ảnh |
| `flow.min_range_m` | 0.08 | m | [uoc_luong] | datasheet |
| `flow.max_range_m` | 4.0 | m | [chon] | bằng ToF |
| `flow.quality_ok` | 200 | 0..255 | [chon] | |
| `room_size_m` | 300 | m | [chon] | TC4 cần khoảng 66–90 m đường bay |
| khối lượng tổng (suy ra) | 1.358 | kg | [uoc_luong] | 1.498 − 0.33 + 0.19 |

---

## 7. Bảng truy vết

| ID | Khối / hàm | Trạng thái | Kiểm bằng |
|---|---|---|---|
| TC1 | PilotMapper (Mode 2 giữ nguyên), FSM, chế độ khởi động = Angle | mọi trạng thái | 13 kịch bản cũ + `mode_switch`; người dùng bay tay |
| TC2 | params.yaml, gen_model.py, `hover_thrust_guess`, `motor_rpm_max` | — | `sim/check.sh` (+ kiểm khớp RPM); `hover` thêm chấm ga hover 0.35–0.65 (cột `collective·cos`) |
| TC3 | `to_rpm`, `EscLag`, `GzWorld::write`, `Truth.rpm_*` | ARMED, KILL | `esc_step` |
| TC4 | `body_drag`, ApplyLinkWrench, rotor drag plugin | FLYING / Angle | `drag_tilt`; unit test `body_drag` |
| TC5 | NavEstimator, PositionController (Hold) | FLYING / PosHold | `pos_hold` |
| TC6 | PositionController (Move → Brake → Hold) | FLYING / PosHold | `pos_stop`; unit test chốt điểm giữ |
| TC7 | PositionController (Move), `vel_max_xy`, `limit_tilt` | FLYING / PosHold | `vel_track` |
| TC8 | toàn bộ, CSV 13 cột | — | `run_scenarios.sh` (13 cũ + 8 mới), `ctest` |
| TC9 | FSM (bắt sườn R1), `PositionController::reset`, giới hạn tốc độ đổi góc | FLYING Angle ↔ PosHold | `mode_switch`; unit test FSM |
| RB1 | `sim_models.*` ở `src/hal/gz/`; lõi chỉ có NavEstimator, PositionController, `motor_rpm` | — | build lõi không link gz (CMake target `drone_core` không có gz) |
| RB2 | FlightLoop chỉ nhận `ImuSource`, `RangeSource`, `FlowSource`; `Truth` chỉ đi vào Logger | — | lint: `grep -n "Truth\|truth" src/core/*.cpp` không có kết quả (chỉ có định nghĩa kiểu); unit test flow nhiễu |
| RB3 | NavEstimator, PositionController, FSM | 200 Hz | `bench_core` (mục 9) |
| RB4 | params.hpp, params.yaml, `hal.conf` sinh ra | — | `test_config` (mọi tên mới đọc được từ conf); review nhãn |
| RB5 | `to_rpm(const SafeCommand&, const Params&)` | — | `test_motor_rpm`; GzWorld chỉ gọi hàm này; check.sh kiểm khớp |
| RB6 | params.yaml `battery`, `rotor` | — | check.sh in khối lượng 1.36 kg |
| AT1 | FSM luật 1, SafetyGate, `to_rpm(0)` = 0 | mọi trạng thái | `kill` (thêm kiểm `rpm_cmd = 0` cùng chu kỳ) |
| AT2 | `acc_max_xy`, `limit_tilt` × 2 | PosHold | `vel_track` (max `hypot(roll_sp_cmd, pitch_sp_cmd)` ≤ 30°); unit test sai số vị trí 100 m |
| AT3 | `NavEstimator::estimate().valid`, FSM luật chế độ | PosHold → Angle | `flow_loss`, `flow_bad`; unit test FSM |
| AT4 | FSM luật cũ không đổi | — | `imu_loss`, `link_loss`, `range_loss`, `ceiling`, `motor_fail` |

---

## 8. Kịch bản Gazebo mới

Mọi kịch bản mới có phần mở đầu giống `hover`: arm lúc 2.5 s, cất cánh 4.0–5.3 s, khoảng 1 m, ổn định tới 8 s. Cột CSV: `t,lx,ly,rx,ry,arm,kill,connected,imu_ok,motor_fail,range_ok,r1,flow`. Một lần bấm R1 là `r1 = 1` trong 0.1 s.

| Tên | Cho | Đầu vào | Cách chấm (từ log) |
|---|---|---|---|
| `esc_step` | TC3, AT1 | Arm lúc 2.5 s (ARMED lúc 3.5 s: bước 0 → 1856 vòng/phút), KILL lúc 5.0 s (bước xuống 0). Không cất cánh | Với từng motor và từng bước: `t63` = lúc `rpm_true` qua `rpm0 + 0.63·(rpm1 − rpm0)` (nội suy tuyến tính giữa các mẫu 5 ms), tính từ `t` của đúng dòng log mà `rpm_cmd` đổi (lệch một dòng = −17%). PASS nếu `|t63 − esc_tau_s| ≤ 0.2·esc_tau_s`. Ở chu kỳ KILL: `rpm_cmd = 0` và `m0..3 = 0` |
| `drag_tilt` | TC4 | Giữ góc. 8.0–20.0 s: `ry = 0.525` (pitch −15° sau deadband). 20 s thả | `v = hypot(true_vx, true_vy)`. Hội tụ: `|v̄(18–20) − v̄(16–18)| / v̄ < 3%`. Khớp: `|v̄(18–20) − v_lim(θ̄)| ≤ 20%`, với `v_lim` tính theo 4.5 (có hệ số cos²θ cho lực cản rotor) từ params.yaml (dùng `gen_model.build`) và θ̄ = góc nghiêng thật trung bình 16–20 s. Độ cao vẫn giữ (±0.2 m) |
| `pos_hold` | TC5 | R1 lúc 8 s. 8–40 s không chạm cần | Gốc là vị trí thật ở chu kỳ `mode` vừa thành PosHold. PASS nếu `max hypot(Δx, Δy) ≤ 0.3 m` trong 30 s kế tiếp, `mode` luôn là PosHold, tư thế < 5° |
| `pos_stop` | TC6 | R1 lúc 8 s; 9–13 s `ry = 0.7625` (v_sp = 1.5 m/s); 13 s thả; tới 20 s | Điều kiện trước: `v̄(12–13)` = 1.5 ±0.2 m/s. Trục dọc = hướng v lúc thả. `s_stop` = max độ dời dọc trục sau khi thả ≤ 1.5 m. `s_back` = s_stop − min độ dời sau đỉnh ≤ 0.3 m |
| `vel_track` | TC7, AT2 | R1 lúc 8 s; 9–14 s `ry = 1`; 16–21 s `rx = 1`; 23–28 s `rx = ry = 0.7071` | Mỗi đoạn: tốc độ thật trung bình 2 s cuối trong 2.0 ±15%. Toàn bộ: `max hypot(roll_sp_cmd, pitch_sp_cmd) ≤ 30.0°` và nghiêng thật ≤ 30° |
| `mode_switch` | TC9, TC1 | R1 lúc 8 s (→ PosHold), 12 s (→ Angle), 16 s (→ PosHold, giữ R1 0.5 s: chỉ đổi 1 lần), 20 s (→ Angle). Cần ở giữa | `mode` đổi đúng ở chu kỳ có sườn R1 (4 lần, không hơn). Trong [t_sw − 0.1, t_sw + 1.0] s: `max |tilt_true − tilt_true(t_sw)| ≤ 5°`, `max |Δ roll/pitch_sp_cmd| / bước ≤ 30°/s × 5 ms`. stderr có "giữ vị trí (R1)" và "giữ góc (R1)" |
| `flow_loss` | AT3 | PosHold lúc 8 s. 12 s `flow = 0`. 13 s bấm R1 (phải bị từ chối). 14–15 s `ry = 0.525`. 17 s `flow = 1` | `mode` = Angle trong ≤ 0.2 + 0.01 + 0.005 s sau 12 s. stderr có "mất optical flow" và "từ chối giữ vị trí". `state` luôn FLYING. Nghiêng thật < 10° trong 12–14 s. Pitch thật ≤ −12° trong 14–15 s (phi công điều khiển được). < 2° lúc 16 s. Sau 17 s vẫn Angle |
| `flow_bad` | AT3 | Như `flow_loss` nhưng `flow = 2` (quality 0) | Như trên |

Unit test mới (offline, không cần Gazebo):
- `test_nav_estimator`:
  - quay thuần trên sàn đứng yên → v = 0;
  - tịnh tiến thuần → v đúng;
  - vòng `FlowSim` → `NavEstimator` cho ra vận tốc thật (khoá quy ước dấu ở hai đầu);
  - bias accel hội tụ;
  - quality thấp → hết hạn sau 0.2 s;
  - FlowSim trôi 0.05 m/s trong 30 s → sai số vị trí ≤ 0.1 m (không mẫu 1 count nào bị cổng bỏ).
- `test_position_controller`:
  - sai số 100 m → nghiêng ≤ 30°;
  - pha Brake → Hold chốt đúng chỗ;
  - reset bumpless: góc ra ở chu kỳ đầu lệch góc vào ≤ 5° khi đang trôi 0.3 m/s; sau 5 s lệch vị trí so với chỗ chốt ≤ 0.1 m;
  - cần hết → v_sp = 2.0.
- `test_flight_state_machine` thêm:
  - sườn R1;
  - từ chối;
  - fallback 0.2 s và lý do;
  - DISARMED → Angle;
  - KILL vẫn thắng.
- `test_motor_rpm`: STOP ở 0, min RPM, √t.
- `test_sim_models`:
  - EscLag đạt 63% ở τ;
  - dấu và độ lớn của `body_drag`;
  - FlowSim lượng tử hoá mang phần dư (tổng không trôi).

---

## 9. Chi phí CPU (RB3, Pi 4 Cortex-A72 1.5 GHz)

| Phần | Tần số | Phép tính / lần | Ước lượng trên Pi 4 |
|---|---|---|---|
| `NavEstimator::predict`: xoay f (q.rotate ≈ 30 flop), 2 trục × 6 flop, cộng dồn gyro | 200 Hz | ≈ 50 flop | ≈ 0.1 µs |
| `NavEstimator::correct`: dựng R, 1 phép chia, xoay, 2 trục | 100 Hz | ≈ 80 flop | ≈ 0.2 µs |
| `PositionController::update`: 2 × sin/cos(ψ), 2 × atan, 1 × cos, 3 × hypot/sqrt | 200 Hz | ≈ 10 hàm libm + 60 flop | ≈ 0.6–1 µs |
| FSM chế độ, `limit_tilt`, giới hạn tốc độ đổi góc, `to_rpm` (4 × sqrt, chạy trong HAL) | 200 Hz | ≈ 30 flop | ≈ 0.1 µs |
| **Tổng phần thêm vào lõi** | | | **≈ 1–2 µs, khoảng 1% ngân sách 0.2 ms** |

Không cấp phát động, không khoá, không chặn. Bằng chứng: `tests/unit/bench_core.cpp` chạy riêng phần thêm vào 10⁶ lần và in ns/chu kỳ. Trên PC ngưỡng là < 20 µs (để dư khoảng 10 lần so với Pi). Chạy trên Pi khi người dùng cho phép (ngoài phạm vi goal này).

---

## 10. Rủi ro

| # | Loại | Rủi ro | Cách giảm |
|---|---|---|---|
| R1 | đồng bộ / đúng đắn | Wrench persistent của ApplyLinkWrench có thể **cộng dồn** thay vì thay thế. Thứ tự xử lý `clear` và `persistent` trong một PreUpdate cũng chưa rõ. Nếu sai, lực cản tăng dần hoặc bằng 0 | Đo M1 trước khi code. Dự phòng: plugin hệ thống `sim/plugins/body_drag` (tính mỗi bước 1 ms). Kiến trúc lõi không đổi |
| R2 | đồng bộ | Lệnh motor, wrench (topic) và bước (service) đi các kênh khác nhau. `cmd_settle_us = 1000` có thể không đủ khi có thêm 2 message. Ngoài ra `wait_sample` chỉ chờ IMU, nên FlowSim và lực cản có thể đọc odometry cũ một bước | Log `drag` đã gửi và so với `drag` tính lại từ log; nếu lệch thì tăng settle. Trong `wait_sample`, chờ thêm tem odometry ≥ tem IMU |
| R3 | thời gian | Đo TC3 nhạy với mốc t0: lệch một dòng log (5 ms) là −17% ở τ = 30 ms. Bản thân EscLag chỉ sai khoảng 1 ms | Bộ chấm ghim t0 vào dòng có `rpm_cmd` đổi và nội suy `rpm_true`. Dự phòng không cần code: đặt `timeConstantUp/Down = esc_tau_s` trong plugin (lọc ở 1 kHz) và bỏ EscLag |
| R4 | an toàn / ổn định | Trễ ESC 30 ms làm mất khoảng 35–40° pha ở tần số cắt vòng tốc độ quay (khoảng 20–25 rad/s). 13 kịch bản cũ có thể vọt quá 20% | TC8 cho phép chỉnh tham số: giảm `rate_rp_kp`/`att_kp`, chạy lại `step_roll`/`step_pitch` trước tiên |
| R5 | đúng đắn | Quy ước dấu flow / hệ trục: twist odometry ở hệ thân hay world (M2), FLU → FRD | Unit test vòng FlowSim → NavEstimator. `check_model.py` thêm phép kiểm dấu twist |
| R6 | thời gian | Kịch bản dài hơn (30–40 s) và phòng 300 m: tổng thời gian chạy `run_scenarios` tăng khoảng 2 lần | Chấp nhận (ưu tiên cuối là tốc độ mô phỏng) |
| R7 | mất dữ liệu | Ring buffer Logger: thêm khoảng 45 cột, mỗi dòng dài khoảng 2 lần, có thể bị bỏ bản ghi | Đã có đếm `dropped`; bộ chấm FAIL nếu dropped > 0 |
| R8 | đúng đắn | Yaw trôi làm hệ L xoay. Mahony bay với Kp thấp làm sai tư thế, thành bias gia tốc | Ước lượng b̂. Sim không có từ trường nên trôi yaw chỉ do bias gyro còn lại, nhỏ trong 30 s |
| R9 | đồng bộ | Trên drone thật, PMW3901 có trễ nội và khoảng tích phân không khớp lưới IMU | Ngoài phạm vi. `FlowSample.dt` và cộng dồn gyro theo khoảng đã sẵn chỗ để thêm bù trễ |
| R10 | an toàn | Hai luật chế độ (R1 và AT3) cùng ghi `reason_` với luật trạng thái | Chế độ đặt sau luật trạng thái nên lý do an toàn (FAULT/KILL) return sớm, không bị ghi đè |

---

## 11. Cần đo

Chia làm hai loại: loại có thể làm đổi kiến trúc (làm trên PC, trước khi code) và loại chỉ đổi số.

| # | Đo gì | Vì sao | Làm đổi kiến trúc? | Cách đo |
|---|---|---|---|---|
| M1 | ApplyLinkWrench gz-sim 8.15: gửi `wrench/clear` rồi `wrench/persistent` mỗi 5 ms thì lực có **thay thế** không, hay cộng dồn hoặc lỡ một bước? | R1 | **Có**: nếu không được thì chuyển sang plugin `body_drag` riêng | Script PC theo kiểu `check_model.py`: thả drone (motor tắt) trên sàn trơn, gửi lực 1 N theo x mỗi 5 ms trong 2 s, kiểm a = 1/m (không tăng dần) |
| M2 | Twist của OdometryPublisher ở hệ thân hay world | dấu FlowSim, BodyDrag | Không | Cùng script: quay yaw 90° rồi đẩy theo x world |
| M3 | Topic `motor_speed/<i>` báo rad/s thật hay đã chia `rotorVelocitySlowdownSim` (10)? Lực cản rotor dùng ω nào? | TC3, TC4 | Không | So lệnh và giá trị đọc ở trạng thái ổn định |
| M4 | Lực đẩy tối đa và RPM tối đa của 2212/920 KV + 1045 ở 3S | TC2 (đang 8.3 N, 8300 vòng/phút) | Không | Bàn đo lực đẩy (người dùng, sau này, phải tháo/gắn an toàn) |
| M5 | `esc_tau_s` thật | TC3 | Không | Motor Profiler / bước RPM trên bàn |
| M6 | CdA thân, nhiễu và quality PMW3901 thật | TC4, TC5 | Không | Sau khi có phần cứng |
| M7 | Độ phân giải PMW3901 (rad/count): 0.0021 hay 0.021 | TC5–TC7, cổng 4.1 | Không đổi kiến trúc, nhưng đổi τ_v / tần số đọc | Mở mã nguồn firmware Bitcraze (`mm_flow.c`, `thetapix`) hoặc datasheet; sau này đo bằng cách dịch tay một quãng biết trước |

---

## 12. Danh sách file đụng tới (để lập kế hoạch)

Mới:
- `src/core/nav_estimator.{hpp,cpp}`
- `src/core/position_controller.{hpp,cpp}`
- `src/core/motor_rpm.{hpp,cpp}`
- `src/hal/gz/sim_models.{hpp,cpp}`
- `src/hal/fake/null_flow.hpp`
- `tests/unit/test_nav_estimator.cpp`, `test_position_controller.cpp`, `test_motor_rpm.cpp`, `test_sim_models.cpp`, `bench_core.cpp`
- 8 file CSV kịch bản, cùng 8 hàm chấm trong `run_scenarios.py`

Sửa:
- `math.hpp`, `types.hpp`, `params.hpp`
- `pilot_mapper.cpp`, `flight_state_machine.{hpp,cpp}`, `flight_loop.{hpp,cpp}`
- `interfaces.hpp`, `gz_world.{hpp,cpp}`
- `main_sim.cpp`, `main_pi.cpp`, `logger.cpp`
- `scripted_pilot.{hpp,cpp}`, 13 CSV cũ (thêm 2 cột)
- `params.yaml`, `gen_model.py` (pin 3S, cánh 1045, plugin ApplyLinkWrench, `hal.conf`, sàn 300 m)
- `check_model.py` (kiểm khớp RPM, dấu twist)
- `check_hover` (ga hover), `check_kill` (rpm_cmd)
- `CMakeLists.txt`

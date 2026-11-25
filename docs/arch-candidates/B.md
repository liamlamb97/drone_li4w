---
tags: [ung-vien, drone_li4w, loai]
---
# Ứng viên B: bộ lọc Kalman ngang + vật lý nằm trong Gazebo

Đáp ứng: [[TC1]] [[TC2]] [[TC3]] [[TC4]] [[TC5]] [[TC6]] [[TC7]] [[TC8]] [[TC9]] [[RB1]] [[RB2]] [[RB3]] [[RB4]] [[RB5]] [[RB6]] [[AT1]] [[AT2]] [[AT3]] [[AT4]]

Nguồn: [[goal]]. Ngày 2026-11-25, nhánh `bs/sim-v2`. Chỉ thiết kế, chưa có code.

## 0. Tóm tắt phương án

| Việc | Chọn | Lý do ngắn |
|---|---|---|
| Ước lượng vận tốc/vị trí ngang | `PositionEstimator`: Kalman tuyến tính, 2 trục NED độc lập, mỗi trục 3 trạng thái (vị trí, vận tốc, bias accel). Dự đoán bằng accel xoay sang NED, đo bằng vận tốc từ flow, có cổng loại ngoại lai và cờ hợp lệ | Có bias accel và phương sai để cổng loại ngoại lai có nghĩa (NIS). Chi phí vài µs |
| Điều khiển | `PositionController` riêng: vị trí P, vận tốc PI chống windup, cộng feed-forward lực cản, ra góc đặt trong khung heading, kẹp nghiêng tổng | Tách khỏi `FlightLoop`, test được bằng số mà không cần Gazebo |
| Trễ ESC | Dùng chính plugin `MulticopterMotorModel` có sẵn: đặt `timeConstantUp = timeConstantDown = esc_tau_s`. Không viết plugin mới | Plugin đã lọc bậc 1 trong vòng 1 kHz. Viết lại là thêm code mà không thêm vật lý |
| Lực cản thân | Plugin gz-sim mới `drone::BodyDrag` (C++, khoảng 60 dòng) gắn vào model, áp lực `F = -(k1 + k2·\|v\|)·v` ở 1 kHz | Không có plugin sẵn nào cản theo vận tốc (xem mục 1.2). Vật lý nằm trong world nên `sim/run.sh` có GUI cũng thấy |
| Optical flow giả | Lớp thuần `FlowSensorModel` (không include gz) trong `src/hal/gz/`, `GzWorld` gọi nó. Không làm plugin | Test đơn vị được không cần Gazebo; flow cần `Truth` và nhiễu có hạt giống, vốn đã ở HAL |
| Thrust → RPM (RB5) | Hàm `thrust_to_rpm` ở `src/core/motor_map.hpp`, gọi trong `SafetyGate` để `SafeCommand` mang cả `thrust()` lẫn `rpm()`. Sink nào (Gazebo, CAN) cũng chỉ đọc `rpm()` | Chỉ một nơi tính; sink không thể tự tính khác |
| Chế độ | `FlightMode {Angle, PosHold}` là trạng thái con của `FLYING` trong `FlightStateMachine`. Mặc định `Angle` | Mọi luật an toàn (KILL, FAULT, LANDING) đã nằm ở FSM, thêm chế độ vào đó thì không có đường vòng |
| Ràng buộc góc (AT2) | Kẹp nghiêng tổng nằm trong `AttitudeController`, là cửa duy nhất tới vòng góc | Dù lệnh góc đến từ tay cầm hay bộ giữ vị trí đều bị kẹp |

## 1. Phương án và lý do

### 1.1 Điều chỉnh so với hướng được giao

Hướng B nói "plugin gz cho cả lực cản và trễ ESC". Sau khi đọc `gen_model.py`: `MulticopterMotorModel` đã có `timeConstantUp/Down` và đã chạy trong vòng 1 kHz, đã xuất `motor_speed/<i>`. Nên **trễ ESC không cần plugin mới**, chỉ đổi số trong `params.yaml` và đưa `esc_tau_s` thành một khoá duy nhất. Plugin mới chỉ cho lực cản thân.

### 1.2 Vì sao cần plugin cho lực cản, và đường lui

Không có plugin có sẵn nào cản theo vận tốc. `apply-link-wrench-system` chỉ áp lực do một topic gửi. `rotor_drag_coefficient` đã có trong `MulticopterMotorModel` nhưng chỉ cản theo ω của rotor, quá nhỏ và không có phần quadratic của thân. Nếu SDF `<velocity_decay>` được gz-sim 8 áp dụng thì chỉ cho lực cản tuyến tính, và chưa kiểm (xem mục 8, đo 2).

Đường lui nếu plugin không build được trên ROS vendor (rủi ro R2): `GzWorld::write()` gọi thêm `apply-link-wrench` mỗi chu kỳ IMU với `F = -(k1 + k2·|v|)·v` lấy từ odometry. Cùng công thức, chỉ khác là tính ở 200 Hz với vận tốc cũ 5 ms (chấp nhận được: hằng số thời gian cản khoảng 1.2 s). Coder chỉ chuyển sang đường lui khi thử build thất bại, và ghi lý do vào `docs/`.

## 2. Hợp đồng giữa các khối

Quy ước: thân FRD, đất NED (x = Bắc, y = Đông, z = xuống), SI. "Khung heading" là khung phẳng xoay theo yaw: x tiến, y phải. Vận tốc và vị trí ngang lưu ở NED, chuyển sang khung heading chỉ ở `PositionController`.

### 2.1 `src/core/math.hpp` và `types.hpp` (thêm)

```cpp
struct Vec2 {                      // math.hpp
  double x = 0, y = 0;
  Vec2 operator+(const Vec2&) const; Vec2 operator-(const Vec2&) const;
  Vec2 operator*(double) const;
  double norm() const;
  bool finite() const;
};
// Quay Vec2 theo góc a (rad): (x cos a - y sin a, x sin a + y cos a).
Vec2 rotate(const Vec2& v, double a);

// types.hpp
// Một lần đo optical flow nhìn xuống (kiểu PMW3901), ĐÃ đổi sang rad/s và hệ thân FRD
// bởi HAL. Chưa bù gyro. Quy ước dấu cố định (xem 4.1):
//   rate.x =  v_bx / r + ω_y      rate.y = v_by / r - ω_x
// với v_b là vận tốc thân so với mặt đất, r là khoảng cách tới mặt đất dọc trục z thân.
struct FlowSample {
  double t = 0;          // s, theo Clock, lúc kết thúc khoảng tích phân
  double dt_s = 0;       // s, độ dài khoảng tích phân
  Vec2 rate;             // rad/s, trung bình trong dt_s
  uint8_t quality = 0;   // 0..255 (SQUAL của PMW3901)
};

enum class FlightMode : uint8_t { Angle, PosHold };

enum class ModeReason : uint8_t {   // ghi vào log theo từng sự kiện
  None, Boot, PilotToPosHold, PilotToAngle, FlowLost,
  RefusedNoFlow, LeftFlying, Landing
};

enum class FlowReject : uint8_t { None, Quality, Range, Tilt, GyroRate, Gate, NoAlt };

struct PosEstimate {
  Vec2 p;             // m, NED (x Bắc, y Đông). Gốc = lúc reset. Chỉ có từ tích phân vận tốc nên trôi chậm
  Vec2 v;             // m/s, NED
  Vec2 bias;          // m/s^2, bias accel đã học, NED
  double sigma_v = 0; // m/s, độ lệch chuẩn vận tốc (căn của P_vv lớn nhất của hai trục)
  double age_s = 1e9; // s, từ lần cập nhật flow được chấp nhận gần nhất
  bool valid = false; // age_s <= flow_timeout_s && sigma_v <= flow_sigma_v_max && đã nhận đủ flow_min_updates
};

// PilotCmd (thêm hai trường, không đổi trường cũ nên test cũ vẫn chạy)
struct PilotCmd {
  /* ... như cũ ... */
  Vec2 stick_h;             // -1..1 khung heading: x = tiến (cần phải đẩy lên), y = phải; |stick_h| <= 1
  bool mode_button = false; // R1 đang bấm (mức, không phải cạnh)
};

// Truth (thêm; drone thật: NaN)
struct Truth {
  Euler att{NAN, NAN, NAN};
  double alt = NAN;
  Vec3 pos{NAN, NAN, NAN};          // m, NED, gốc = chỗ spawn
  Vec3 vel{NAN, NAN, NAN};          // m/s, NED
  std::array<double, kMotors> rpm{NAN, NAN, NAN, NAN};  // RPM thật của rotor, từ motor_speed/<i>
};
```

### 2.2 `src/core/motor_map.hpp` (mới, RB5)

```cpp
using MotorRpm = std::array<double, kMotors>;   // vòng/phút, >= 0

// ω = ω_max·sqrt(t): thrust = k_f·ω² nên t = (ω/ω_max)². t kẹp về [0, 1].
// Đây là đường đổi DUY NHẤT từ lực đẩy chuẩn hoá sang lệnh RPM, dùng cho cả sim lẫn ESC thật (6e).
double thrust_to_rpm(double thrust_norm, const Params& p);   // = p.motor_rpm_max * sqrt(clamp(t,0,1))
double rpm_to_thrust(double rpm, const Params& p);           // nghịch đảo, dùng cho test và log
inline double rpm_to_rad_s(double rpm) { return rpm * (2.0 * kPi / 60.0); }
```

`SafeCommand` thêm `const MotorRpm& rpm() const`. `SafetyGate::apply` tính `rpm` từ `thrust` đã kẹp bằng `thrust_to_rpm`; `all_off()` trả `rpm = 0`. `MotorSink::write(const SafeCommand&)` giữ nguyên chữ ký. `GzWorld::write` bỏ `omega_max` và `std::sqrt`, chỉ đọc `cmd.rpm()` rồi nhân `rpm_to_rad_s`. Bước 6e viết `CanMotorSink` cũng chỉ đọc `cmd.rpm()`.

Lưu ý: `docs/requirements.md` mục "Lệnh xuống ESC: Tốc độ quay (RPM)" chỉ chốt đơn vị, **chưa có công thức** thrust → RPM (và "mục 2" của file đó chỉ là chọn bitrate CAN). Công thức `ω = ω_max·√t` trên đây là đề xuất của thiết kế này, cần người dùng duyệt trước khi dùng cho 6e.

### 2.3 `src/hal/interfaces.hpp` (thêm)

```cpp
class FlowSource {
 public:
  virtual ~FlowSource() = default;
  // Không chặn. Mẫu mới kể từ lần gọi trước, nullopt nếu chưa có.
  // Tên khác `poll()` có chủ ý: GzWorld kế thừa cả RangeSource lẫn FlowSource,
  // hai hàm cùng tên khác kiểu trả về sẽ đụng nhau.
  virtual std::optional<FlowSample> poll_flow() = 0;
};
```

Bản thật trên Pi: `NullFlowSource` (luôn `nullopt`), nên PosHold bị từ chối trên Pi cho tới khi có driver PMW3901 (ngoài phạm vi). Bản test: `ScriptedFlow` trong `tests/unit`.

`FlightLoop` đổi hàm tạo: `FlightLoop(p, imu, range, flow, pilot, motors, clock)`.

### 2.4 `PositionEstimator` (`src/core/position_estimator.{hpp,cpp}`, mới)

Chủ sở hữu trạng thái: `FlightLoop`. Reset khi `DISARMED → ARMED`.

```cpp
class PositionEstimator {
 public:
  explicit PositionEstimator(const Params& p);
  // Mỗi chu kỳ IMU hợp lệ. q: thân → NED, accel: lực riêng FRD, rates: gyro đã trừ bias (rad/s, FRD).
  // Cũng cộng dồn rates để trung bình trong khoảng tích phân của flow.
  void predict(const Quat& q, const Vec3& accel, const Vec3& rates, double dt);
  // Mỗi mẫu flow. alt phải valid, nếu không trả NoAlt.
  FlowReject correct(const FlowSample& s, const Quat& q, const AltEstimate& alt);
  PosEstimate estimate(double now) const;
  Vec2 last_flow_velocity() const { return v_meas_; }   // NED, để log
  double last_nis() const { return nis_; }
  void reset();
 private:
  struct Axis { double p, v, b; double P[3][3]; };       // P đối xứng, lưu 6 số
  Axis ax_[2];                                            // 0 = Bắc, 1 = Đông
  Vec2 gyro_sum_; double gyro_sum_t_ = 0;
  Vec2 v_meas_; double nis_ = 0, last_accept_t_ = -1;
  int accepted_ = 0, gate_run_ = 0;
};
```

Chi tiết `correct` ở mục 4.1. `valid` hết hạn đúng `flow_timeout_s` (0.2 s) sau mẫu được chấp nhận cuối. Đây là **bộ đếm duy nhất** của AT3; FSM không đếm lần nữa.

### 2.5 `PositionController` (`src/core/position_controller.{hpp,cpp}`, mới)

Chủ sở hữu trạng thái: `FlightLoop`. Chỉ được gọi khi `mode == PosHold` và `state == Flying`.

```cpp
struct AttSp { double roll = 0, pitch = 0; };            // rad, FRD (pitch âm = chúi mũi = tiến)

enum class PosPhase : uint8_t { Track, Brake, Hold };

struct PosCtlInput {
  Vec2 stick_h;            // PilotCmd::stick_h
  const PosEstimate& est;
  double yaw;              // rad, từ Estimator
  double dt;               // s
};
struct PosCtlOutput {
  AttSp att;               // đã kẹp pos_tilt_max_deg và slew; AttitudeController còn kẹp lần cuối
  Vec2 v_sp, a_sp;         // NED, để log
  PosPhase phase;
  bool tilt_limited;
};

class PositionController {
 public:
  explicit PositionController(const Params& p);
  // Vào PosHold không giật: p_sp = p, v_sp = v, tích phân sao cho đầu ra đầu tiên = góc đang đặt.
  void engage(const PosEstimate& est, double yaw, const AttSp& current_sp);
  PosCtlOutput update(const PosCtlInput& in);
};

// Hãm chuyển chế độ: giới hạn tốc độ đổi góc đặt trong mode_blend_s sau khi đổi chế độ (cả hai chiều).
class SetpointBlender {
 public:
  explicit SetpointBlender(const Params& p);
  void start(const AttSp& last_sent);
  AttSp apply(const AttSp& wanted, double dt);          // trả wanted khi hết mode_blend_s
};
```

`AttitudeController` thêm hàm tĩnh dùng chung:

```cpp
static AttSp AttitudeController::limit_tilt_total(const AttSp& sp, double max_tilt_rad);  // co cả hai trục theo tỉ lệ
```
`FlightLoop` luôn gọi hàm này với `deg2rad(p.max_tilt_sp_deg)` ngay trước `att_ctl_.update` (AT2).

### 2.6 `PilotMapper`

Chỉ thêm đầu ra: `stick_h = {-axis_pitch_n, axis_roll_n}` co về đĩa đơn vị (cùng cách hypot đang dùng cho góc); `mode_button = raw.button(p.button_mode)`. Vẫn không có trạng thái. `roll_sp`/`pitch_sp` giữ nguyên cho chế độ `Angle`. Cần phải = vận tốc: `PositionController` nhân `stick_h` với `vel_max_m_s`.

### 2.7 `FlightStateMachine`

```cpp
struct FsmInput { /* như cũ */ bool pos_valid = false; };   // PosEstimate::valid

class FlightStateMachine {
 public:
  FlightMode mode() const;
  ModeReason mode_event() const;       // chỉ khác None đúng ở chu kỳ vừa xảy ra
  const std::string& mode_reason_text() const;
  /* ... */
};
```

Luật mới (sau khi KILL và lỗi an toàn đã xử lý, trong `case Flying`):

1. Cạnh lên của `pilot.mode_button` (cần mất một chu kỳ thả mới tính lần sau, giống `arm_gesture`):
   - `Angle` và `pos_valid` thì `PosHold`, `PilotToPosHold`.
   - `Angle` và không `pos_valid` thì ở lại `Angle`, `RefusedNoFlow`, log lý do.
   - `PosHold` thì `Angle`, `PilotToAngle`.
2. `PosHold` mà `!pos_valid` thì `Angle`, `FlowLost` ngay chu kỳ đó. (0.2 s đã nằm trong `PositionEstimator`.)
3. Rời `FLYING` (sang `LANDING`, `ARMED`, `FAULT`, `DISARMED`) thì `mode = Angle`, `LeftFlying`/`Landing`.
4. `LANDING` luôn là `Angle` với góc đặt 0 như hiện nay (giữ nguyên hành vi `link_loss`, `range_loss`). Lấy lại điều khiển từ `LANDING` quay về `FLYING` ở `Angle`; phi công phải bấm R1 lại.
5. Khởi động và mỗi lần arm: `Angle`, `Boot`.

Mất flow không bao giờ tự quay lại `PosHold`: phải bấm R1 và `pos_valid`.

### 2.8 `FlightLoop::step()`: chỗ đổi

Vẫn một chu kỳ 200 Hz, vẫn một chỗ chặn (`wait_sample`). Thêm:

- Sau `estimator_.update(...)`: `pos_est_.predict(q, accel, rates, dt)`.
- Cạnh `range_.poll()`: `if (auto f = flow_.poll_flow()) r.flow_reject = pos_est_.correct(*f, q, alt)`; `r.flow_new = true`.
- `r.pos = pos_est_.estimate(r.t)`; `FsmInput.pos_valid = r.pos.valid`.
- Khi `fsm_.mode()` đổi: `PosHold` thì `pos_ctl_.engage(...)` và `blender_.start(last_sent_sp_)`; về `Angle` thì `blender_.start(last_sent_sp_)`.
- Chọn góc đặt khi `FLYING`: `PosHold` thì `pos_ctl_.update(...).att`; `Angle` thì `{pilot.roll_sp, pilot.pitch_sp}`. Sau đó `blender_.apply`, `limit_tilt_total`, ghi `r.att_sp`, rồi `att_ctl_.update` như cũ. `LANDING`: góc đặt 0 như cũ.
- Độ cao, vòng tốc độ góc, mixer, `SafetyGate` giữ nguyên.

### 2.9 `CycleRecord` và `Logger` (thêm cột ở cuối, để bộ chấm cũ đọc theo tên không hỏng)

| Trường `CycleRecord` | Cột CSV | Đơn vị | Dùng để chấm |
|---|---|---|---|
| `mode` | `mode` (0 Angle, 1 PosHold) | | TC9, AT3 |
| `mode_event` (`ModeReason`) | `mode_event` (số) | | TC9, AT3 |
| `pos.valid`, `pos.age_s` | `pos_valid`, `pos_age` | s | AT3 |
| `pos.p`, `pos.v`, `pos.bias` | `pos_x,pos_y,pos_vx,pos_vy,pos_bx,pos_by` | m, m/s, m/s² | TC5 (so với thật) |
| `flow_new`, `flow_reject`, `v_flow` (NED), `nis` | `flow_new,flow_rej,vflow_x,vflow_y,nis` | | chẩn đoán cổng |
| `v_sp`, `a_sp`, `pos_phase` | `vsp_x,vsp_y,asp_x,asp_y,phase` | m/s, m/s² | TC6, TC7 |
| `att_sp` (góc đặt cuối cùng đưa vào `AttitudeController`) | `att_sp_roll,att_sp_pitch` | rad | TC9, AT2 |
| `rpm_cmd[4]` (từ `SafeCommand::rpm()`) | `rpm_cmd0..3` | rpm | TC3 |
| `Truth::pos`, `Truth::vel` | `true_x,true_y,true_z,true_vx,true_vy,true_vz` | m, m/s | TC4–TC7 |
| `Truth::rpm` | `rpm0..3` | rpm | TC3 |

`Truth` chỉ đi vào `Logger`, không bao giờ vào `FlightLoop` (RB2 giữ bằng kiểu: `FlightLoop` không nhận `Truth`, `ScriptedPilot` chỉ nhận `Clock`).

### 2.10 HAL Gazebo (`src/hal/gz/`)

```cpp
// flow_sensor_model.hpp: thuần, không include gz. Test được ở mọi nơi.
struct FlowModelParams {
  double period_s, latency_s, noise_rad_s, bias_rad_s, scale_err, rad_per_count;
  double range_min_m, range_max_m, max_gyro_rad_s;
};
struct FlowTruth { Vec3 v_ned; Quat q_nb; Vec3 omega_b; double ground_dist_m; };  // omega_b: gyro THẬT (không nhiễu)
class FlowSensorModel {
 public:
  FlowSensorModel(const FlowModelParams&, uint32_t seed);
  void accumulate(const FlowTruth& truth, double dt);       // gọi mỗi mẫu odometry (200 Hz)
  void set_fault(int mode);                                  // 0 tốt, 1 im lặng, 2 rác, 3 chất lượng thấp
  std::optional<FlowSample> poll(double sim_time);           // trả mẫu khi đủ chu kỳ và đủ trễ
};
```

`GzWorld`:
- kế thừa thêm `FlowSource`; `poll_flow()` gọi `FlowSensorModel::poll(sim_time_)`.
- `on_odom` đổi: lấy `twist` và vị trí, đưa vào `Truth::pos/vel`, và gọi `flow_model_.accumulate(...)`.
- Subscribe `motor_speed/<i>` vào `Truth::rpm`.
- `set_flow_fault(int)`.
- `wait_sample` chờ thêm mốc odometry có tem `>=` tem IMU (cả hai 200 Hz, cùng lưới 5 ms) để flow và `Truth` đúng thời điểm với mẫu IMU. `motor_speed` không có tem đáng tin, nên chấp nhận lệch tối đa 1 ms (xem R4).

### 2.11 Plugin `drone::BodyDrag` (`sim/plugins/body_drag/`)

```cpp
class BodyDrag : public gz::sim::System,
                 public gz::sim::ISystemConfigure,
                 public gz::sim::ISystemPreUpdate {
  void Configure(const Entity&, const std::shared_ptr<const sdf::Element>&,
                 EntityComponentManager&, EventManager&) override;   // đọc <link_name>, <linear_n_s_per_m>, <quadratic_n_s2_per_m2>
  void PreUpdate(const UpdateInfo&, EntityComponentManager&) override; // if(paused) return; Link::AddWorldForce(-(k1+k2|v|)v)
};
GZ_ADD_PLUGIN(BodyDrag, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(BodyDrag, "drone::BodyDrag")
```
Lần `PreUpdate` đầu: `Link::EnableVelocityChecks(ecm, true)`. Vận tốc lấy `Link::WorldLinearVelocity(ecm)`. `MulticopterMotorModel` đã chạy ở `PreUpdate` với kiểm `paused` và đang chạy tốt dưới kiểu bước tất định của `GzWorld::step`, nên plugin này chạy cùng cách.

Tích hợp build: `sim/plugins/CMakeLists.txt` thêm **trước** dòng `add_compile_options(... -Werror ...)` để plugin không bị cờ cảnh báo nghiêm của lõi; `sim/server.sh`, `sim/run.sh`, `check_model.py` đặt `GZ_SIM_SYSTEM_PLUGIN_PATH=$PWD/build/plugins`; `sim/check.sh` và `run_scenarios.sh` gọi `cmake --build build --target drone_body_drag` trước.

### 2.12 Tham số mô hình `params.yaml` và `gen_model.py`

`gen_model.py` đọc thêm: `esc_tau_s` (ghi vào cả `timeConstantUp` và `timeConstantDown`), `drag.linear`, `drag.quadratic` (sinh thẻ `<plugin filename="drone_body_drag" name="drone::BodyDrag">`), `flow.*` (không vào SDF, chỉ để `drone_sim` đọc qua file `build/sim_flow.conf` hoặc `GzOptions`). `rotor.max_rot_velocity` đổi thành `rotor.max_rpm`, và `check_model.py` thêm kiểm: giá trị này **bằng** `motor_rpm_max` mặc định trong `src/core/params.hpp` (đọc bằng regex). Hai nơi giữ một con số, nhưng bị khóa bằng kiểm tra, không bằng trí nhớ.

## 3. Sơ đồ

### 3.1 Kiến trúc tổng thể

```mermaid
flowchart LR
  subgraph GZ["Gazebo server (vật lý 1 kHz)"]
    PHY["Physics DART<br/>bước 1 ms, dừng, drone_sim điều bước"]
    MOT["MulticopterMotorModel x4<br/>trễ ESC: tau = esc_tau_s<br/>(plugin có sẵn)"]
    DRAG["drone::BodyDrag<br/>F = -(k1 + k2·|v|)·v<br/>(plugin MỚI)"]
    IMUS["Cảm biến IMU 200 Hz"]
    ODO["OdometryPublisher 200 Hz"]
  end
  subgraph HAL["HAL Gazebo (src/hal/gz)"]
    GW["GzWorld<br/>ImuSource, RangeSource, FlowSource,<br/>MotorSink, Clock"]
    FM["FlowSensorModel (thuần)<br/>flow thật + nhiễu + trễ + SQUAL"]
    RNG["ToF giả (có sẵn)"]
  end
  subgraph CORE["Lõi (src/core, thuần)"]
    FL["FlightLoop 200 Hz"]
    PE["PositionEstimator<br/>Kalman 2x(p, v, b)"]
    PC["PositionController"]
    FSM["FlightStateMachine<br/>+ FlightMode"]
    SG["SafetyGate → SafeCommand<br/>thrust() + rpm()"]
    MM["motor_map: thrust_to_rpm"]
  end
  subgraph APP["App và chấm"]
    MS["main_sim + ScriptedPilot"]
    LG["Logger CSV"]
    PY["run_scenarios.py"]
  end
  PHY --- MOT
  PHY --- DRAG
  PHY --> IMUS
  PHY --> ODO
  IMUS -->|"IMU"| GW
  ODO -->|"pose, twist (sự thật)"| GW
  GW --> FM
  FM -->|"FlowSample"| GW
  GW -->|"ImuSample, RangeSample, FlowSample"| FL
  FL --> PE
  FL --> PC
  FL --> FSM
  FL --> SG
  SG --> MM
  SG -->|"rpm()"| GW
  GW -->|"Actuators (rad/s)"| MOT
  MS -->|"RawPilot"| FL
  FL -->|"CycleRecord"| LG
  GW -->|"Truth: chỉ vào log"| LG
  LG --> PY
```

### 3.2 Vòng lặp chính

```mermaid
flowchart TD
  A["wait_sample IMU 200 Hz"] --> B{"mẫu IMU hợp lệ?"}
  B -->|"không"| B2["giữ lệnh cũ, đếm lỗi IMU"]
  B -->|"có"| C["Estimator.update, AltitudeEstimator.predict,<br/>PositionEstimator.predict"]
  B2 --> D
  C --> D["range.poll → alt.correct<br/>flow.poll_flow → pos.correct (cổng NIS)"]
  D --> E["PilotMapper.update<br/>(climb, góc, stick_h, mode_button)"]
  E --> F["FlightStateMachine.update<br/>(KILL, lỗi, mode, pos_valid)"]
  F --> G{"FLYING?"}
  G -->|"không (DISARMED/ARMED/FAULT)"| Z["SafetyGate"]
  G -->|"LANDING"| L["góc đặt 0, hạ đều hoặc hở vòng"]
  G -->|"FLYING"| H{"mode"}
  H -->|"Angle"| I["góc đặt = roll_sp, pitch_sp của cần"]
  H -->|"PosHold"| J["PositionController.update<br/>→ góc đặt"]
  I --> K["SetpointBlender → limit_tilt_total (AT2)"]
  J --> K
  L --> K
  K --> M["AttitudeController → RateController<br/>AltitudeController → collective"]
  M --> N["Mixer → thrust[4]"]
  N --> Z
  Z --> Y["SafeCommand: thrust, rpm = thrust_to_rpm"]
  Y --> W["MotorSink.write → Gazebo / CAN"]
  W --> R["CycleRecord → Logger"]
```

### 3.3 State machine (FSM có chế độ)

```mermaid
stateDiagram-v2
  [*] --> DISARMED
  DISARMED --> ARMED: "arm L2+R2 giữ 1 s, mode = Angle"
  ARMED --> DISARMED: "disarm / mất tay cầm / 5 s"
  ARMED --> FLYING: "cần trái lên > 0.5, vào ở Angle"
  state FLYING {
    [*] --> ANGLE
    ANGLE --> POSHOLD: "R1 và pos_valid"
    ANGLE --> ANGLE: "R1 mà flow không hợp lệ: từ chối, ghi log"
    POSHOLD --> ANGLE: "R1"
    POSHOLD --> ANGLE: "flow mất hoặc không hợp lệ hơn 0.2 s (AT3)"
  }
  FLYING --> LANDING: "mất tay cầm / mất độ cao, ép Angle"
  LANDING --> FLYING: "phi công lấy lại, ở Angle"
  LANDING --> DISARMED: "chạm đất / hết giờ"
  FLYING --> ARMED: "đã đáp"
  FLYING --> DISARMED: "KILL"
  LANDING --> DISARMED: "KILL"
  ARMED --> DISARMED: "KILL"
  FLYING --> FAULT: "IMU, vòng lặp, nghiêng quá 60°"
  LANDING --> FAULT: "IMU, vòng lặp, nghiêng quá 60°"
  FAULT --> DISARMED: "xác nhận lỗi"
```

## 4. Công thức lõi

### 4.1 Flow → vận tốc ngang NED

Mô hình cảm biến ở HAL (dấu đã chọn để `v = r·(rate − quay)` nhìn sạch): điểm mặt đất dưới camera ở `P = (0, 0, r)` trong thân. Vận tốc tương đối `Ṗ = −v_b − ω × P`, nên tốc độ góc quan sát là `−v_bx/r − ω_y` và `−v_by/r + ω_x`; đổi dấu cả hai theo quy ước của `FlowSample`:

```
rate.x =  v_bx / r + ω_y          rate.y = v_by / r − ω_x        [rad/s]
r      = (h + range_offset_m) / cos(nghiêng)                     [m]  (h: AltitudeEstimator, không dùng ToF thô)
```

Lõi, mỗi mẫu flow (ω̄ = trung bình gyro đã trừ bias trong `dt_s`):

```
v_bx = r·(rate.x − ω̄_y)         v_by = r·(rate.y + ω̄_x)         [m/s, thân]
v_d  = −vz_lên                                                   [m/s, thành phần xuống, từ AltitudeEstimator]
R_bn = Rᵀ(q)  (đất → thân), M = R_bn[0..1][0..1] (khối 2×2 trên-trái), c = R_bn[0..1][2]
[v_N, v_E]ᵀ = M⁻¹·( [v_bx, v_by]ᵀ − c·v_d )                      [m/s, NED]
```
Giải đúng `v_n = R_nb·v_b` mà không cần giả định `v_bz`: thành phần đứng đã biết từ ToF/accel nên trừ trước. Bỏ bước này, leo 1 m/s ở nghiêng 30° sai 0.5 m/s.

Nhiễu: `σ_v² = (r·flow_noise_rad_s)² + flow_noise_floor_m_s²`.

Cửa vào (trả `FlowReject`): `quality < flow_quality_min` thì `Quality`; `r` ngoài `[flow_min_range_m, flow_max_range_m]` thì `Range`; nghiêng > `flow_max_tilt_deg` thì `Tilt`; `|ω̄| > flow_max_gyro_rad_s` (nhoè ảnh) thì `GyroRate`; `alt` không hợp lệ thì `NoAlt`.

### 4.2 Kalman mỗi trục (Bắc, Đông giống hệt)

Trạng thái `x = [p, v, b]ᵀ`. Đầu vào `a = (R_nb·f_b)_{N,E}` (lực riêng đã xoay; gia tốc ngang đúng bằng thành phần ngang của lực riêng vì trọng lực chỉ ở trục z).

```
Dự đoán (200 Hz, dt):
  p ← p + v·dt + ½(a − b)dt²
  v ← v + (a − b)dt
  b ← b
  F = [[1, dt, −½dt²], [0, 1, −dt], [0, 0, 1]]
  P ← F P Fᵀ + Q,   Q = diag( ¼·dt⁴·qa, dt²·qa, dt·qb² )   (qa = kf_accel_noise², qb = kf_bias_rw²)

Cập nhật (mỗi mẫu flow, H = [0, 1, 0]):
  y = v_meas − v          S = P_vv + σ_v²          NIS = y²/S
  nếu NIS > flow_gate_sigma² thì loại (Gate), gate_run++ ; ngược lại:
  K = P[:,1] / S          x ← x + K·y          P ← (I − K H) P (dạng Joseph)
  last_accept_t ← t, accepted++, gate_run = 0
```

Khởi tạo (mẫu flow đầu sau reset): `v = v_meas`, `p = 0`, `b = 0`, `P = diag(1, kf_p0_v², kf_p0_b²)`. Hai trục ghép nhau chỉ qua phép xoay M⁻¹ ở 4.1 (đã làm trước Kalman), nên giữ hai bộ lọc 3 trạng thái độc lập. Gốc vị trí trôi vì không có đo vị trí tuyệt đối; điều này chấp nhận được cho TC5 (xem R5).

`valid`: `age_s ≤ flow_timeout_s` và `σ_v ≤ flow_sigma_v_max` và `accepted ≥ flow_min_updates`. Nếu bị `Gate` liên tục `flow_reinit_n` mẫu thì khởi tạo lại tại mẫu kế (tránh khóa vĩnh viễn sau khi đo nhảy thật), nhưng `valid` đã rơi về `false` từ sau 0.2 s nên FSM đã về `Angle`.

Giả định có ý thức: bias accel lưu ở NED chứ không ở thân, nên khi yaw quay nhanh bias bị sai tạm thời; `kf_bias_rw` đủ lớn để học lại. Không bù trễ flow: gia tốc 2 m/s² × trễ 20 ms = 0.04 m/s, nhỏ hơn σ_v.

### 4.3 Điều khiển ngang (trong `PositionController::update`)

Với `ψ` = yaw ước lượng, `s = stick_h`:

```
v_cmd = vel_max_m_s · rotate(s, ψ)                               [m/s, NED]

Pha (chọn mỗi chu kỳ):
  Track:  |s| > 0                                  v_sp ← slew(v_sp → v_cmd, vel_slew_m_s2 · dt);   p_sp ← p
  Brake:  |s| = 0 và |v| > brake_capture_v          v_sp ← slew(v_sp → 0, vel_slew_m_s2 · dt);        p_sp ← p
  Hold:   |s| = 0 và |v| ≤ brake_capture_v          lần vào: p_sp ← p;   v_sp ← clamp(pos_kp·(p_sp − p), hold_vel_max_m_s)

Vận tốc PI + feed-forward lực cản:
  e   = v_sp − v
  a_sp = vel_kp·e + I + drag_ff_per_s · v_sp                     [m/s²]
  İ   = vel_ki·e,  kẹp |I| ≤ vel_i_limit;  khi |a_sp| bị kẹp và e·a_sp > 0 thì không cộng dồn I (chống windup)
  kẹp |a_sp| ≤ g·tan(pos_tilt_max_deg)                             (vector, giữ hướng)

Gia tốc → góc đặt (ρ = rotate(a_sp, −ψ) = (a_tiến, a_phải), vì collective đã chia cos nghiêng nên a = g·tan(nghiêng)):
  roll_sp  = +atan(a_phải / g)
  pitch_sp = −atan(a_tiến / g)                                     (FRD: pitch âm = chúi mũi = tiến)
  kẹp tốc độ đổi: |Δ(roll_sp, pitch_sp)| ≤ tilt_sp_slew_deg_s · dt  (trong PosHold)
```

Sau đó `SetpointBlender` (chỉ `mode_blend_s` đầu sau khi đổi chế độ), rồi `limit_tilt_total(…, max_tilt_sp_deg)` luôn chạy cuối. Chu kỳ ổn định: vòng vận tốc phải chậm hơn vòng góc ít nhất 3 lần: `vel_kp ≤ att_kp / 3 = 1.5 s⁻¹` (đã chọn `vel_kp = 1.5`).

### 4.4 Trễ ESC (trong Gazebo, mỗi bước 1 ms)

```
ω̇ = (ω_lệnh − ω) / τ,   τ = esc_tau_s
rời rạc:  ω ← α·ω + (1 − α)·ω_lệnh,   α = exp(−Δt/τ),  Δt = 1 ms
đáp ứng bước: ω(t) = ω0 + (ω_lệnh − ω0)(1 − e^(−t/τ));  đạt 63.2% tại t = τ
```
Plugin có sẵn cũng chia `time_constant_up` / `down`; ta đặt hai giá trị bằng nhau. Chấm TC3: không lấy "thời điểm đầu tiên qua 63%" (độ phân giải mẫu log 5 ms, tức 12.5% của τ = 40 ms, ăn gần hết dung sai ±20%). Thay vào đó khớp hồi quy tuyến tính `ln(1 − y(t))` theo `t` trên đoạn `y ∈ [0.1, 0.9]`, lấy `τ_đo = −1/độ dốc`.

### 4.5 Lực cản thân và vận tốc giới hạn (TC4)

```
F_cản = −(k1 + k2·|v|)·v                                            [N]; k1 [N·s/m], k2 [N·s²/m²]
Cân bằng ngang ở nghiêng θ với độ cao giữ nguyên:  m·g·tan θ = (k1 + k_r)·v + k2·v²
  k_r = 4·ω_hover·C_rd   (cản rotor của MulticopterMotorModel, C_rd = rotor_drag_coefficient)
v_lim = [ −(k1 + k_r) + sqrt( (k1 + k_r)² + 4·k2·m·g·tan θ ) ] / (2·k2)
hằng số thời gian xấp xỉ τ_v = m / ((k1 + k_r) + 2·k2·v_lim)
```
Số mẫu (m = 1.358 kg, k1 = 0.7, k2 = 0.03, k_r ≈ 0.17, θ = 15°): `m·g·tan θ = 3.57 N`, `v_lim ≈ 3.5 m/s`, `τ_v ≈ 1.2 s`. `run_scenarios.py` đọc `params.yaml` và tính `v_lim` bằng đúng công thức này, không gõ tay.

Quãng bay đến ổn định ~ 17 m, vượt phòng 20 m hiện tại, nên `room_size_m` tăng lên 40 (đổi `[chon]`, xem bảng tham số).

### 4.6 Thrust → RPM (RB5) và hover

```
T_i = k_f·ω_i²,  k_f = T_max / ω_max²,  t = T/T_max  ⇒  ω = ω_max·√t,   rpm = ω·60/(2π)
ga hover:  t_h = m·g / (4·T_max) = 1.358·9.81 / (4·7.8) = 0.427     (trong [0.35, 0.65], TC2)
```

### 4.7 Góc cần để giữ 2 m/s (TC7)

Khi bay `PosHold` ở `vel_max_m_s = 2.0 m/s` lực cản cần góc `θ = atan(((k1+k_r)·2 + k2·4) / (m·g)) = atan(1.86/13.3) = 8°`, thấp hơn nhiều so với `pos_tilt_max_deg = 25°`, nên TC7 không chạm trần nghiêng. Feed-forward `drag_ff_per_s = (k1+k_r)/m = 0.64 s⁻¹` làm tích phân I chỉ còn trim phần sai.

## 5. Lớp an toàn

| Lớp | Cơ chế | Ở đâu | AT |
|---|---|---|---|
| 0. Cổng cuối | Mọi lệnh motor là `SafeCommand`, chỉ `SafetyGate` tạo được; kẹp 0..1; không hữu hạn thì 0; `rpm()` tính từ giá trị đã kẹp | `safety_gate.*` | AT1 |
| 1. KILL | Luật số 1 của FSM, thắng mọi chế độ, ở ngay chu kỳ bấm | `flight_state_machine.cpp` | AT1 |
| 2. Lỗi cứng | IMU, vòng lặp trễ, nghiêng > 60° trong 0.1 s thì `FAULT`; mất tay cầm / mất độ cao thì `LANDING` | FSM (không đổi) | AT4 |
| 3. Hạ cấp chế độ | `pos_valid` rơi thì `PosHold → Angle` ngay; `LANDING` ép `Angle`; không tự quay lại `PosHold` | FSM + `PositionEstimator` | AT3 |
| 4. Từ chối vào PosHold | R1 khi `!pos_valid` bị từ chối, ghi `RefusedNoFlow` | FSM | AT3 |
| 5. Cổng đo | chất lượng, tầm, nghiêng, gyro, NIS, `σ_v` tối đa | `PositionEstimator::correct` | AT3 |
| 6. Giới hạn bộ giữ vị trí | `vel_max`, `vel_slew`, `pos_tilt_max_deg` (25°), `tilt_sp_slew`, chống windup, `hold_vel_max` | `PositionController` | AT2 |
| 7. Kẹp nghiêng tổng cuối | `limit_tilt_total(max_tilt_sp_deg = 30°)` ngay trước `AttitudeController`, cho cả hai chế độ | `attitude_controller.*`, `flight_loop.cpp` | AT2 |
| 8. Chuyển chế độ êm | `engage()` không giật, `SetpointBlender` hạn chế tốc độ đổi góc | `PositionController`, `SetpointBlender` | TC9 |

## 6. Tham số

Nguồn gốc: `[chon]` chọn theo thiết kế, `[uoc_luong]` ước lượng chưa đo, `[chua_biet]` đoán ban đầu phải chỉnh. Hai kho: **Lõi** vào `params.hpp` (+ `config/flight.conf`, `double_fields()`); **Mô hình** vào `sim/models/quad_x450/params.yaml`.

### 6.1 Lõi (`params.hpp`)

| Tên | Giá trị | Đơn vị | Nguồn |
|---|---|---|---|
| `button_mode` | 7 | số nút | `[chua_biet]` mặc định của goal.md mục 7 (R1 suy từ L1 = 6, L2 = 8, R2 = 9) |
| `motor_rpm_max` | 7640 | rpm | `[uoc_luong]` = 0.75 × KV·V = 0.75 × 920 × 11.1 (10212 rpm không tải; 0.75 là hệ số tải cho cánh 1045), cần đo trên bàn (mục 8) |
| `hover_thrust_guess` | 0.43 (cũ 0.5) | 0..1 | `[uoc_luong]` = m·g / (4·T_max), theo 4.6 |
| `flow_timeout_s` | 0.2 | s | `[chon]` AT3 |
| `flow_quality_min` | 30 | 0..255 | `[chua_biet]` |
| `flow_min_range_m` / `flow_max_range_m` | 0.08 / 3.0 | m | `[chon]` ước theo datasheet PMW3901, xác nhận lại |
| `flow_max_tilt_deg` | 35 | độ | `[chon]` bằng `range_max_tilt_deg`, tránh ToF mất trước flow |
| `flow_max_gyro_rad_s` | 3.0 | rad/s | `[chon]` nhoè ảnh khi quay nhanh |
| `flow_noise_rad_s` | 0.05 | rad/s | `[chua_biet]` |
| `flow_noise_floor_m_s` | 0.02 | m/s | `[chon]` |
| `flow_gate_sigma` | 4 | σ | `[chon]` |
| `flow_sigma_v_max` | 0.5 | m/s | `[chon]` |
| `flow_min_updates` | 5 | mẫu | `[chon]` |
| `flow_reinit_n` | 15 | mẫu | `[chon]` (0.3 s ở 50 Hz) |
| `kf_accel_noise` | 0.3 | m/s² | `[uoc_luong]` gồm cả sai số tư thế khoảng 1° (≈ 0.17 m/s²) |
| `kf_bias_rw` | 0.02 | m/s²/√s | `[chua_biet]` |
| `kf_p0_v` / `kf_p0_b` | 1.0 / 0.2 | m/s, m/s² | `[chon]` |
| `vel_max_m_s` | 2.0 | m/s | `[chon]` TC7 |
| `vel_slew_m_s2` | 2.5 | m/s² | `[chon]` |
| `pos_kp` | 0.5 | 1/s | `[uoc_luong]` |
| `hold_vel_max_m_s` | 1.0 | m/s | `[chon]` |
| `brake_capture_v` | 0.3 | m/s | `[chon]` |
| `vel_kp` | 1.5 | 1/s | `[uoc_luong]` ≤ att_kp/3 |
| `vel_ki` | 0.5 | 1/s² | `[chua_biet]` |
| `vel_i_limit` | 2.0 | m/s² | `[chon]` |
| `drag_ff_per_s` | 0.6 | 1/s | `[chua_biet]` khởi tạo bằng (k1 + k_r)/m của mô hình; trên drone thật có thể đặt 0 |
| `pos_tilt_max_deg` | 25 | độ | `[chon]` thấp hơn `max_tilt_sp_deg` (AT2) |
| `tilt_sp_slew_deg_s` | 100 | độ/s | `[chon]` |
| `mode_blend_s` | 0.5 | s | `[chon]` |

### 6.2 Mô hình (`params.yaml`)

| Khoá | Giá trị | Đơn vị | Nguồn |
|---|---|---|---|
| `battery.mass` | 0.19 | kg | `[uoc_luong]` pin LiPo 3S 2200 mAh (RB6); thay `components.battery` (cũ 0.33, 4S 3000 mAh), kích thước hộp 0.115 × 0.035 × 0.025 m |
| `battery.nominal_v` | 11.1 | V | 3 cell × 3.7 V, chuẩn LiPo; không đổi theo thời gian (tụt áp ngoài phạm vi) |
| `motor.kv` | 920 | rpm/V | nhãn motor 2212 920KV |
| `rotor.diameter_m` | 0.254 | m | cánh 1045 (10 inch), RB6; bước 4.5 inch chỉ để ghi chú |
| `rotor.max_thrust_n` | 7.8 | N | `[uoc_luong]` ~0.8 kgf/motor cho 2212 920KV + 1045 + 3S theo bảng số liệu nhà bán, cần đo |
| `rotor.max_rpm` | 7640 | rpm | `[uoc_luong]`, phải bằng `motor_rpm_max` (check_model khoá) |
| `esc_tau_s` | 0.04 | s | `[chua_biet]` đoán vòng tốc độ FOC; đo bằng Motor Profiler hoặc bàn thử (probes.md) |
| `drag.linear` (k1) | 0.7 | N·s/m | `[chua_biet]` lớn hơn thực tế khoảng 2 đến 3 lần để v_lim ở 15° còn ~3.5 m/s, vừa phòng 40 m |
| `drag.quadratic` (k2) | 0.03 | N·s²/m² | `[uoc_luong]` ≈ ½·ρ·Cd·A với Cd·A ≈ 0.05 m² |
| `rotor.rotor_drag_coefficient` | 8.06428e-05 | | mặc định Gazebo X3, giữ nguyên |
| `room_size_m` | 40 (cũ 20) | m | `[chon]` đủ chỗ cho TC4 (~17 m đường bay) |
| `flow.rate_hz` | 50 | Hz | `[uoc_luong]` |
| `flow.noise_rad_s` | 0.05 | rad/s | `[chua_biet]` |
| `flow.bias_rad_s` | 0.003 | rad/s | `[chua_biet]` (tương ứng 0.003 m/s ở r = 1 m, tức ~0.09 m trôi sau 30 s) |
| `flow.scale_err` | 0.02 | tỉ lệ | `[chua_biet]` |
| `flow.latency_s` | 0.02 | s | `[chua_biet]` |
| `flow.rad_per_count` | 0.0026 | rad | `[chua_biet]` hệ số đếm điểm ảnh của PMW3901, lấy từ datasheet khi có |

Khối lượng tổng sau đổi: 0.16 + 0.24 + 0.19 + 0.20 + 4×0.03 + 4×0.06 + 0.16 + 4×0.012 = **1.358 kg** (cũ 1.498 kg). Kiểm bằng `sim/check.sh` (TC2) cùng với `0.35 ≤ t_h ≤ 0.65`.

Mọi số trong `params.yaml` có nhãn nguồn: thêm `tests/lint/check_param_sources.py` (mỗi dòng số phải chứa một trong `uoc_luong`, `chon`, `chua_biet`, `nhan_motor`, `datasheet`, `cong_thuc`), chạy trong `sim/check.sh`.

## 7. Truy vết

| ID | Khối / hàm | Trạng thái | Kịch bản và cách chấm |
|---|---|---|---|
| TC1 | `PilotMapper` (đường cũ không đổi), FSM, mặc định `Angle` | `FlightState` cũ | `hover`, `alt_hold`, `kill` cũ vẫn PASS; người dùng bay tay, log `mode = 0` suốt |
| TC2 | `params.yaml`, `gen_model.py`, `check_model.py`, `check_param_sources.py` | | `sim/check.sh` PASS, `0.35 ≤ t_h ≤ 0.65`, tổng khối lượng, lint nguồn; `check_hover` thêm: trung bình `collective·cos` trong khoảng 0.35..0.65 |
| TC3 | `esc_tau_s` → plugin có sẵn; `SafeCommand::rpm()`; `Truth::rpm` | | `esc_step` (mục 9.1): `τ_đo` trong ±20% của `esc_tau_s` |
| TC4 | `drone::BodyDrag`; `v_lim` ở 4.5 | `Angle` | `drag_tilt15` (9.2): v ngang cuối kỳ trong ±20% `v_lim` |
| TC5 | `PositionEstimator`, `PositionController` pha Hold | `PosHold` | `poshold_30s` (9.3): lệch `true_x/y` ≤ 0.3 m |
| TC6 | `PositionController` pha Brake rồi Hold | `PosHold` | `poshold_stop` (9.4): dừng ≤ 1.5 m, vọt ngược ≤ 0.3 m |
| TC7 | pha Track, `vel_max_m_s`, `drag_ff_per_s` | `PosHold` | `poshold_vmax` (9.5): v ngang 2.0 ±15%, nghiêng ≤ tối đa |
| TC8 | Mọi thay đổi tương thích ngược (cột CSV thêm ở cuối, cột kịch bản mới là tuỳ chọn); thêm chỉnh tham số rate/độ cao cho ESC và cản | | 13 kịch bản cũ với ngưỡng cũ, `ctest` |
| TC9 | FSM `mode`, `engage`, `SetpointBlender`, cột `mode`, `mode_event` | `ANGLE ⇄ POSHOLD` | `mode_toggle` (9.6) |
| RB1 | `src/core` không include gz; `FlowSensorModel` ở `src/hal/gz`; plugin ở `sim/plugins` | | `tests/lint/core_is_pure.sh`: `grep -rE 'include.*gz/' src/core` rỗng; build `drone_core` + `unit_tests` với `DRONE_WITH_GZ=OFF` |
| RB2 | `FlightLoop` chỉ nhận `ImuSource, RangeSource, FlowSource, PilotInput`; `Truth` chỉ vào `Logger` | | Unit test dựng `FlightLoop` chỉ bằng fake; xem rủi ro R6 về ô nhiễm qua `Clock`/`ScriptedPilot` |
| RB3 | `PositionEstimator::predict` + `correct` + `PositionController::update` | | Mục 10: `bench_pos` trên PC, ngân sách 15 µs/chu kỳ (×6 cho Pi 4 < 0.1 ms) |
| RB4 | Bảng 6.1 và 6.2; `double_fields()` | | `test_config` kiểm tên mới đọc được; lint nhãn nguồn |
| RB5 | `motor_map.hpp`, `SafetyGate`, `GzWorld::write` | | `test_motor_map` (vòng tròn thrust → rpm → thrust); lint `grep -n sqrt src/hal/gz/gz_world.cpp` rỗng; `esc_step` dùng cùng đường |
| RB6 | `params.yaml` pin 0.19 kg, cánh 0.254 m | | `check_model.py`: tổng khối lượng = 1.358 ±0.01 |
| AT1 | `SafetyGate`, luật KILL số 1 của FSM | mọi | `kill` cũ; `kill_poshold`: KILL giữa `PosHold` thì chu kỳ đầu sau bấm `DISARMED` và motor = 0 |
| AT2 | `limit_tilt_total`, `pos_tilt_max_deg` | `PosHold` | Mọi kịch bản mới: `max hypot(att_sp_roll, att_sp_pitch) ≤ 30° + 0.01`; `poshold_vmax` có biến thể gạt chéo hết cỡ, đảo chiều đột ngột; unit test ngẫu nhiên cho `PositionController` |
| AT3 | `PositionEstimator::estimate().valid`, luật FSM số 2 | `PosHold → Angle` | `flow_loss`, `flow_garbage` (9.7) |
| AT4 | FSM không đổi luật cũ | | 13 kịch bản cũ; `link_loss_poshold`: mất tay cầm giữa `PosHold` thì `LANDING` ở `Angle`, góc đặt 0 |

## 8. Cần đo

Số chưa biết nào làm đổi kiến trúc: **chỉ một**, ghi ở đo 2. Các số còn lại chỉ đổi giá trị tham số.

| # | Cần đo | Làm trên | Vì sao | Đổi kiến trúc? |
|---|---|---|---|---|
| 1 | Khung toạ độ của `twist` trong `OdometryPublisher` gz-sim 8.15 (thế giới hay thân) và đơn vị/ý nghĩa của `motor_speed/<i>` (có chia `rotorVelocitySlowdownSim = 10` không) | PC, 10 phút: cho drone bay ngang với yaw 90°, so với vi phân vị trí; so `motor_speed` với lệnh ở trạng thái ổn định | `FlowSensorModel` và `Truth::rpm` phụ thuộc | Không (chỉ chọn cách đọc) |
| 2 | Plugin `BodyDrag` có build và nạp được với gz vendor ROS jazzy không (`find_package(gz-sim8)`, tên target `gz-sim8::core`), và `<velocity_decay>` của SDF có tác dụng không | PC, 30 phút | Quyết định giữ plugin hay dùng đường lui "wrench từ HAL" ở 1.2 | **Có**, nhưng đã có đường lui cùng công thức |
| 3 | `esc_tau_s` thật và tốc độ quay nhỏ nhất ESC FOC chịu được (idle 0.05 hiện cho `rpm = 0.22 × rpm_max ≈ 1700`) | Bàn thử/Motor Profiler, tháo cánh (bước 6e đang tạm dừng) | Hằng số thời gian 40 ms là đoán; nếu lớn hơn nhiều, vòng tốc độ góc phải hạ băng thông | Không (chỉ chỉnh PID, TC8 cho phép) |
| 4 | Số đếm → rad, tầm tối thiểu, nhiễu của PMW3901 | Datasheet, rồi bàn thử | `flow.*`, `flow_noise_rad_s` | Không |
| 5 | `T_max` và `rpm_max` thật của 2212 920KV + 1045 + 3S | Cân lực đẩy | `motor_rpm_max`, `hover_thrust_guess` | Không |
| 6 | Hệ số cản thật của thân | Bay thật hoặc thả rơi | `drag.*`, `drag_ff_per_s` | Không |
| 7 | Số nút R1 thật | Người dùng bay thử | `button_mode` | Không |

## 9. Kịch bản Gazebo mới

Mọi kịch bản dùng `tests/sim/scenarios/*.csv`. Cột mới (tuỳ chọn, thiếu thì mặc định, nên 13 kịch bản cũ chạy không đổi): `mode` (R1, 1 = đang bấm) và `flow_fault` (0 tốt, 1 im lặng, 2 rác, 3 chất lượng thấp). `ScriptedPilot::to_raw` đặt nút `button_mode`; `main_sim` gọi `world.set_flow_fault(...)`. Quy đổi cần: cần chuẩn hoá `n` ứng với trục thô `0.05 + 0.95·n`. Mọi kịch bản bắt đầu như `hover.csv` (arm ở 2.5 s, cất cánh ở 4.0 s, ổn định đến 5.3 s).

| Mục | Kịch bản | Đầu vào | Cách chấm |
|---|---|---|---|
| 9.1 TC3 | `esc_step` (chế độ riêng `drone_sim --esc-step 0.05 0.35`, không dùng `FlightLoop`; vẫn tạo lệnh bằng `SafetyGate::apply(Flying, ...)`) | Drone nằm trên sàn (4 × 0.35 × 7.8 = 10.9 N < 13.3 N, không bay), lệnh nhảy 0.05 → 0.35 lúc 1.0 s, về 0.05 lúc 3.0 s | Từ `rpm0..3`: khớp `ln(1 − y)` trên `y ∈ [0.1, 0.9]`, `τ_đo` mỗi motor, mỗi chiều lên/xuống; PASS nếu mọi `τ_đo ∈ esc_tau_s·[0.8, 1.2]`. Cũng kiểm `rpm_cmd` bằng `thrust_to_rpm` của giá trị lệnh (RB5) |
| 9.2 TC4 | `drag_tilt15` | Mặc định `Angle`. `ry = −0.525` (pitch đặt 15° về trước) từ 8.0 s đến 14.0 s, rồi thả | `v_lim` tính ở 4.5 từ `params.yaml`. PASS nếu trung bình `hypot(true_vx, true_vy)` trên [12.5, 14.0] s trong ±20% `v_lim`; dạng: v(t) đơn điệu, không vọt quá 10% (hội tụ); `true_pitch` trung bình trong ±1° của 15° |
| 9.3 TC5 | `poshold_30s` | Cất cánh, `mode = 1` ở 6.0 s (một xung 0.2 s), không chạm cần từ đó, bay đến 38 s | `t_sw` = chu kỳ đầu `mode = 1`. Tham chiếu: `true_x,true_y` tại `t_sw + 1.0 s`. PASS nếu `max |pos − tham chiếu| ≤ 0.3 m` trên [`t_sw`+1, `t_sw`+31]. Báo thêm độ lệch so với vị trí tại `t_sw` (ngưỡng của goal ghi "chỗ thả", xem mục 11) |
| 9.4 TC6 | `poshold_stop` | `mode = 1` ở 6.0 s; `ry = −(0.05 + 0.95·0.75)` (v đặt 1.5 m/s) từ 8.0 s đến 12.0 s; thả cần, chạy tiếp 8 s | `t_r` = lúc thả. Quãng dừng = khoảng cách từ `pos(t_r)` đến điểm đầu tiên `|true_v| < 0.1 m/s` sau đó ≤ 1.5 m; vọt ngược = phần dịch lùi cực đại dọc hướng bay sau điểm xa nhất ≤ 0.3 m |
| 9.5 TC7, AT2 | `poshold_vmax` (+ `poshold_vmax_diag`) | `mode = 1` ở 6.0 s; `rx = 1.0` từ 8.0 s đến 16.0 s. Biến thể `_diag`: `rx = 1, ry = −1` rồi đảo `rx = −1, ry = +1` ở 12 s | `poshold_vmax`: trung bình `|true_v|` trên [12.0, 16.0] s trong 2.0 ±0.3; `max(true_roll, true_pitch) ≤ 30°`. Cả hai: `max hypot(att_sp) ≤ 30° + 0.01` |
| 9.6 TC9 | `mode_toggle` | Cất cánh `Angle`. Hover: R1 ở 6.0 s (→ PosHold), R1 ở 10.0 s (→ Angle). Sau đó `rx = 0.6` 3 s để bay, R1 ở 15.0 s khi đang bay (→ PosHold), R1 ở 19.0 s (→ Angle) | `mode`: cạnh đổi đúng ở các lần bấm (và chỉ ở đó, ±1 chu kỳ), `mode_event` đúng lý do. Mỗi lần đổi: `max |Δ att_sp|` giữa hai chu kỳ ≤ 5°, `max |true_tilt(t) − true_tilt(t_sw)|` trong 0.3 s sau ≤ 5° với hai lần đổi lúc hover; với hai lần đổi lúc bay, chỉ kiểm `Δ att_sp ≤ 5°` |
| 9.7 AT3 | `flow_loss` | `mode = 1` ở 6.0 s; `flow_fault = 1` ở 12.0 s đến hết; `rx = 0.3` xung 1 s ở 14.0 s; R1 ở 16.0 s (phải bị từ chối) | `mode` về 0 trong ≤ 0.25 s sau 12.0 s (0.2 s + 1 chu kỳ + độ trễ mẫu flow); `mode_event = FlowLost`; `state` luôn FLYING; `max(true_roll, true_pitch) < 25°`; sau xung 14.0 s `true_roll` đạt ≈ góc đặt (phi công còn lái); ở 16.0 s `mode_event = RefusedNoFlow`, `mode` vẫn 0 |
| 9.7' AT3 | `flow_garbage` | Như `flow_loss` nhưng `flow_fault = 2` (nhảy +2.5 rad/s, chất lượng cao); biến thể `flow_fault = 3` (chất lượng 5) | Cùng điều kiện; kiểm thêm `flow_rej` có giá trị `Gate` hoặc `Quality` trước lúc về `Angle`, và `|pos_vx, pos_vy|` không vượt 1 m/s trong lúc chờ |
| 9.8 AT1 | `kill_poshold` | `mode = 1` ở 6.0 s, KILL ở 12.0 s | Chu kỳ đầu sau 12.0 s: `DISARMED`, 4 motor = 0 |
| 9.9 AT4 | `link_loss_poshold` | `mode = 1` ở 6.0 s, `connected = 0` ở 12.0 s | Như `link_loss`: `LANDING` sau 0.5 s, `mode = 0`, `att_sp = 0`, hạ ≈ 0.5 m/s, DISARMED chạm đất |
| TC2 | Mở rộng `hover` | Không đổi | Thêm: `collective·cos(nghiêng)` trung bình trên [7.0, 12.5] trong [0.35, 0.65] |

Khi gặp độ nhiễu của flow, kết quả TC5 trong một lần chạy có thể sát ngưỡng. `GZ_SEED` cố định đã có trong `server.sh`, nên chạy lại ra cùng nhiễu. Thêm biến thể 3 hạt giống (`GZ_SEED = 1, 2, 3`) chạy ở bước kiểm độc lập, không ở `run_scenarios.sh` mặc định.

Kiểm tra nhanh không cần Gazebo (làm trước, vì mỗi kịch bản Gazebo chạy lâu): `tests/unit/test_poshold_closed_loop.cpp` chạy `PositionEstimator` + `PositionController` với chất điểm có cản + hệ bậc 1 cho góc và ESC (`τ = 40 ms`), cho cùng các kịch bản TC5 đến TC7 và AT2/AT3 ở dạng thu gọn. Đây là cổng chỉnh tham số trước khi mở Gazebo.

## 10. Chi phí CPU phần thêm vào lõi (RB3 < 0.2 ms trên Pi 4)

Ước lượng theo số phép tính, chưa đo; ngân sách kiểm bằng `bench_pos` (mục dưới).

| Hàm | Tần suất | Phép tính chính | Ước lượng (Pi 4, A72 1.5 GHz) |
|---|---|---|---|
| `PositionEstimator::predict` | 200 Hz | xoay accel (30 flop), 2 trục × (cập nhật trạng thái 8 + `F P Fᵀ + Q` ≈ 50 flop), cộng gyro | ≈ 150 flop ≈ 0.3 µs |
| `PositionEstimator::correct` | 50 Hz (mỗi 4 chu kỳ) | `R_bn`, nghịch đảo 2×2, `sqrt`, 2 trục × (S, K, Joseph ≈ 45 flop) | ≈ 250 flop, vài phép chia ≈ 0.8 µs (chỉ 1 chu kỳ trong 4) |
| `PositionController::update` | 200 Hz khi `PosHold` | `rotate` ×2 (sin/cos 1 lần), 2 `atan`, `hypot`, `slew`, PI | ≈ 150 flop + 4 hàm siêu việt (~60 ns mỗi hàm) ≈ 0.5 µs |
| `thrust_to_rpm` | 200 Hz × 4 | 4 `sqrt` | ≈ 0.05 µs |
| `SetpointBlender`, `limit_tilt_total` | 200 Hz | vài phép so sánh, 1 `hypot` | ≈ 0.1 µs |
| `CycleRecord` lớn thêm (~250 byte) + sao chép vào `Logger` | 200 Hz | `memcpy` | ≈ 0.1 µs |
| **Tổng** |  |  | **≈ 1 đến 3 µs trung bình; xấu nhất một chu kỳ ≈ 5 µs** |

Cộng thêm hệ số an toàn ×10 cho bộ nhớ đệm lạnh và trình biên dịch `-O2` trên A72: **dưới 50 µs, tức dưới 0.05 ms, bằng 1/4 ngân sách 0.2 ms**. Cổng thật: `tests/bench/bench_pos.cpp` chạy 10⁶ chu kỳ trên PC và in thời gian trung vị và p99.9; PASS nếu p99.9 ≤ 15 µs trên PC (PC nhanh hơn A72 khoảng 4 đến 6 lần, nên ≤ 90 µs trên Pi). Đo thật trên Pi chờ người dùng cho phép (không chạy gì lên Pi trong giai đoạn này).

Lưu ý: chi phí **không** nằm ở lõi: mỗi chu kỳ mô phỏng bị chặn bởi `GzWorld::step` (vài ms), nên thêm plugin và flow không đổi tốc độ mô phỏng đáng kể. Cần đo lại hệ số mô phỏng so với thời gian thực sau khi thêm odometry đồng bộ.

## 11. Rủi ro và điểm chưa chắc

| # | Rủi ro | Loại | Mức | Đối phó |
|---|---|---|---|---|
| R1 | ESC trễ 40 ms làm vòng tốc độ góc mất biên pha; 13 kịch bản cũ có thể không còn đạt ngưỡng (`step_roll` lên 90% ≤ 0.6 s) | Thời gian | Cao | TC8 cho phép chỉnh tham số. Chỉnh `rate_rp_*` trong test vòng kín ngoài Gazebo trước. Nếu băng thông không đủ: giảm `esc_tau_s` mặc định xuống 0.02 (vẫn `[chua_biet]`), ghi rõ |
| R2 | Plugin `BodyDrag` không build với gz vendor (tên target, ABI, cờ `-Werror`) | Thời gian | Trung | Đo 2 làm đầu tiên. Đường lui "wrench từ HAL" cùng công thức (1.2) |
| R3 | Vòng vận tốc/góc/ESC chồng nhau làm `PosHold` dao động | Thời gian | Trung | `vel_kp ≤ att_kp/3`, test vòng kín ngoài Gazebo, feed-forward cản |
| R4 | Đồng bộ: odometry, `motor_speed` và IMU đến bất đồng bộ qua `gz-transport`, không đảm bảo thứ tự với lệnh bước; flow và `Truth` có thể lệch 1 chu kỳ | Đồng bộ | Trung | `wait_sample` chờ tem odometry ≥ tem IMU. `motor_speed` lệch ≤ 1 ms, bù bằng hồi quy ở TC3 thay vì điểm đơn. Đo xác suất lệch bằng kịch bản chạy 3 hạt giống |
| R5 | Vị trí chỉ có từ tích phân flow: bias flow 0.003 rad/s ở r = 1 m trôi ~0.09 m trong 30 s, cộng nhiễu trắng ~0.04 m, sát dần 0.3 m nếu bias hay độ cao lớn hơn | Chính xác | Trung | Bias flow trong mô hình đã đặt thấp; TC5 chấm với 3 hạt giống; báo rõ giới hạn này vì trên drone thật bias có thể lớn hơn. Không sửa bằng cách đo vị trí tuyệt đối (ngoài phạm vi) |
| R6 | RB2 rò qua kênh phụ: `Truth` đi vào log là đúng; nhưng `FlowSensorModel` dùng vận tốc thật (đúng, nó là cảm biến giả); nguy cơ là ai đó đưa `world.truth()` cho `ScriptedPilot` hay lõi | An toàn kiến trúc | Thấp | Chữ ký kiểu đã chặn (`FlightLoop` không nhận `Truth`); thêm lint `grep truth src/core` rỗng |
| R7 | Mất dữ liệu: `Logger` có hàng đợi vòng, bản ghi lớn hơn khiến `dropped` > 0 | Mất dữ liệu | Thấp | Tăng `kCapacity`; `main_sim` đã in `dropped`, PASS cần `dropped = 0` |
| R8 | Cảm biến flow đứng im (đóng băng) khi drone gần đứng yên không bị phát hiện (đo "đúng" = 0) | An toàn | Thấp trong sim | Ngoài phạm vi hiện tại; ghi lại để bước làm drone thật xét bằng kiểm tra bộ đếm khung / SQUAL |
| R9 | Yaw trôi (không có la bàn) làm khung NED trôi chậm; PosHold giữ trong khung đó nên vẫn đúng, nhưng bias accel lưu ở NED bị sai khi yaw quay | Chính xác | Thấp | `kf_bias_rw` đủ lớn; kịch bản `yaw` cũ chỉ kiểm không ảnh hưởng `Angle` |
| R10 | Đổi `hover_thrust_guess` 0.5 → 0.43 và khối lượng làm lệch các kịch bản cũ về độ cao | Thời gian | Thấp | Tích phân `vz_ki` bù; chỉnh lại `vz_kp` nếu cần (đã có tiền lệ trong params.hpp) |

### Chỗ chưa chắc của người thiết kế

1. Tên target CMake `gz-sim8::core` và việc `PreUpdate` chạy khi `paused` (đã chạy tốt với plugin motor, nhưng chưa thử với plugin do mình viết).
2. Ý nghĩa "chỗ thả" ở TC5 và "không giật góc quá 5°" ở TC9; thiết kế chọn một cách đo và nêu rõ ở mục 9, cần người dùng xác nhận.
3. `esc_tau_s = 0.04` và `drag.linear = 0.7` là số ước lượng; nếu thực tế khác nhiều thì TC4 vẫn đạt (công thức tính từ file) nhưng TC8 có thể phải chỉnh nhiều.
4. Công thức thrust → RPM cho RB5 chưa có trong `docs/requirements.md` (xem 2.2).

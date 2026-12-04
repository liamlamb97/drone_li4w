#pragma once
// Một chu kỳ điều khiển theo sơ đồ mục 2 trong
// docs/design/controller_architecture.html.

#include <array>
#include <cmath>
#include <string>

#include "core/altitude_controller.hpp"
#include "core/altitude_estimator.hpp"
#include "core/attitude_controller.hpp"
#include "core/estimator.hpp"
#include "core/flight_state_machine.hpp"
#include "core/mixer.hpp"
#include "core/params.hpp"
#include "core/pilot_mapper.hpp"
#include "core/rate_controller.hpp"
#include "core/safety_gate.hpp"
#include "hal/interfaces.hpp"

namespace drone {

// Mọi thứ của một chu kỳ, để ghi log và để test kiểm tra.
struct CycleRecord {
  double t = 0;
  FlightState state = FlightState::Disarmed;
  bool imu_ok = false;        // chu kỳ này có mẫu IMU hợp lệ
  bool imu_fault = false;
  bool loop_fault = false;
  bool gyro_calibrated = false;
  ImuSample imu;
  Euler att;                  // rad, ước lượng
  bool range_new = false;     // chu kỳ này có mẫu ToF
  AltEstimate alt;            // độ cao ước lượng
  double h_sp = 0;            // m, độ cao đặt (khi đang giữ)
  double vz_sp = 0;           // m/s, vận tốc đứng đặt
  PilotCmd pilot;
  Vec3 rate_sp;               // rad/s
  Vec3 u;                     // mô-men chuẩn hoá
  double collective = 0;      // ga tổng đưa vào mixer
  MotorThrust thrust{};       // sau SafetyGate
  double cycle_s = 0;         // thời gian từ chu kỳ trước
  double range_m = NAN;       // m, mẫu ToF thô của chu kỳ này (NaN = không có mẫu)
  EscSummary esc;             // MotorSink::status() của chu kỳ này
  EscDetails esc_detail{};    // MotorSink::detail(), chỉ để ghi log
  bool armed_sent = false;    // SafeCommand::armed() đã gửi xuống sink
  bool batt_low_warn = false; // FSM đang đếm pin thấp
  std::array<char, 96> reason{};  // FlightStateMachine::reason(), cắt ở ranh giới ký tự UTF-8
};

class FlightLoop {
 public:
  using Options = FlightStateMachine::Options;  // bench: mặc định bật, sim đặt false tường minh

  FlightLoop(const Params& p, ImuSource& imu, RangeSource& range, PilotInput& pilot, MotorSink& motors,
             Clock& clock, Options options = {});

  CycleRecord step();
  const FlightStateMachine& fsm() const { return fsm_; }
  const AltitudeController& altitude() const { return alt_ctl_; }

 private:
  bool sample_valid(const ImuSample& s, double dt) const;

  const Params& p_;
  ImuSource& imu_;
  RangeSource& range_;
  PilotInput& pilot_;
  MotorSink& motors_;
  Clock& clock_;

  Estimator estimator_;
  GyroCalibrator gyro_cal_;
  AltitudeEstimator alt_est_;
  AltitudeController alt_ctl_;
  PilotMapper mapper_;
  FlightStateMachine fsm_;
  AttitudeController att_ctl_;
  RateController rate_ctl_;
  Mixer mixer_;
  SafetyGate gate_;

  double last_good_imu_t_ = -1;  // theo Clock
  double prev_sample_t_ = -1;    // theo tem thời gian của mẫu
  int bad_samples_ = 0;
  double prev_cycle_t_ = -1;
  int overruns_ = 0;
  double hover_still_s_ = 0;  // thời gian liên tục đứng yên trên không (học hover)
  double hover_est_;  // ga hover lọc 1 s, chỉ dùng khi hạ hở vòng
  MotorThrust last_requested_{};
  FlightState prev_state_ = FlightState::Disarmed;
  bool cmd_fault_ = false;  // SafeCommand::non_finite() của chu kỳ trước
  std::string reason_cache_;
  std::array<char, 96> reason_text_{};
};

}  // namespace drone

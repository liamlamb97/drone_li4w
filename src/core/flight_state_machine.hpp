#pragma once
// 5 trạng thái: DISARMED, ARMED, FLYING, LANDING, FAULT.
// Sơ đồ: mục 3 trong docs/design/controller_architecture.html.

#include <string>

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

struct FsmInput {
  double t = 0;           // s
  PilotCmd pilot;
  Euler attitude;         // rad
  bool imu_fault = false; // không có mẫu IMU tốt quá lâu, hoặc nhiều mẫu sai liên tiếp
  bool loop_fault = false;// vòng lặp trễ nhiều lần liên tiếp
  bool gyro_calibrated = true;  // đã đứng yên đủ lâu để đo bias gyro
  AltEstimate alt;        // độ cao ước lượng; valid = false khi mất ToF
};

class FlightStateMachine {
 public:
  explicit FlightStateMachine(const Params& p) : p_(p) {}

  FlightState update(const FsmInput& in);
  FlightState state() const { return state_; }
  // Lý do của lần chuyển trạng thái gần nhất, hoặc lần arm bị từ chối gần nhất.
  const std::string& reason() const { return reason_; }
  // LANDING mà không có độ cao: bộ điều khiển phải hạ hở vòng.
  bool landing_blind() const { return landing_blind_; }

 private:
  void go(FlightState s, const char* why);
  bool arm_gesture(const FsmInput& in);  // true đúng 1 lần mỗi lần giữ đủ lâu
  bool link_lost_for(const FsmInput& in, double seconds);
  bool landed_for(const FsmInput& in, double seconds);
  void start_landing(const FsmInput& in, const char* why);
  void go_blind(const FsmInput& in);

  const Params& p_;
  FlightState state_ = FlightState::Disarmed;
  std::string reason_ = "khởi động";

  double combo_since_ = -1;   // lúc bắt đầu giữ L2+R2
  bool combo_fired_ = false;  // đã dùng lần giữ này, phải thả ra mới tính lần sau
  double tilt_since_ = -1;
  double link_lost_since_ = -1;
  double state_since_ = 0;      // lúc vào trạng thái hiện tại
  double landed_since_ = -1;    // lúc bắt đầu thoả điều kiện "đã đáp"
  double landing_deadline_ = 0; // LANDING quá thời điểm này thì tắt motor
  bool landing_blind_ = false;
  double now_ = 0;
};

}  // namespace drone

#pragma once
// Trạng thái: DISARMED, STARTING, ARMED, FLYING, LANDING, FAULT (+ ALT_MANUAL, BLIND_LANDING: M7, chưa có luật).
// Sơ đồ: Drone/architecture-flight.md §3.3, §10 F1/F6/F18/F20, §16.3, §17.7.

#include <string>

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

// Vì sao đang LANDING. Esc và Battery không cho phi công lấy lại điều khiển (F1).
enum class LandingCause : uint8_t { None, LinkLost, AltLost, Esc, Battery };

struct FsmInput {
  double t = 0;           // s
  PilotCmd pilot;
  Euler attitude;         // rad
  bool imu_fault = false; // không có mẫu IMU tốt quá lâu, hoặc nhiều mẫu sai liên tiếp
  bool loop_fault = false;// vòng lặp trễ nhiều lần liên tiếp
  bool gyro_calibrated = true;  // đã đứng yên đủ lâu để đo bias gyro
  AltEstimate alt;        // độ cao ước lượng; valid = false khi mất ToF
  EscSummary esc;         // mặc định = KHÔNG sẵn sàng: ai không điền thì không ARM được
  double cycle_s = 0;     // thời gian chu kỳ vừa rồi; >= loop_stall_s khi motor quay = FAULT (F6)
  bool cmd_fault = false; // SafeCommand::non_finite() của chu kỳ trước (F6)
};

struct FsmOptions {
  bool bench = true;  // trên bàn: cấm FLYING. Mặc định an toàn; sim đặt false tường minh.
};

class FlightStateMachine {
 public:
  using Options = FsmOptions;

  explicit FlightStateMachine(const Params& p, Options o = {}) : p_(p), opt_(o) {}

  FlightState update(const FsmInput& in);
  FlightState state() const { return state_; }
  // Lý do của lần chuyển trạng thái gần nhất, hoặc lần arm bị từ chối gần nhất.
  const std::string& reason() const { return reason_; }
  // LANDING mà không có độ cao: bộ điều khiển phải hạ hở vòng.
  bool landing_blind() const { return landing_blind_; }
  LandingCause landing_cause() const { return landing_cause_; }
  // LANDING đã quá hạn (§16.3): không tắt motor, chỉ chờ nhận chạm đất.
  bool landing_expired() const { return landing_expired_; }
  // Pin đang ở mức "hạ cánh" (đồng hồ 2 s đang chạy).
  bool battery_low() const { return battery_low_since_ >= 0; }

 private:
  void go(FlightState s, std::string why);
  bool arm_gesture(const FsmInput& in);  // true đúng 1 lần mỗi lần giữ đủ lâu
  bool link_lost_for(const FsmInput& in, double seconds);
  bool landed_for(const FsmInput& in, double seconds);
  void start_landing(const FsmInput& in, LandingCause cause, std::string why);
  void go_blind(const FsmInput& in);
  // Phần lý do ESC cho FAULT / LANDING: "<tiền tố>: <ESC nào, lỗi gì>".
  static std::string esc_reason(const char* prefix, const EscSummary& e);

  const Params& p_;
  const Options opt_;
  FlightState state_ = FlightState::Disarmed;
  std::string reason_ = "啟動";

  double combo_since_ = -1;   // lúc bắt đầu giữ L2+R2
  bool combo_fired_ = false;  // đã dùng lần giữ này, phải thả ra mới tính lần sau
  double tilt_since_ = -1;
  double link_lost_since_ = -1;
  double link_ok_since_ = -1;   // tay cầm có lại liên tục từ lúc này
  double alt_valid_since_ = -1; // độ cao hợp lệ liên tục từ lúc này
  double battery_low_since_ = -1;
  double state_since_ = 0;      // lúc vào trạng thái hiện tại
  double landed_since_ = -1;    // lúc bắt đầu thoả điều kiện "đã đáp"
  double landing_deadline_ = 0; // tính một lần lúc vào LANDING
  bool landing_expired_ = false;
  bool landing_blind_ = false;
  LandingCause landing_cause_ = LandingCause::None;
  double now_ = 0;
};

}  // namespace drone

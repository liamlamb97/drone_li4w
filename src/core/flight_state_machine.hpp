#pragma once
// Trạng thái: DISARMED, STARTING, ARMED, FLYING, LANDING, FAULT + (TẠM, §21.2) ALT_MANUAL, BLIND_LANDING.
// Sơ đồ: Drone/architecture-flight.md §3.3, §10 F1/F6/F18/F20, §15.1, §16.3, §16.6, §17.7, §18.7, §19.3.

#include <cmath>
#include <string>

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

// Vì sao đang hạ (LANDING / ALT_MANUAL / BLIND_LANDING). Esc và Battery không cho phi công lấy lại
// điều khiển (F1) và chạm đất trong dự phòng → DISARMED (§17.7).
// Thứ tự = mức nặng (raise_cause chỉ nâng lên).
enum class LandingCause : uint8_t { None, LinkLost, Battery, Esc };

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
  // Hiệu chuẩn gia tốc kế và rung (§17.2, §18.2, §18.3, §19.7). Mặc định = chưa đo (an toàn).
  double f_bias_age_s = INFINITY;  // tuổi lần đo f_bias gần nhất (DISARMED đứng yên)
  double vib_sigma = INFINITY;     // σ_f sau LPF 5 Hz đo trong ARMED; NaN / ∞ = chưa đo được
  // Dự phòng mất ToF (TẠM, §21.2). Sự kiện do FlightLoop đo; FSM quyết định chuyển trạng thái.
  int tof_frames = 0;              // số mẫu ToF được nhận liên tiếp từ lần có lại gần nhất
  bool touchdown = false;          // AltFallback xác nhận chạm đất chắc chắn (chu kỳ trước)
};

struct FsmOptions {
  bool bench = true;  // trên bàn: cấm FLYING. Mặc định an toàn; sim đặt false tường minh.
  // Drone thật (§21.2): ARM cần hover_tether > 0 hoặc tether_mode = 1 (pi.conf) hoặc bench.
  // Mặc định an toàn; sim và test đặt false tường minh.
  bool hover_known_required = true;
};

class FlightStateMachine {
 public:
  using Options = FsmOptions;

  explicit FlightStateMachine(const Params& p, Options o = {}) : p_(p), opt_(o) {}

  FlightState update(const FsmInput& in);
  FlightState state() const { return state_; }
  // Lý do của lần chuyển trạng thái gần nhất, hoặc lần arm bị từ chối gần nhất.
  const std::string& reason() const { return reason_; }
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
  // Mất ToF khi đang bay / hạ: còn tay cầm → ALT_MANUAL, không → BLIND_LANDING (§15.1, §16.6).
  void enter_fallback(bool link_lost, LandingCause cause);
  // ESC lỗi / pin thấp khi đang hạ: nâng nguyên nhân (Esc > Battery > mất tay cầm), không đổi trạng thái.
  void raise_cause(const FsmInput& in, bool esc_bad, bool battery_low_long);
  bool tof_regained(const FsmInput& in) const;
  bool heavy_cause() const { return landing_cause_ == LandingCause::Esc || landing_cause_ == LandingCause::Battery; }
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
  LandingCause landing_cause_ = LandingCause::None;
  double now_ = 0;
};

}  // namespace drone

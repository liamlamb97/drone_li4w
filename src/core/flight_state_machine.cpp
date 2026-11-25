#include "core/flight_state_machine.hpp"

#include <algorithm>
#include <cmath>

namespace drone {

void FlightStateMachine::go(FlightState s, const char* why) {
  if (s != state_) {
    // Bộ đếm tính trong từng trạng thái: đứng DISARMED lâu không được làm ARMED
    // tự disarm ngay khi vừa arm.
    state_since_ = now_;
    landed_since_ = -1;
  }
  state_ = s;
  reason_ = why;
}

bool FlightStateMachine::arm_gesture(const FsmInput& in) {
  if (!in.pilot.arm_combo) {
    combo_since_ = -1;
    combo_fired_ = false;
    return false;
  }
  if (combo_since_ < 0) combo_since_ = in.t;
  if (!combo_fired_ && in.t - combo_since_ >= p_.arm_hold_s) {
    combo_fired_ = true;
    return true;
  }
  return false;
}

bool FlightStateMachine::link_lost_for(const FsmInput& in, double seconds) {
  if (in.pilot.link_ok) {
    link_lost_since_ = -1;
    return false;
  }
  if (link_lost_since_ < 0) link_lost_since_ = in.t;
  return in.t - link_lost_since_ >= seconds;
}

bool FlightStateMachine::landed_for(const FsmInput& in, double seconds) {
  // Đang lệnh xuống (LANDING luôn xuống), sát sàn, gần như đứng yên.
  const bool descending = state_ == FlightState::Landing || in.pilot.climb < 0;
  const bool on_ground = in.alt.valid && in.alt.h < p_.land_h_m &&
                         std::fabs(in.alt.vz) < p_.land_vz_m_s && descending;
  if (!on_ground) {
    landed_since_ = -1;
    return false;
  }
  if (landed_since_ < 0) landed_since_ = in.t;
  return in.t - landed_since_ >= seconds;
}

void FlightStateMachine::start_landing(const FsmInput& in, const char* why) {
  go(FlightState::Landing, why);
  if (in.alt.valid) {
    landing_blind_ = false;
    landing_deadline_ = in.t + std::max(in.alt.h, 0.0) / p_.landing_descent_m_s + p_.landing_margin_s;
  } else {
    go_blind(in);
  }
}

void FlightStateMachine::go_blind(const FsmInput& in) {
  landing_blind_ = true;
  landing_deadline_ = in.t + p_.landing_time_s;
}

FlightState FlightStateMachine::update(const FsmInput& in) {
  now_ = in.t;
  // Bộ đếm thời gian cập nhật mọi chu kỳ, trước mọi luật.
  const bool gesture = arm_gesture(in);
  const bool link_lost = link_lost_for(in, p_.pilot_timeout_s);
  const bool stick_centered = !in.pilot.climb_active;
  const bool landed = landed_for(in, p_.land_time_s);

  const double tilt = tilt_of(in.attitude);
  if (tilt <= deg2rad(p_.tilt_fault_deg)) tilt_since_ = -1;
  else if (tilt_since_ < 0) tilt_since_ = in.t;
  const bool tilt_fault = tilt_since_ >= 0 && in.t - tilt_since_ >= p_.tilt_fault_s;

  // 1. KILL thắng mọi luật.
  if (in.pilot.link_ok && in.pilot.kill) {
    go(FlightState::Disarmed, "KILL");
    return state_;
  }

  // 2. Lỗi an toàn khi motor đang quay.
  const bool motors_on = state_ == FlightState::Armed || state_ == FlightState::Flying ||
                         state_ == FlightState::Landing;
  if (motors_on) {
    if (in.imu_fault) { go(FlightState::Fault, "lỗi IMU"); return state_; }
    if (in.loop_fault) { go(FlightState::Fault, "vòng lặp trễ"); return state_; }
    if (tilt_fault) { go(FlightState::Fault, "nghiêng quá giới hạn"); return state_; }
  }

  // 3. Luật riêng từng trạng thái.
  switch (state_) {
    case FlightState::Disarmed:
      if (gesture) {
        if (!in.pilot.link_ok) reason_ = "từ chối arm: mất tay cầm";
        else if (!stick_centered) reason_ = "từ chối arm: cần trái chưa ở giữa";
        else if (tilt > deg2rad(p_.arm_tilt_max_deg)) reason_ = "từ chối arm: đang nghiêng";
        else if (in.imu_fault) reason_ = "từ chối arm: lỗi IMU";
        else if (in.loop_fault) reason_ = "từ chối arm: vòng lặp trễ";
        else if (!in.gyro_calibrated) reason_ = "từ chối arm: chưa hiệu chuẩn gyro (để drone đứng yên)";
        else if (!in.alt.valid) reason_ = "từ chối arm: không đo được độ cao";
        else go(FlightState::Armed, "arm");
      }
      break;

    case FlightState::Armed:
      if (gesture) go(FlightState::Disarmed, "disarm");
      else if (link_lost) go(FlightState::Disarmed, "mất tay cầm khi ở mặt đất");
      else if (in.t - state_since_ >= p_.auto_disarm_s) go(FlightState::Disarmed, "tự disarm");
      else if (in.pilot.climb > p_.takeoff_stick && in.alt.valid) go(FlightState::Flying, "cất cánh");
      break;

    case FlightState::Flying:
      if (link_lost) start_landing(in, "mất tay cầm");
      else if (!in.alt.valid) start_landing(in, "mất độ cao");
      else if (landed) go(FlightState::Armed, "đã đáp");
      break;

    case FlightState::Landing:
      if (!landing_blind_ && !in.alt.valid) go_blind(in);
      if (landed) go(FlightState::Disarmed, "hạ cánh xong");
      else if (in.t >= landing_deadline_) go(FlightState::Disarmed, "hết thời gian hạ cánh");
      else if (in.pilot.link_ok && in.pilot.climb_active && in.alt.valid)
        go(FlightState::Flying, "phi công lấy lại điều khiển");
      break;

    case FlightState::Fault:
      if (gesture) {
        if (in.imu_fault || in.loop_fault) reason_ = "còn lỗi, chưa thoát FAULT";
        else if (!stick_centered) reason_ = "cần trái chưa ở giữa, chưa thoát FAULT";
        else go(FlightState::Disarmed, "xác nhận lỗi");
      }
      break;
  }
  return state_;
}

}  // namespace drone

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
  if (motors_on(state_)) {
    if (in.imu_fault) { go(FlightState::Fault, "IMU 故障"); return state_; }
    if (in.loop_fault) { go(FlightState::Fault, "控制迴圈延遲"); return state_; }
    if (tilt_fault) { go(FlightState::Fault, "傾斜超過限制"); return state_; }
  }

  // 3. Luật riêng từng trạng thái.
  switch (state_) {
    case FlightState::Disarmed:
      if (gesture) {
        if (!in.pilot.link_ok) reason_ = "拒絕解鎖：手把斷線";
        else if (!stick_centered) reason_ = "拒絕解鎖：左搖桿未置中";
        else if (tilt > deg2rad(p_.arm_tilt_max_deg)) reason_ = "拒絕解鎖：機身傾斜";
        else if (in.imu_fault) reason_ = "拒絕解鎖：IMU 故障";
        else if (in.loop_fault) reason_ = "拒絕解鎖：控制迴圈延遲";
        else if (!in.gyro_calibrated) reason_ = "拒絕解鎖：陀螺儀尚未校正（請讓無人機保持靜止）";
        else if (!in.alt.valid) reason_ = "拒絕解鎖：無法量測高度";
        else go(FlightState::Armed, "解鎖");
      }
      break;

    case FlightState::Armed:
      if (gesture) go(FlightState::Disarmed, "上鎖");
      else if (link_lost) go(FlightState::Disarmed, "在地面時手把斷線");
      else if (in.t - state_since_ >= p_.auto_disarm_s) go(FlightState::Disarmed, "自動上鎖");
      else if (in.pilot.climb > p_.takeoff_stick && in.alt.valid) go(FlightState::Flying, "起飛");
      break;

    case FlightState::Flying:
      if (link_lost) start_landing(in, "手把斷線");
      else if (!in.alt.valid) start_landing(in, "高度訊號遺失");
      else if (landed) go(FlightState::Armed, "已降落");
      break;

    case FlightState::Landing:
      if (!landing_blind_ && !in.alt.valid) go_blind(in);
      if (landed) go(FlightState::Disarmed, "降落完成");
      else if (in.t >= landing_deadline_) go(FlightState::Disarmed, "降落逾時");
      else if (in.pilot.link_ok && in.pilot.climb_active && in.alt.valid)
        go(FlightState::Flying, "飛手重新接手控制");
      break;

    case FlightState::Starting:      // chưa có luật: thêm ở M4 / M7 (tạm)
    case FlightState::AltManual:
    case FlightState::BlindLanding:
      break;

    case FlightState::Fault:
      if (gesture) {
        if (in.imu_fault || in.loop_fault) reason_ = "仍有故障，無法離開 FAULT";
        else if (!stick_centered) reason_ = "左搖桿未置中，無法離開 FAULT";
        else go(FlightState::Disarmed, "故障已確認");
      }
      break;
  }
  return state_;
}

}  // namespace drone

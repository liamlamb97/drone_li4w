#include "core/flight_state_machine.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

namespace drone {

void FlightStateMachine::go(FlightState s, std::string why) {
  if (s != state_) {
    // Bộ đếm tính trong từng trạng thái: đứng DISARMED lâu không được làm ARMED
    // tự disarm ngay khi vừa arm.
    state_since_ = now_;
    landed_since_ = -1;
    if (s != FlightState::Landing) {
      landing_cause_ = LandingCause::None;
      landing_expired_ = false;
      landing_blind_ = false;
    }
  }
  state_ = s;
  reason_ = std::move(why);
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

std::string FlightStateMachine::esc_reason(const char* prefix, const EscSummary& e) {
  std::string out = prefix;
  if (e.why[0] != '\0') {
    out += ": ";
    out += e.why.data();
  }
  return out;
}

void FlightStateMachine::start_landing(const FsmInput& in, LandingCause cause, std::string why) {
  go(FlightState::Landing, std::move(why));
  landing_cause_ = cause;
  landing_expired_ = false;
  // Hạn tính MỘT lần lúc vào LANDING (F1); hết hạn không tắt motor (§16.3).
  if (in.alt.valid) {
    landing_blind_ = false;
    landing_deadline_ = in.t + std::max(in.alt.h, 0.0) / p_.landing_descent_m_s + p_.landing_margin_s;
  } else {
    go_blind(in);
    landing_deadline_ = in.t + p_.landing_time_s;
  }
}

void FlightStateMachine::go_blind(const FsmInput&) { landing_blind_ = true; }

FlightState FlightStateMachine::update(const FsmInput& in) {
  now_ = in.t;
  // Bộ đếm thời gian cập nhật mọi chu kỳ, trước mọi luật.
  const bool gesture = arm_gesture(in);
  const bool link_lost = link_lost_for(in, p_.pilot_timeout_s);
  const bool stick_centered = !in.pilot.climb_active;
  const bool landed = landed_for(in, p_.land_time_s);
  if (in.pilot.link_ok) { if (link_ok_since_ < 0) link_ok_since_ = in.t; } else link_ok_since_ = -1;
  if (in.alt.valid) { if (alt_valid_since_ < 0) alt_valid_since_ = in.t; } else alt_valid_since_ = -1;
  if (in.esc.battery_v <= p_.battery_land_v) { if (battery_low_since_ < 0) battery_low_since_ = in.t; }
  else battery_low_since_ = -1;
  const bool battery_low_long = battery_low_since_ >= 0 && in.t - battery_low_since_ >= p_.battery_land_s;
  const bool esc_bad = !in.esc.ready || in.esc.stalled;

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
    if (in.cycle_s >= p_.loop_stall_s) { go(FlightState::Fault, "chu kỳ vòng điều khiển quá dài (loop_stall)"); return state_; }
    if (in.cmd_fault) { go(FlightState::Fault, "lệnh motor không hữu hạn (NaN)"); return state_; }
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
        else if (!in.esc.ready) reason_ = esc_reason("Từ chối ARM, ESC chưa sẵn sàng", in.esc);
        else if (in.esc.battery_v < p_.arm_battery_min_v) {
          char buf[64];
          std::snprintf(buf, sizeof buf, "Từ chối ARM, pin %.0f V < %.0f V", in.esc.battery_v, p_.arm_battery_min_v);
          reason_ = buf;
        } else go(FlightState::Starting, "解鎖");
      }
      break;

    case FlightState::Starting:
      if (gesture) go(FlightState::Disarmed, "Hủy khởi động (cử chỉ)");
      else if (link_lost) go(FlightState::Disarmed, "Mất tay cầm khi đang khởi động");
      else if (!in.esc.ready) go(FlightState::Fault, esc_reason("ESC lỗi khi khởi động", in.esc));
      else if (in.esc.spinning) go(FlightState::Armed, "ESC đã quay đủ");
      else if (in.t - state_since_ >= p_.esc_start_timeout_s)
        go(FlightState::Fault, esc_reason("ESC không quay đúng lệnh sau khi khởi động", in.esc));
      break;

    case FlightState::Armed:
      if (esc_bad) go(FlightState::Fault, esc_reason("ESC lỗi khi chờ cất cánh", in.esc));
      else if (gesture) go(FlightState::Disarmed, "上鎖");
      else if (link_lost) go(FlightState::Disarmed, "在地面時手把斷線");
      else if (in.t - state_since_ >= p_.auto_disarm_s) go(FlightState::Disarmed, "自動上鎖");
      else if (in.pilot.climb > p_.takeoff_stick && in.alt.valid && !opt_.bench) go(FlightState::Flying, "起飛");
      break;

    case FlightState::Flying:
      if (esc_bad) start_landing(in, LandingCause::Esc, esc_reason("ESC lỗi khi bay, hạ cánh", in.esc));
      else if (battery_low_long) start_landing(in, LandingCause::Battery, "Hạ cánh vì pin yếu");
      else if (link_lost) start_landing(in, LandingCause::LinkLost, "手把斷線");
      else if (!in.alt.valid) start_landing(in, LandingCause::AltLost, "高度訊號遺失");
      else if (landed) go(FlightState::Armed, "已降落");
      break;

    case FlightState::Landing: {
      if (!landing_blind_ && !in.alt.valid) go_blind(in);
      // Nguyên nhân nặng hơn phát sinh khi đang hạ: nâng cause (Esc > Battery > mất tay cầm / độ cao).
      const bool recoverable = landing_cause_ == LandingCause::LinkLost || landing_cause_ == LandingCause::AltLost;
      if (esc_bad && landing_cause_ != LandingCause::Esc) {
        landing_cause_ = LandingCause::Esc;
        reason_ = esc_reason("ESC lỗi khi đang hạ cánh", in.esc);
      } else if (battery_low_long && recoverable) {
        landing_cause_ = LandingCause::Battery;
        reason_ = "Đang hạ cánh, pin yếu";
      }
      if (in.t >= landing_deadline_) landing_expired_ = true;
      const bool cause_gone =
          (landing_cause_ == LandingCause::LinkLost && link_ok_since_ >= 0 && in.t - link_ok_since_ >= p_.link_regain_s) ||
          (landing_cause_ == LandingCause::AltLost && alt_valid_since_ >= 0 && in.t - alt_valid_since_ >= p_.retake_alt_valid_s);
      if (landed) go(FlightState::Disarmed, "降落完成");
      else if (cause_gone && in.pilot.link_ok && in.pilot.climb_active && in.alt.valid)
        go(FlightState::Flying, "飛手重新接手控制");
      break;
    }

    case FlightState::AltManual:     // chưa có luật: M7 (tạm)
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

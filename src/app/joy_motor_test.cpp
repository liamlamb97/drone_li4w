#include "app/joy_motor_test.hpp"

#include <algorithm>

#include "hal/linux/dronecan_protocol.hpp"

namespace drone {

JoyMotorTest::JoyMotorTest(const Params& p, double max_rpm)
    : p_(p), max_rpm_(std::clamp(max_rpm, 1000.0, kJoyMaxRpmLimit)) {}

void JoyMotorTest::disarm(const std::string& why) {
  armed_ = false;
  idle_since_ = -1;
  throttled_ = false;
  why_ = why;
}

void JoyMotorTest::trip(const std::string& why) {
  killed_ = true;
  disarm(why);
}

JoyMotorOut JoyMotorTest::update(const RawPilot& raw, double t) {
  JoyMotorOut out;
  const bool c = raw.connected;
  const bool combo = c && raw.button(p_.button_arm_a) && raw.button(p_.button_arm_b);
  const bool kill = c && raw.button(p_.button_kill);
  // Cần trái dọc: lên = âm. s ∈ [-1, 1], nửa trên → ga 0..1.
  const double s = c ? -raw.axes[static_cast<std::size_t>(p_.axis_climb)] / 32767.0 : -1.0;
  const double throttle = std::clamp((s - kJoyThrottleDeadband) / (1.0 - kJoyThrottleDeadband), 0.0, 1.0);

  // Cử chỉ L2 + R2: bắn đúng 1 lần mỗi lần giữ đủ lâu.
  bool gesture = false;
  if (!combo) {
    combo_since_ = -1;
    combo_used_ = false;
  } else {
    if (combo_since_ < 0) combo_since_ = t;
    if (!combo_used_ && t - combo_since_ >= p_.arm_hold_s) {
      combo_used_ = true;
      gesture = true;
    }
  }

  if (!c) {
    if (armed_) disarm("mất tay cầm");
  } else if (kill) {
    trip("KILL (L1)");
  } else if (killed_ && !combo) {
    killed_ = false;  // thả L1 và L2 + R2: mở khóa
  }

  if (!armed_) {
    if (c && !killed_) {
      const int v = raw.axes[kJoyAxisDpadV], h = raw.axes[kJoyAxisDpadH];
      if (v < -16000) selected_ = 0;       // ↑ M1
      else if (v > 16000) selected_ = 1;   // ↓ M2
      else if (h < -16000) selected_ = 2;  // ← M3
      else if (h > 16000) selected_ = 3;   // → M4
      if (raw.button(kJoyButtonAll)) selected_ = kJoyAll;  // R1: cả 4
    }
    if (gesture && !killed_) {
      if (selected_ < 0) why_ = "chưa chọn motor (mũi tên / R1)";
      else if (throttle > 0) why_ = "cần trái phải ở nửa dưới khi ARM";
      else {
        armed_ = true;
        why_.clear();
        idle_since_ = t;
      }
    }
  } else {
    if (throttle > 0) throttled_ = true;
    if (gesture) disarm("DISARM (L2 + R2)");
    else if (throttled_ && s <= kJoyDisarmStick) disarm("DISARM: cần trái xuống đáy");
    else if (throttle > 0) idle_since_ = -1;
    else if (idle_since_ < 0) idle_since_ = t;
    else if (t - idle_since_ >= kJoyAutoDisarmS) disarm("tự DISARM: ga 0 quá 10 s");
  }

  out.selected = selected_;
  if (!c) {
    out.status = "MẤT TAY CẦM: DISARMED";
  } else if (killed_) {
    out.status = "DỪNG (" + why_ + "): thả hết nút để mở khóa";
  } else if (!armed_) {
    std::string base = selected_ < 0 ? "Chọn motor: ↑M1 ↓M2 ←M3 →M4, R1 = cả 4" : "DISARMED: giữ L2 + R2 1 s (cần trái ở giữa hoặc dưới) để ARM";
    out.status = why_.empty() ? base : base + " [" + why_ + "]";
  } else {
    out.armed = true;
    if (throttle > 0) {
      out.rpm = 1000.0 + throttle * (max_rpm_ - 1000.0);
      const auto raw_cmd = static_cast<int16_t>(dronecan::rpm_to_raw_cmd(out.rpm));
      if (selected_ == kJoyAll) out.cmd.fill(raw_cmd);
      else out.cmd[static_cast<std::size_t>(selected_)] = raw_cmd;
      out.status = "ARMED, QUAY";
    } else {
      out.status = throttled_ ? "ARMED: ga 0 (kéo cần xuống đáy để DISARM)" : "ARMED: đẩy cần trái lên để tăng ga";
    }
  }
  return out;
}

}  // namespace drone

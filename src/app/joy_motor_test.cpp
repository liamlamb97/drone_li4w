#include "app/joy_motor_test.hpp"

#include <algorithm>

#include "hal/linux/dronecan_protocol.hpp"

namespace drone {

JoyMotorTest::JoyMotorTest(const Params& p, double max_rpm)
    : p_(p), max_rpm_(std::clamp(max_rpm, 1000.0, kJoyMaxRpmLimit)) {}

void JoyMotorTest::trip(const std::string& why) {
  killed_ = true;
  enabled_ = false;
  trip_why_ = why;
}

JoyMotorOut JoyMotorTest::update(const RawPilot& raw) {
  JoyMotorOut out;
  const bool r2 = raw.connected && raw.button(p_.button_arm_b);
  const bool kill = raw.connected && raw.button(p_.button_kill);
  // Cần trái dọc: lên = âm. s ∈ [-1, 1], nửa trên → ga 0..1.
  const double s = raw.connected ? -raw.axes[static_cast<std::size_t>(p_.axis_climb)] / 32767.0 : -1.0;
  const double throttle = std::clamp(s, 0.0, 1.0);

  if (kill) trip("KILL (L1)");
  if (killed_ && !kill && !r2) {
    killed_ = false;  // thả hết nút: mở khóa
    trip_why_.clear();
  }

  if (!r2) {
    enabled_ = false;
    for (int b = 0; b < 4; ++b)  // chỉ đổi motor khi không giữ R2
      if (raw.connected && raw.button(b)) selected_ = b;
  } else if (!r2_prev_ && !killed_ && selected_ >= 0 && throttle == 0.0) {
    enabled_ = true;  // bắt đầu hợp lệ: vừa bấm R2, cần ở nửa dưới
  }
  r2_prev_ = r2;

  out.selected = selected_;
  if (!raw.connected) {
    out.status = "MẤT TAY CẦM: dừng";
  } else if (killed_) {
    out.status = "DỪNG (" + trip_why_ + "): thả hết nút để mở khóa";
  } else if (selected_ < 0) {
    out.status = "Bấm nút 1..4 để chọn motor";
  } else if (!enabled_) {
    out.status = r2 ? "Thả R2, đưa cần trái xuống đáy, rồi giữ R2 lại" : "Giữ R2 (cần trái ở đáy) để cho phép quay";
  } else {
    out.armed = true;
    if (throttle > 0) {
      out.rpm = 1000.0 + throttle * (max_rpm_ - 1000.0);
      out.cmd[static_cast<std::size_t>(selected_)] = static_cast<int16_t>(dronecan::rpm_to_raw_cmd(out.rpm));
      out.status = "QUAY";
    } else {
      out.status = "Sẵn sàng: đẩy cần trái lên để tăng ga";
    }
  }
  return out;
}

}  // namespace drone

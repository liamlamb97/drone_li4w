#include "core/pilot_mapper.hpp"

#include <cmath>

namespace drone {

double PilotMapper::normalize(int16_t raw, double deadband) {
  double v = clamp(raw / 32767.0, -1.0, 1.0);
  double a = std::fabs(v);
  if (a <= deadband) return 0.0;
  return std::copysign((a - deadband) / (1.0 - deadband), v);
}

double PilotMapper::axis(const RawPilot& raw, int index) const {
  if (index < 0 || index >= RawPilot::kAxes) return 0.0;
  return normalize(raw.axes[index], p_.stick_deadband);
}

PilotCmd PilotMapper::update(const RawPilot& raw) const {
  PilotCmd c;
  c.link_ok = raw.connected;
  if (!raw.connected) return c;  // mất tay cầm: không tin trục hay nút nào nữa

  // Trục dọc: đẩy lên = âm, nên đổi dấu để "lên" = dương.
  c.climb = -axis(raw, p_.axis_climb);
  c.climb_active = c.climb != 0.0;

  const double max_tilt = deg2rad(p_.max_tilt_sp_deg);
  c.roll_sp = axis(raw, p_.axis_roll) * max_tilt;    // phải = dương = nghiêng phải
  c.pitch_sp = axis(raw, p_.axis_pitch) * max_tilt;  // đẩy lên = âm = chúi mũi (bay tới)
  // Giới hạn góc nghiêng TỔNG, không phải từng trục: gạt chéo góc từng cho 30° + 30°
  // = nghiêng 41°, quá tầm ToF, drone mất độ cao (bay tay 2026-11-23).
  const double n = std::hypot(c.roll_sp, c.pitch_sp);
  if (n > max_tilt) {
    c.roll_sp *= max_tilt / n;
    c.pitch_sp *= max_tilt / n;
  }
  c.yaw_rate_sp = p_.yaw_sign * axis(raw, p_.axis_yaw) * deg2rad(p_.max_yaw_rate_deg);

  c.arm_combo = raw.button(p_.button_arm_a) && raw.button(p_.button_arm_b);
  c.kill = raw.button(p_.button_kill);
  return c;
}

}  // namespace drone

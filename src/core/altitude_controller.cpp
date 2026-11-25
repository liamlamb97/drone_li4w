#include "core/altitude_controller.hpp"

#include <algorithm>

namespace drone {

double AltitudeController::vz_setpoint(double climb, double h) {
  double vz_sp;
  if (climb != 0.0) {
    vz_sp = climb > 0 ? climb * p_.climb_max_m_s : climb * p_.descent_max_m_s;
    h_sp_ = h;
  } else {
    vz_sp = p_.alt_kp * (h_sp_ - h);
  }
  // Trần: gần tới thì chậm dần (như đang giữ độ cao ở trần), không bao giờ đặt cao hơn trần.
  if (h_sp_ > p_.alt_max_m) h_sp_ = p_.alt_max_m;
  const double vz_ceiling = p_.alt_kp * (p_.alt_max_m - h);
  if (vz_sp > vz_ceiling) {
    vz_sp = vz_ceiling;
    if (climb != 0.0) h_sp_ = p_.alt_max_m;  // thả cần lúc này thì giữ ở trần
  }
  return clamp(vz_sp, -p_.descent_max_m_s, p_.climb_max_m_s);
}

double AltitudeController::collective(double vz_sp, double vz, double cos_tilt, double dt) {
  const double e = vz_sp - vz;
  i_ = clamp(i_ + p_.vz_ki * e * dt, -p_.vz_i_limit, p_.vz_i_limit);
  const double t = p_.hover_thrust_guess + p_.vz_kp * e + i_;
  return clamp(t / std::max(cos_tilt, 0.5), p_.collective_min, p_.collective_max);
}

}  // namespace drone

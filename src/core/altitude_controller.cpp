#include "core/altitude_controller.hpp"

#include <algorithm>
#include <cmath>

namespace drone {

double AltitudeController::ceiling_m() const {
  return hover_learned_ ? p_.alt_max_m : std::min(p_.alt_max_m, p_.alt_unlearned_max_m);
}

double AltitudeController::clamp_slow_zone(double vz_sp, double h) const {
  return h < p_.slow_zone_m ? std::max(vz_sp, -p_.touchdown_vz_m_s) : vz_sp;
}

double AltitudeController::vz_setpoint(double climb, double h, double dt) {
  const double ceiling = ceiling_m();
  double vz_sp;
  if (climb != 0.0) {
    vz_sp = climb > 0 ? climb * p_.climb_max_m_s : climb * p_.descent_max_m_s;
    h_sp_ = h;
  } else {
    vz_sp = p_.alt_kp * (h_sp_ - h);
  }
  // Trần: gần tới thì chậm dần, không bao giờ đặt cao hơn trần. Trần mềm chỉ chặt hơn luật tuyến tính.
  if (h_sp_ > ceiling) h_sp_ = ceiling;
  const double room = ceiling - h;
  double vz_ceiling = p_.alt_kp * room;
  if (room > 0) vz_ceiling = std::min(vz_ceiling, std::sqrt(2.0 * p_.ceiling_decel * room));
  if (vz_sp > vz_ceiling) {
    vz_sp = vz_ceiling;
    if (climb != 0.0) h_sp_ = ceiling;  // thả cần lúc này thì giữ ở trần
  }
  vz_sp = clamp(vz_sp, -p_.descent_max_m_s, p_.climb_max_m_s);
  if (slew_active_ && dt > 0) {
    const double step = p_.vz_sp_slew * dt;
    if (std::abs(vz_sp - slew_vz_) <= step) slew_active_ = false;
    else vz_sp = slew_vz_ + (vz_sp > slew_vz_ ? step : -step);
    slew_vz_ = vz_sp;
  }
  return clamp_slow_zone(vz_sp, h);  // vùng chậm thắng slew
}

double AltitudeController::collective(double vz_sp, double vz, double cos_tilt, double dt) {
  const double e = vz_sp - vz;
  i_ = clamp(i_ + p_.vz_ki * e * dt, -p_.vz_i_limit, p_.vz_i_limit);
  const double ff = (p_.use_hover_ref_ff && hover_ref_ > 0) ? hover_ref_ : p_.hover_thrust_guess;
  const double t = ff + p_.vz_kp * e + i_;
  return clamp(t / std::max(cos_tilt, 0.5), p_.collective_min, std::min(p_.collective_max, cap_));
}

}  // namespace drone

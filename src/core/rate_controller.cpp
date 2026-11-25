#include "core/rate_controller.hpp"

namespace drone {

double AxisPid::update(double sp, double meas, double dt, bool integrate, const PidGains& g,
                       double i_limit, double d_lpf_hz) {
  const double err = sp - meas;

  double d_raw = 0;
  if (has_prev_ && dt > 0) d_raw = -(meas - prev_meas_) / dt;
  prev_meas_ = meas;
  has_prev_ = true;
  const double rc = 1.0 / (2.0 * kPi * d_lpf_hz);
  const double alpha = dt / (dt + rc);
  d_filtered_ += alpha * (d_raw - d_filtered_);

  const double p_term = g.kp * err;
  const double d_term = g.kd * d_filtered_;
  if (integrate) {
    // Chống tích luỹ: không tích thêm theo chiều đang làm đầu ra bão hoà.
    const double candidate = clamp(integral_ + g.ki * err * dt, -i_limit, i_limit);
    const double out = p_term + candidate + d_term;
    const bool saturating = (out > 1.0 && err > 0) || (out < -1.0 && err < 0);
    if (!saturating) integral_ = candidate;
  }
  return clamp(p_term + integral_ + d_term, -1.0, 1.0);
}

Vec3 RateController::update(const Vec3& sp, const Vec3& rate, double dt, bool integrate) {
  const PidGains rp{p_.rate_rp_kp, p_.rate_rp_ki, p_.rate_rp_kd};
  const PidGains yw{p_.rate_yaw_kp, p_.rate_yaw_ki, 0.0};
  return {roll_.update(sp.x, rate.x, dt, integrate, rp, p_.i_limit, p_.d_lpf_hz),
          pitch_.update(sp.y, rate.y, dt, integrate, rp, p_.i_limit, p_.d_lpf_hz),
          yaw_.update(sp.z, rate.z, dt, integrate, yw, p_.i_limit, p_.d_lpf_hz)};
}

}  // namespace drone

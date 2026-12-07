#include "core/altitude_estimator.hpp"

#include <algorithm>
#include <cmath>

namespace drone {

void AltitudeEstimator::predict(const Quat& q, const Vec3& accel, double dt) {
  if (!initialized_ || !accel.finite()) return;
  // Lực riêng sang NED; đứng yên là (0, 0, −g). Gia tốc hướng lên = −(f_z + g).
  const double a_up = -(q.rotate(accel).z + kGravity) - bias_;
  h_ += vz_ * dt + 0.5 * a_up * dt * dt;
  vz_ += a_up * dt;
}

void AltitudeEstimator::correct(const RangeSample& s, const Quat& q) {
  if (!std::isfinite(s.range_m) || !std::isfinite(s.t) || s.range_m < 0) return;  // mẫu hỏng
  // Thành phần z (NED) của trục z thân = cos(nghiêng).
  const double cos_tilt = q.rotate(Vec3{0, 0, 1}).z;
  if (cos_tilt < std::cos(deg2rad(p_.range_max_tilt_deg))) return;
  const double h_meas = s.range_m * cos_tilt - p_.range_offset_m;

  // Mất độ cao quá lâu (hoặc lần đầu): lấy luôn số đo, không lọc.
  if (!estimate(s.t).valid) {
    initialized_ = true;
    h_ = h_meas;
    vz_ = 0;
    last_fix_t_ = s.t;
    fixes_ = 0;
    remember(s.t, h_meas);
    return;
  }
  const double e = h_meas - h_;
  if (std::fabs(e) > p_.range_reject_m) return;  // bay qua bàn ghế, phản xạ sai

  const double dt = clamp(s.t - last_fix_t_, 0.0, p_.range_timeout_s);
  const double tau = p_.alt_tau_s;
  h_ += 3.0 / tau * e * dt;
  vz_ += 3.0 / (tau * tau) * e * dt;
  bias_ -= 1.0 / (tau * tau * tau) * e * dt;
  last_fix_t_ = s.t;
  remember(s.t, h_meas);
}

void AltitudeEstimator::remember(double t, double h) {
  const auto i = static_cast<std::size_t>(fixes_ % kRing);
  fix_t_[i] = t;
  fix_h_[i] = h;
  ++fixes_;
}

void AltitudeEstimator::reacquire() {
  if (fixes_ == 0) return;
  const int n_all = std::min(fixes_, kRing);
  const auto last = static_cast<std::size_t>((fixes_ - 1) % kRing);
  const double t_last = fix_t_[last];
  double st = 0, sh = 0, stt = 0, sth = 0;
  int n = 0;
  for (int k = 0; k < n_all; ++k) {
    const auto i = static_cast<std::size_t>((fixes_ - 1 - k) % kRing);
    const double t = fix_t_[i] - t_last;
    if (t < -p_.tof_regain_s - 1e-9) break;
    st += t; sh += fix_h_[i]; stt += t * t; sth += t * fix_h_[i];
    ++n;
  }
  h_ = fix_h_[last];
  const double den = n * stt - st * st;
  vz_ = n >= 2 && den > 0 ? (n * sth - st * sh) / den : 0.0;
}

AltEstimate AltitudeEstimator::estimate(double now) const {
  AltEstimate a;
  a.h = h_;
  a.vz = vz_;
  a.valid = initialized_ && now - last_fix_t_ <= p_.range_timeout_s;
  return a;
}

}  // namespace drone

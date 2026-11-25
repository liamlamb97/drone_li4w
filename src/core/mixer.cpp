#include "core/mixer.hpp"

#include <algorithm>

namespace drone {

namespace {

struct Span { double lo, hi; double width() const { return hi - lo; } };

Span span_of(const MotorThrust& m) {
  auto [lo, hi] = std::minmax_element(m.begin(), m.end());
  return {*lo, *hi};
}

}  // namespace

MotorThrust Mixer::mix(double throttle, const Vec3& u, double t_min, double t_max) const {
  const double room = t_max - t_min;
  MotorThrust rp{}, yw{};
  for (int i = 0; i < kMotors; ++i) {
    rp[i] = kQuadX[i].roll * u.x + kQuadX[i].pitch * u.y;
    yw[i] = kQuadX[i].yaw * u.z;
  }

  // 1. Roll/pitch một mình đã tràn: thu nhỏ roll/pitch, bỏ yaw.
  double yaw_scale = 1.0;
  Span s_rp = span_of(rp);
  if (s_rp.width() > room) {
    double k = room / s_rp.width();
    for (auto& v : rp) v *= k;
    yaw_scale = 0.0;
  } else {
    // 2. Giảm yaw (chia đôi) tới khi roll/pitch + yaw vừa khoảng.
    for (int iter = 0; iter < 20; ++iter) {
      MotorThrust m{};
      for (int i = 0; i < kMotors; ++i) m[i] = rp[i] + yaw_scale * yw[i];
      if (span_of(m).width() <= room + 1e-12) break;
      yaw_scale *= 0.5;
      if (iter == 19) yaw_scale = 0.0;
    }
  }

  MotorThrust m{};
  for (int i = 0; i < kMotors; ++i) m[i] = rp[i] + yaw_scale * yw[i];

  // 3. Dịch ga tổng để mọi motor nằm trong [t_min, t_max].
  Span s = span_of(m);
  double t = clamp(throttle, t_min - s.lo, t_max - s.hi);

  MotorThrust out{};
  for (int i = 0; i < kMotors; ++i) out[i] = clamp(t + m[i], t_min, t_max);
  return out;
}

}  // namespace drone

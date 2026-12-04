#include "core/motor_rpm.hpp"

#include <algorithm>
#include <cmath>

namespace drone {

double thrust_to_rpm(double t, const Params& p) {
  if (!std::isfinite(t) || t <= 0.0) return 0.0;
  return std::max(p.motor_rpm_min, p.motor_rpm_max * std::sqrt(std::min(t, 1.0)));
}

}  // namespace drone

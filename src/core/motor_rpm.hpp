#pragma once
// Đổi lực đẩy chuẩn hoá (0..1) sang vòng/phút theo luật căn bậc hai: thrust ~ rpm^2.

#include "core/params.hpp"

namespace drone {

// t <= 0 hoặc không hữu hạn -> 0 (dừng). t > 0 -> max(motor_rpm_min, motor_rpm_max * sqrt(min(t, 1))).
double thrust_to_rpm(double t, const Params& p);

}  // namespace drone

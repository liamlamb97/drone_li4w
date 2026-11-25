#pragma once
// Mixer Quad X, hệ FRD. Thứ tự motor theo ArduPilot (đánh số từ 0):
//   M0 trước-phải CCW, M1 sau-trái CCW, M2 trước-trái CW, M3 sau-phải CW.

#include "core/types.hpp"

namespace drone {

struct MixRow { double roll, pitch, yaw; };

// t_i = T + R_i·u_roll + P_i·u_pitch + Y_i·u_yaw
// roll+  (nghiêng phải) → motor trái mạnh hơn
// pitch+ (ngóc mũi)     → motor trước mạnh hơn
// yaw+   (quay phải, CW nhìn từ trên) → motor CCW mạnh hơn (phản lực quay thân theo CW)
constexpr std::array<MixRow, kMotors> kQuadX = {{
    {-1, +1, +1},  // M0 trước-phải CCW
    {+1, -1, +1},  // M1 sau-trái  CCW
    {+1, +1, -1},  // M2 trước-trái CW
    {-1, -1, -1},  // M3 sau-phải  CW
}};

class Mixer {
 public:
  // throttle: ga tổng 0..1. u: mô-men chuẩn hoá (roll, pitch, yaw).
  // Ưu tiên roll/pitch: nếu tràn, giảm phần yaw trước, rồi thu nhỏ roll/pitch,
  // cuối cùng dịch ga tổng cho vừa [t_min, t_max].
  MotorThrust mix(double throttle, const Vec3& u, double t_min, double t_max = 1.0) const;
};

}  // namespace drone

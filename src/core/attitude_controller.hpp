#pragma once
// Vòng ngoài: sai số góc → tốc độ quay đặt (mục 4.3).
// Roll/pitch: P theo góc Euler. Yaw: lấy thẳng tốc độ đặt từ cần (chế độ rate).

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

class AttitudeController {
 public:
  explicit AttitudeController(const Params& p) : p_(p) {}
  Vec3 update(const Euler& att, double roll_sp, double pitch_sp, double yaw_rate_sp) const;

 private:
  const Params& p_;
};

}  // namespace drone

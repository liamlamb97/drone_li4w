#include "core/attitude_controller.hpp"

namespace drone {

Vec3 AttitudeController::update(const Euler& att, double roll_sp, double pitch_sp,
                                double yaw_rate_sp) const {
  const double lim = deg2rad(p_.max_rate_sp_deg);
  return {clamp(p_.att_kp * (roll_sp - att.roll), -lim, lim),
          clamp(p_.att_kp * (pitch_sp - att.pitch), -lim, lim),
          clamp(yaw_rate_sp, -lim, lim)};
}

}  // namespace drone

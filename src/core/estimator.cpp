#include "core/estimator.hpp"

#include <cmath>

namespace drone {

Euler Estimator::tilt_from_accel(const Vec3& f) {
  // Đứng yên: f = Rᵀ·(0, 0, -g)  ⇒  f_x = g·sinθ,  f_y = -g·sinφ·cosθ,  f_z = -g·cosφ·cosθ
  Euler e;
  e.roll = std::atan2(-f.y, -f.z);
  e.pitch = std::atan2(f.x, std::sqrt(f.y * f.y + f.z * f.z));
  return e;
}

void Estimator::update(const ImuSample& s, double dt, bool in_flight) {
  if (!initialized_) {
    q_ = Quat::from_euler(tilt_from_accel(s.accel));
    initialized_ = true;
    rates_ = s.gyro - bias_;
    return;
  }

  const Vec3 gyro = s.gyro - bias_;
  Vec3 omega = gyro;
  const double a_norm = s.accel.norm();
  const bool accel_usable =
      a_norm > 0 && std::fabs(a_norm - kGravity) < p_.accel_reject_g * kGravity;
  if (accel_usable) {
    // Hướng lực riêng mong đợi trong thân khi đứng yên: Rᵀ·(0, 0, -1).
    const Vec3 v_est = q_.rotate_inv({0, 0, -1});
    const Vec3 v_meas = s.accel * (1.0 / a_norm);
    const Vec3 e = v_meas.cross(v_est);  // xoay v_est về phía v_meas
    if (!in_flight) integral_ += e * (p_.mahony_ki * dt);
    omega += e * (in_flight ? p_.mahony_kp_flight : p_.mahony_kp) + integral_;
  } else {
    omega += integral_;
  }

  // q̇ = ½·q ⊗ (0, ω)
  const Quat dq{0, omega.x, omega.y, omega.z};
  const Quat qd = q_ * dq;
  q_ = Quat{q_.w + 0.5 * qd.w * dt, q_.x + 0.5 * qd.x * dt, q_.y + 0.5 * qd.y * dt,
            q_.z + 0.5 * qd.z * dt}
           .normalized();
  rates_ = gyro + integral_;
}

void GyroCalibrator::update(const ImuSample& s, double dt) {
  const bool still = s.gyro.norm() < p_.gyro_still_rad_s &&
                     std::fabs(s.accel.norm() - kGravity) < p_.accel_still_g * kGravity;
  if (!still) {
    still_s_ = 0;
    return;
  }
  if (!started_) {
    mean_ = s.gyro;
    f_mean_ = -s.accel.z;
    started_ = true;
  } else {
    mean_ += (s.gyro - mean_) * (dt / (p_.gyro_cal_tau_s + dt));
    f_mean_ += (-s.accel.z - f_mean_) * (dt / (p_.gyro_cal_tau_s + dt));
  }
  still_s_ += dt;
}

}  // namespace drone

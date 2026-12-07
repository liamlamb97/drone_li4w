#pragma once
// Bộ lọc Mahony: gyro + accel → hướng (quaternion thân FRD → đất NED).
// Công thức: mục 4.2 trong docs/design/controller_architecture.html.
// Không dùng la bàn, nên yaw chỉ tích phân gyro và trôi chậm.

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

struct AttitudeEstimate {
  Quat q;
  Euler euler;   // rad
  Vec3 rates;    // rad/s, gyro đã trừ bias ước lượng
};

class Estimator {
 public:
  explicit Estimator(const Params& p) : p_(p) {}

  // Mẫu đầu tiên đặt roll/pitch thẳng từ accel; các mẫu sau chạy Mahony.
  // in_flight = true: dùng mahony_kp_flight và ngừng tích phân (xem params.hpp).
  void update(const ImuSample& s, double dt, bool in_flight = false);
  void reset() { q_ = Quat{}; integral_ = Vec3{}; rates_ = Vec3{}; initialized_ = false; }
  void set_attitude(const Quat& q) { q_ = q; initialized_ = true; }
  // Đặt bias đã hiệu chuẩn; xoá tích phân Mahony để không bù bias hai lần.
  void set_gyro_bias(const Vec3& b) { bias_ = b; integral_ = Vec3{}; }

  bool initialized() const { return initialized_; }
  AttitudeEstimate estimate() const { return {q_, q_.to_euler(), rates_}; }

  // Roll, pitch suy từ lực riêng đo được (FRD), giả sử không gia tốc.
  static Euler tilt_from_accel(const Vec3& accel);

 private:
  const Params& p_;
  Quat q_;
  Vec3 integral_;  // tích phân sai số, rad/s (≈ -bias gyro)
  Vec3 rates_;
  Vec3 bias_;      // bias gyro đã hiệu chuẩn, rad/s
  bool initialized_ = false;
};

// Ước lượng bias gyro khi đứng yên: trung bình trượt của gyro. Cùng lúc đo f_bias = mean(f_z) − g
// (lực riêng trục z thân hướng lên, §17.2).
class GyroCalibrator {
 public:
  explicit GyroCalibrator(const Params& p) : p_(p) {}
  void update(const ImuSample& s, double dt);
  bool ready() const { return still_s_ >= p_.gyro_cal_s; }
  bool still() const { return still_s_ > 0; }  // mẫu cuối đứng yên
  Vec3 bias() const { return mean_; }
  double f_bias() const { return f_mean_ - kGravity; }

 private:
  const Params& p_;
  Vec3 mean_;
  double f_mean_ = kGravity;
  double still_s_ = 0;
  bool started_ = false;
};

}  // namespace drone

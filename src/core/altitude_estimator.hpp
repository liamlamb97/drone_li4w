#pragma once
// Độ cao và vận tốc đứng từ ToF nhìn xuống + accel: lọc bù bậc 3.
// Accel cho phần nhanh (nhưng tích phân thì trôi), ToF cho phần chậm (50 Hz, nhiễu),
// đồng thời học bias accel theo trục đứng. Công thức: mục 4.8 trong thiết kế.

#include <array>

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

class AltitudeEstimator {
 public:
  explicit AltitudeEstimator(const Params& p) : p_(p) {}

  // Mỗi chu kỳ IMU. q: thân → NED, accel: lực riêng trong thân (FRD).
  void predict(const Quat& q, const Vec3& accel, double dt);
  // Mỗi mẫu ToF. Bỏ mẫu khi nghiêng quá nhiều hoặc lệch dự đoán quá xa.
  void correct(const RangeSample& s, const Quat& q);

  AltEstimate estimate(double now) const;
  // Bias đứng (m/s², trục lên) học khi có ToF; mất ToF thì không có mẫu sửa nên tự đóng băng (§20.1).
  double accel_bias() const { return bias_; }
  // Số mẫu ToF được nhận liên tiếp từ lần lấy lại gần nhất (sau khi mất / lần đầu).
  int fixes_since_reacquired() const { return fixes_; }
  // Chuyển từ dự phòng về có ToF (§16.7): h = mẫu mới nhất, vz = độ dốc bình phương tối thiểu các mẫu
  // trong tof_regain_s gần nhất (không đặt 0).
  void reacquire();

 private:
  const Params& p_;
  bool initialized_ = false;
  double h_ = 0, vz_ = 0, bias_ = 0;  // trục lên
  double last_fix_t_ = -1;            // tem của mẫu ToF được dùng gần nhất
  int fixes_ = 0;
  static constexpr int kRing = 16;    // > tof_regain_s · 30 Hz
  std::array<double, kRing> fix_t_{}, fix_h_{};
  void remember(double t, double h);
};

}  // namespace drone

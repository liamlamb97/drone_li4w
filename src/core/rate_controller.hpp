#pragma once
// Vòng trong: PID tốc độ quay (mục 4.4). Đầu ra u chuẩn hoá -1..1 cho mixer.
// D tính trên giá trị đo (không giật khi setpoint đổi), lọc thông thấp bậc 1.

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

struct PidGains { double kp, ki, kd; };

class AxisPid {
 public:
  double update(double sp, double meas, double dt, bool integrate, const PidGains& g,
                double i_limit, double d_lpf_hz);
  void reset() { *this = AxisPid(); }
  double integral() const { return integral_; }

 private:
  double integral_ = 0;
  double d_filtered_ = 0;
  double prev_meas_ = 0;
  bool has_prev_ = false;
};

class RateController {
 public:
  explicit RateController(const Params& p) : p_(p) {}

  // integrate = false: không tích luỹ (đang trên mặt đất / chưa bay).
  Vec3 update(const Vec3& rate_sp, const Vec3& rate, double dt, bool integrate);
  void reset() { roll_.reset(); pitch_.reset(); yaw_.reset(); }
  Vec3 integrals() const { return {roll_.integral(), pitch_.integral(), yaw_.integral()}; }

 private:
  const Params& p_;
  AxisPid roll_, pitch_, yaw_;
};

}  // namespace drone

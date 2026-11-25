#pragma once
// Giữ độ cao: cần trái → vận tốc đứng đặt → PI vận tốc → ga tổng.
// Gạt cần: bay theo vận tốc, độ cao đặt bám theo độ cao hiện tại.
// Thả cần: giữ độ cao đặt (P độ cao). Sơ đồ: mục 4.8 trong thiết kế.

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

class AltitudeController {
 public:
  explicit AltitudeController(const Params& p) : p_(p) {}

  // Giữ độ cao h từ giờ (lúc cất cánh, lúc phi công lấy lại điều khiển).
  void hold(double h) { h_sp_ = h; }
  // Xoá tích phân (lúc cất cánh).
  void reset() { i_ = 0; }

  // climb: -1..1 từ cần trái (0 = thả cần). Trả về v_z đặt, m/s, dương = lên.
  double vz_setpoint(double climb, double h);
  // Ga tổng 0..1 để đạt v_z đặt. cos_tilt: bù lực đẩy bị nghiêng đi.
  double collective(double vz_sp, double vz, double cos_tilt, double dt);

  double h_sp() const { return h_sp_; }

 private:
  const Params& p_;
  double h_sp_ = 0;
  double i_ = 0;
};

}  // namespace drone

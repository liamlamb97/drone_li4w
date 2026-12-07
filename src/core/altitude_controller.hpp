#pragma once
// Giữ độ cao: cần trái → vận tốc đứng đặt → PI vận tốc → ga tổng.
// Gạt cần: bay theo vận tốc, độ cao đặt bám theo độ cao hiện tại.
// Thả cần: giữ độ cao đặt (P độ cao). Sơ đồ: mục 4.8 trong thiết kế.

#include <cmath>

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

  // Ga hover thật (đơn vị lực đứng) dùng làm feedforward; chỉ có tác dụng khi use_hover_ref_ff = 1.
  void set_hover_ref(double r) { hover_ref_ = r; }
  // Đã học xong ga hover: bỏ giới hạn alt_unlearned_max_m.
  void set_hover_learned(bool l) { hover_learned_ = l; }
  // Trần độ cao đang áp dụng, m.
  double ceiling_m() const;
  // Bắt đầu dịu vz đặt từ vz đo (lúc ToF có lại), tốc độ vz_sp_slew, tới khi chạm lệnh phi công.
  void begin_slew(double vz_measured) { slew_vz_ = vz_measured; slew_active_ = true; }
  // Trần ga sau khi ToF có lại từ dự phòng (§19.2: regain_collective_max_ratio·hover_ref); INFINITY = tắt.
  void set_collective_cap(double c) { cap_ = c; }
  // Vùng chậm: dưới slow_zone_m không hạ nhanh hơn touchdown_vz_m_s.
  double clamp_slow_zone(double vz_sp, double h) const;

  // climb: -1..1 từ cần trái (0 = thả cần). Trả về v_z đặt, m/s, dương = lên.
  // dt > 0 và đang slew: vz đặt đổi tối đa vz_sp_slew·dt mỗi chu kỳ.
  double vz_setpoint(double climb, double h, double dt = 0);
  // Ga tổng 0..1 để đạt v_z đặt. cos_tilt: bù lực đẩy bị nghiêng đi.
  double collective(double vz_sp, double vz, double cos_tilt, double dt);

  double h_sp() const { return h_sp_; }
  bool hover_learned() const { return hover_learned_; }
  double hover_ref() const { return hover_ref_; }

 private:
  const Params& p_;
  double h_sp_ = 0;
  double i_ = 0;
  double hover_ref_ = 0;
  bool hover_learned_ = false;
  bool slew_active_ = false;
  double slew_vz_ = 0;
  double cap_ = INFINITY;
};

}  // namespace drone

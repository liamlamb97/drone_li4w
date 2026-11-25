#pragma once
// Tay cầm (trục, nút thô) → PilotCmd, Mode 2.
// Cần trái dọc là lệnh lên/xuống -1..1; thả cần (giữa) = giữ độ cao.

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

class PilotMapper {
 public:
  explicit PilotMapper(const Params& p) : p_(p) {}

  PilotCmd update(const RawPilot& raw) const;

  // Trục thô → -1..1 sau deadband (đầu ra liên tục từ mép deadband).
  static double normalize(int16_t raw, double deadband);

 private:
  double axis(const RawPilot& raw, int index) const;

  const Params& p_;
};

}  // namespace drone

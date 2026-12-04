// AT1: SafeCommand chỉ SafetyGate tạo được. File này PHẢI lỗi biên dịch (lỗi "private").
// Với -DCONTROL=1 dòng cấm bị bỏ và file PHẢI biên dịch được (chứng minh lỗi là do ctor).
#include "core/safety_gate.hpp"

int main() {
  drone::Params p;
  drone::SafetyGate gate(p);
  const drone::SafeCommand ok = gate.apply(drone::FlightState::Disarmed, drone::MotorThrust{});
#ifndef CONTROL
  const drone::SafeCommand bad(drone::MotorThrust{1, 1, 1, 1}, drone::MotorRpm{}, true, false);
  (void)bad;
#endif
  return ok.armed() ? 1 : 0;
}

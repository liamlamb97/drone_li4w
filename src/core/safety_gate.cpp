#include "core/safety_gate.hpp"

#include <cmath>

namespace drone {

SafeCommand SafetyGate::apply(FlightState state, const MotorThrust& requested) {
  MotorThrust out{};
  switch (state) {
    case FlightState::Disarmed:
    case FlightState::Fault:
      return SafeCommand(out);
    case FlightState::Starting:
    case FlightState::Armed:
      out.fill(p_.idle_thrust);
      return SafeCommand(out);
    case FlightState::Flying:
    case FlightState::Landing:
    case FlightState::AltManual:
    case FlightState::BlindLanding:
      for (int i = 0; i < kMotors; ++i) {
        if (!std::isfinite(requested[i])) {
          ++non_finite_count_;
          return SafeCommand(MotorThrust{});
        }
        out[i] = clamp(requested[i], 0.0, 1.0);
      }
      return SafeCommand(out);
  }
  return SafeCommand(MotorThrust{});
}

}  // namespace drone

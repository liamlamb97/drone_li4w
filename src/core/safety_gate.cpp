#include "core/safety_gate.hpp"

#include <cmath>

#include "core/motor_rpm.hpp"

namespace drone {

SafeCommand SafetyGate::make(const MotorThrust& t, FlightState state) const {
  MotorRpm rpm{};
  for (int i = 0; i < kMotors; ++i) rpm[i] = thrust_to_rpm(t[i], p_);
  return SafeCommand(t, rpm, motors_on(state), false);
}

SafeCommand SafetyGate::apply(FlightState state, const MotorThrust& requested) {
  MotorThrust out{};
  switch (state) {
    case FlightState::Disarmed:
    case FlightState::Fault:
      return make(out, state);
    case FlightState::Starting:
    case FlightState::Armed:
      out.fill(p_.idle_thrust);
      return make(out, state);
    case FlightState::Flying:
    case FlightState::Landing:
    case FlightState::AltManual:
    case FlightState::BlindLanding:
      for (int i = 0; i < kMotors; ++i) {
        if (!std::isfinite(requested[i])) {
          ++non_finite_count_;
          return SafeCommand(MotorThrust{}, MotorRpm{}, false, true);
        }
        out[i] = clamp(requested[i], 0.0, 1.0);
      }
      return make(out, state);
  }
  return SafeCommand(MotorThrust{}, MotorRpm{}, false, false);
}

}  // namespace drone

#include <gtest/gtest.h>

#include <cmath>

#include "core/safety_gate.hpp"

using namespace drone;

TEST(SafetyGate, OffStatesGiveZero) {
  Params p;
  SafetyGate g(p);
  const MotorThrust full{1, 1, 1, 1};
  for (auto s : {FlightState::Disarmed, FlightState::Fault}) {
    const SafeCommand c = g.apply(s, full);
    for (double v : c.thrust()) EXPECT_EQ(v, 0.0);
  }
}

TEST(SafetyGate, ArmedGivesIdleRegardlessOfRequest) {
  Params p;
  SafetyGate g(p);
  const SafeCommand c = g.apply(FlightState::Armed, {1, 1, 1, 1});
  for (double v : c.thrust()) EXPECT_EQ(v, p.idle_thrust);
}

TEST(SafetyGate, FlyingClampsToUnitRange) {
  Params p;
  SafetyGate g(p);
  const auto t = g.apply(FlightState::Flying, {1.5, -0.2, 0.4, 0.6}).thrust();
  EXPECT_EQ(t[0], 1.0);
  EXPECT_EQ(t[1], 0.0);
  EXPECT_EQ(t[2], 0.4);
}

TEST(SafetyGate, NonFiniteCutsAllMotors) {
  Params p;
  SafetyGate g(p);
  const auto t = g.apply(FlightState::Flying, {0.5, NAN, 0.5, 0.5}).thrust();
  for (double v : t) EXPECT_EQ(v, 0.0);
  EXPECT_EQ(g.non_finite_count(), 1);
}

// SafeCommand không tạo được ngoài SafetyGate: dòng dưới phải lỗi biên dịch.
// SafeCommand bad(MotorThrust{1, 1, 1, 1});
static_assert(!std::is_constructible_v<SafeCommand, MotorThrust>,
              "chỉ SafetyGate được tạo SafeCommand");

TEST(Types, AirborneAndMotorsOnCoverEveryState) {
  const FlightState all[] = {FlightState::Disarmed, FlightState::Armed,        FlightState::Flying,
                             FlightState::Landing,  FlightState::Fault,        FlightState::Starting,
                             FlightState::AltManual, FlightState::BlindLanding};
  for (FlightState s : all) {
    const bool air = s == FlightState::Flying || s == FlightState::Landing ||
                     s == FlightState::AltManual || s == FlightState::BlindLanding;
    EXPECT_EQ(airborne(s), air) << to_string(s);
    EXPECT_EQ(motors_on(s), air || s == FlightState::Starting || s == FlightState::Armed)
        << to_string(s);
    EXPECT_STRNE(to_string(s), "?");
  }
}

TEST(Types, EscSummaryDefaultIsNotReady) {
  const EscSummary d{};
  EXPECT_FALSE(d.ready);
  EXPECT_FALSE(d.spinning);
  EXPECT_FALSE(d.stalled);
  const EscSummary h = EscSummary::healthy();
  EXPECT_TRUE(h.ready);
  EXPECT_TRUE(h.spinning);
  EXPECT_FALSE(h.stalled);
}

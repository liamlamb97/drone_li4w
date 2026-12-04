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

// ---- M2: SafeCommand mang rpm + armed ----
#include "core/motor_rpm.hpp"

TEST(TC4_Gate, StartingAndArmedGiveIdle) {
  Params p;
  SafetyGate g(p);
  for (auto s : {FlightState::Starting, FlightState::Armed}) {
    const SafeCommand c = g.apply(s, {1, 1, 1, 1});
    for (int i = 0; i < kMotors; ++i) {
      EXPECT_EQ(c.thrust()[i], p.idle_thrust) << to_string(s);
      EXPECT_NEAR(c.rpm()[i], 1856.0, 0.1) << to_string(s);
    }
    EXPECT_TRUE(c.armed()) << to_string(s);
    EXPECT_FALSE(c.non_finite());
  }
}

TEST(AT1_Gate, SafeCommandCtorIsPrivate) {
  static_assert(!std::is_constructible_v<SafeCommand, MotorThrust>);
  static_assert(!std::is_constructible_v<SafeCommand, MotorThrust, MotorRpm, bool, bool>);
  static_assert(!std::is_constructible_v<SafeCommand, MotorThrust, MotorRpm, bool>);
  static_assert(std::is_copy_constructible_v<SafeCommand>);
  SUCCEED();
}

TEST(AT1_Gate, ArmedFlagFollowsMotorsOnForEveryState) {
  Params p;
  SafetyGate g(p);
  const FlightState all[] = {FlightState::Disarmed, FlightState::Armed,        FlightState::Flying,
                             FlightState::Landing,  FlightState::Fault,        FlightState::Starting,
                             FlightState::AltManual, FlightState::BlindLanding};
  for (FlightState s : all) {
    const SafeCommand c = g.apply(s, {0.3, 0.3, 0.3, 0.3});
    EXPECT_EQ(c.armed(), motors_on(s)) << to_string(s);
    if (!motors_on(s)) {
      for (int i = 0; i < kMotors; ++i) {
        EXPECT_EQ(c.thrust()[i], 0.0) << to_string(s);
        EXPECT_EQ(c.rpm()[i], 0.0) << to_string(s);
      }
    }
  }
}

TEST(TC4_Gate, RpmFollowsThrustInAirborneStates) {
  Params p;
  SafetyGate g(p);
  for (auto s : {FlightState::Flying, FlightState::Landing, FlightState::AltManual,
                 FlightState::BlindLanding}) {
    const SafeCommand c = g.apply(s, {1.5, -0.2, 0.25, 0.6});
    EXPECT_EQ(c.thrust()[0], 1.0);
    EXPECT_EQ(c.thrust()[1], 0.0);
    for (int i = 0; i < kMotors; ++i) EXPECT_EQ(c.rpm()[i], thrust_to_rpm(c.thrust()[i], p));
    EXPECT_EQ(c.rpm()[1], 0.0);
    EXPECT_NEAR(c.rpm()[2], 4150.0, 1e-9);
    EXPECT_TRUE(c.armed());
  }
}

TEST(AT6_Gate, NonFiniteFlagsZeroesAndDisarmsCommand) {
  Params p;
  SafetyGate g(p);
  const SafeCommand c = g.apply(FlightState::Flying, {0.5, NAN, 0.5, 0.5});
  for (int i = 0; i < kMotors; ++i) {
    EXPECT_EQ(c.thrust()[i], 0.0);
    EXPECT_EQ(c.rpm()[i], 0.0);
  }
  EXPECT_TRUE(c.non_finite());
  EXPECT_FALSE(c.armed());
  const SafeCommand ok = g.apply(FlightState::Flying, {0.5, 0.5, 0.5, 0.5});
  EXPECT_FALSE(ok.non_finite());
}

TEST(AT1_Gate, AllOffIsZeroAndDisarmed) {
  const SafeCommand c = SafetyGate::all_off();
  for (int i = 0; i < kMotors; ++i) {
    EXPECT_EQ(c.thrust()[i], 0.0);
    EXPECT_EQ(c.rpm()[i], 0.0);
  }
  EXPECT_FALSE(c.armed());
  EXPECT_FALSE(c.non_finite());
}

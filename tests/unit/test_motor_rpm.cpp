#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "core/motor_rpm.hpp"

using namespace drone;

TEST(TC4_Rpm, IdleThrust0p05Gives1856) {
  Params p;
  EXPECT_NEAR(thrust_to_rpm(0.05, p), 1856.0, 0.1);
}

TEST(TC4_Rpm, FloorAt1000) {
  Params p;
  EXPECT_DOUBLE_EQ(thrust_to_rpm(1e-6, p), p.motor_rpm_min);
  EXPECT_DOUBLE_EQ(thrust_to_rpm(0.001, p), 1000.0);
}

TEST(TC4_Rpm, NonFiniteAndNegativeGiveZero) {
  Params p;
  EXPECT_EQ(thrust_to_rpm(0.0, p), 0.0);
  EXPECT_EQ(thrust_to_rpm(-0.3, p), 0.0);
  EXPECT_EQ(thrust_to_rpm(std::numeric_limits<double>::quiet_NaN(), p), 0.0);
  EXPECT_EQ(thrust_to_rpm(std::numeric_limits<double>::infinity(), p), 0.0);
  EXPECT_EQ(thrust_to_rpm(-std::numeric_limits<double>::infinity(), p), 0.0);
}

TEST(TC4_Rpm, ClampsAtOne) {
  Params p;
  EXPECT_DOUBLE_EQ(thrust_to_rpm(1.0, p), p.motor_rpm_max);
  EXPECT_DOUBLE_EQ(thrust_to_rpm(7.5, p), p.motor_rpm_max);
}

TEST(TC4_Rpm, SqrtLaw) {
  Params p;
  EXPECT_NEAR(thrust_to_rpm(0.25, p), p.motor_rpm_max * 0.5, 1e-9);
  EXPECT_NEAR(thrust_to_rpm(0.64, p), p.motor_rpm_max * 0.8, 1e-9);
  p.motor_rpm_max = 6000;
  EXPECT_NEAR(thrust_to_rpm(0.25, p), 3000.0, 1e-9);
}

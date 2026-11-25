#include <gtest/gtest.h>

#include <algorithm>

#include "core/mixer.hpp"

using namespace drone;

namespace {
constexpr int M0 = 0, M1 = 1, M2 = 2, M3 = 3;  // fr ccw, rl ccw, fl cw, rr cw
Mixer mixer;
}  // namespace

TEST(Mixer, NoTorqueGivesEqualThrust) {
  const auto t = mixer.mix(0.5, {0, 0, 0}, 0.05);
  for (double v : t) EXPECT_DOUBLE_EQ(v, 0.5);
}

TEST(Mixer, PositiveRollRaisesLeftMotors) {
  const auto t = mixer.mix(0.5, {0.1, 0, 0}, 0.05);
  EXPECT_GT(t[M1], t[M0]);  // trái > phải
  EXPECT_GT(t[M2], t[M3]);
  EXPECT_NEAR(t[M2] - t[M0], 0.2, 1e-12);
}

TEST(Mixer, PositivePitchRaisesFrontMotors) {
  const auto t = mixer.mix(0.5, {0, 0.1, 0}, 0.05);
  EXPECT_GT(t[M0], t[M3]);
  EXPECT_GT(t[M2], t[M1]);
}

TEST(Mixer, PositiveYawRaisesCcwMotors) {
  const auto t = mixer.mix(0.5, {0, 0, 0.1}, 0.05);
  EXPECT_GT(t[M0], t[M2]);
  EXPECT_GT(t[M1], t[M3]);
}

TEST(Mixer, OutputStaysInRange) {
  for (double thr : {0.0, 0.5, 1.0}) {
    const auto t = mixer.mix(thr, {0.9, -0.8, 0.9}, 0.05);
    for (double v : t) {
      EXPECT_GE(v, 0.05);
      EXPECT_LE(v, 1.0);
    }
  }
}

TEST(Mixer, HighThrottleKeepsRollDifferential) {
  // Ga gần tối đa: phải hy sinh ga tổng, giữ nguyên chênh lệch roll.
  const auto t = mixer.mix(0.98, {0.1, 0, 0}, 0.05);
  EXPECT_NEAR(t[M2] - t[M0], 0.2, 1e-9);
  EXPECT_LE(*std::max_element(t.begin(), t.end()), 1.0);
}

TEST(Mixer, YawIsSacrificedBeforeRoll) {
  // Roll 0.4 cần khoảng 0.8; còn 0.95 chỗ, yaw 0.4 không vừa → yaw bị giảm, roll giữ nguyên.
  const auto t = mixer.mix(0.5, {0.4, 0, 0.4}, 0.05);
  const double roll_diff = (t[M1] + t[M2] - t[M0] - t[M3]) / 4;
  const double yaw_diff = (t[M0] + t[M1] - t[M2] - t[M3]) / 4;
  EXPECT_NEAR(roll_diff, 0.4, 1e-9);
  EXPECT_LT(yaw_diff, 0.4);
  EXPECT_GT(yaw_diff, 0.0);
}

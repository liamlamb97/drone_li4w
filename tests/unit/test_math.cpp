#include <gtest/gtest.h>

#include "core/math.hpp"

using namespace drone;

TEST(Math, EulerRoundTrip) {
  const Euler e{deg2rad(10), deg2rad(-20), deg2rad(135)};
  const Euler r = Quat::from_euler(e).to_euler();
  EXPECT_NEAR(r.roll, e.roll, 1e-9);
  EXPECT_NEAR(r.pitch, e.pitch, 1e-9);
  EXPECT_NEAR(r.yaw, e.yaw, 1e-9);
}

TEST(Math, YawRightPointsNoseEast) {
  // NED: x Bắc, y Đông. Yaw +90° (quay phải) → mũi (x thân) chỉ về Đông.
  const Vec3 nose = Quat::from_euler({0, 0, deg2rad(90)}).rotate({1, 0, 0});
  EXPECT_NEAR(nose.x, 0, 1e-9);
  EXPECT_NEAR(nose.y, 1, 1e-9);
}

TEST(Math, PitchUpRaisesNose) {
  // Pitch + = ngóc mũi: mũi có thành phần z âm (lên, vì z NED hướng xuống).
  const Vec3 nose = Quat::from_euler({0, deg2rad(30), 0}).rotate({1, 0, 0});
  EXPECT_LT(nose.z, -0.4);
}

TEST(Math, RollRightLowersRightSide) {
  // Roll + = nghiêng phải: cánh phải (y thân) đi xuống (z NED dương).
  const Vec3 right = Quat::from_euler({deg2rad(30), 0, 0}).rotate({0, 1, 0});
  EXPECT_GT(right.z, 0.4);
}

TEST(Math, RotateInvUndoesRotate) {
  const Quat q = Quat::from_euler({0.3, -0.2, 1.0});
  const Vec3 v{1, 2, 3};
  const Vec3 r = q.rotate_inv(q.rotate(v));
  EXPECT_NEAR(r.x, 1, 1e-9);
  EXPECT_NEAR(r.y, 2, 1e-9);
  EXPECT_NEAR(r.z, 3, 1e-9);
}

TEST(Math, TiltCombinesRollAndPitch) {
  EXPECT_NEAR(tilt_of({0, 0, 1.0}), 0, 1e-12);
  EXPECT_NEAR(tilt_of({deg2rad(30), 0, 0}), deg2rad(30), 1e-9);
  EXPECT_GT(tilt_of({deg2rad(30), deg2rad(30), 0}), deg2rad(40));
}

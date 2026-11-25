#include <gtest/gtest.h>

#include "core/attitude_controller.hpp"
#include "core/rate_controller.hpp"

using namespace drone;

TEST(RateController, ProportionalSign) {
  Params p;
  RateController rc(p);
  const Vec3 u = rc.update({1.0, -1.0, 0.5}, {0, 0, 0}, 0.005, false);
  EXPECT_NEAR(u.x, p.rate_rp_kp, 1e-12);
  EXPECT_NEAR(u.y, -p.rate_rp_kp, 1e-12);
  EXPECT_NEAR(u.z, 0.5 * p.rate_yaw_kp, 1e-12);
}

TEST(RateController, NoIntegrationOnGround) {
  Params p;
  RateController rc(p);
  for (int i = 0; i < 1000; ++i) rc.update({1, 1, 1}, {}, 0.005, false);
  EXPECT_EQ(rc.integrals().x, 0.0);
}

TEST(RateController, IntegralIsLimited) {
  Params p;
  RateController rc(p);
  for (int i = 0; i < 100000; ++i) rc.update({0.5, 0, 0}, {}, 0.005, true);
  EXPECT_LE(rc.integrals().x, p.i_limit + 1e-12);
}

TEST(RateController, NoDerivativeKickOnSetpointStep) {
  Params p;
  RateController rc(p);
  rc.update({0, 0, 0}, {}, 0.005, false);
  const Vec3 u = rc.update({2.0, 0, 0}, {}, 0.005, false);
  EXPECT_NEAR(u.x, 2.0 * p.rate_rp_kp, 1e-12);  // chỉ có P, D không nhảy
}

TEST(RateController, DerivativeOpposesMotion) {
  Params p;
  RateController rc(p);
  rc.update({}, {0, 0, 0}, 0.005, false);
  const Vec3 u = rc.update({}, {1.0, 0, 0}, 0.005, false);  // đang quay nhanh dần
  EXPECT_LT(u.x, -p.rate_rp_kp);  // P âm + D âm
}

TEST(RateController, OutputSaturates) {
  Params p;
  RateController rc(p);
  EXPECT_EQ(rc.update({1000, 0, 0}, {}, 0.005, false).x, 1.0);
}

TEST(AttitudeController, PullsTowardSetpointAndLimits) {
  Params p;
  AttitudeController ac(p);
  const Vec3 w = ac.update({deg2rad(10), 0, 0}, 0, deg2rad(5), deg2rad(30));
  EXPECT_LT(w.x, 0);  // đang nghiêng phải quá → quay về trái
  EXPECT_GT(w.y, 0);  // cần ngóc mũi
  EXPECT_NEAR(w.z, deg2rad(30), 1e-12);
  const Vec3 big = ac.update({deg2rad(90), 0, 0}, 0, 0, 0);
  EXPECT_NEAR(big.x, -deg2rad(p.max_rate_sp_deg), 1e-12);
}

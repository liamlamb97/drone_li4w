#include <gtest/gtest.h>

#include "core/estimator.hpp"

using namespace drone;

namespace {

// Lực riêng đo được khi đứng yên ở hướng e.
Vec3 accel_at(const Euler& e) { return Quat::from_euler(e).rotate_inv({0, 0, -kGravity}); }

void feed(Estimator& est, double seconds, const Vec3& gyro, const Vec3& accel) {
  const double dt = 0.005;
  for (int i = 0; i < static_cast<int>(seconds / dt); ++i) est.update({i * dt, gyro, accel}, dt);
}

}  // namespace

TEST(Estimator, InitialisesFromAccel) {
  Params p;
  Estimator est(p);
  const Euler truth{deg2rad(12), deg2rad(-7), 0};
  est.update({0, {}, accel_at(truth)}, 0.005);
  EXPECT_NEAR(est.estimate().euler.roll, truth.roll, 1e-9);
  EXPECT_NEAR(est.estimate().euler.pitch, truth.pitch, 1e-9);
}

TEST(Estimator, ConvergesFromWrongAttitude) {
  Params p;
  Estimator est(p);
  est.set_attitude(Quat::from_euler({deg2rad(20), deg2rad(-15), 0}));
  feed(est, 5.0, {}, accel_at({0, 0, 0}));  // thực tế đang thăng bằng
  EXPECT_NEAR(est.estimate().euler.roll, 0, deg2rad(1));
  EXPECT_NEAR(est.estimate().euler.pitch, 0, deg2rad(1));
}

TEST(Estimator, IntegratesYawRate) {
  Params p;
  Estimator est(p);
  est.update({0, {}, accel_at({})}, 0.005);
  feed(est, 0.5, {0, 0, deg2rad(90)}, accel_at({}));  // quay phải 90°/s trong 0.5 s
  EXPECT_NEAR(rad2deg(est.estimate().euler.yaw), 45, 1.0);
}

TEST(Estimator, TracksRollFromGyro) {
  // Nghiêng phải 30°/s trong 1 s: accel bị bỏ qua nếu ta cho nó khớp hướng thật.
  Params p;
  Estimator est(p);
  est.update({0, {}, accel_at({})}, 0.005);
  const double dt = 0.005, rate = deg2rad(30);
  for (int i = 1; i <= 200; ++i) {
    const Euler truth{rate * i * dt, 0, 0};
    est.update({i * dt, {rate, 0, 0}, accel_at(truth)}, dt);
  }
  EXPECT_NEAR(rad2deg(est.estimate().euler.roll), 30, 0.5);
}

TEST(Estimator, IntegralCancelsGyroBias) {
  Params p;
  Estimator est(p);
  est.update({0, {}, accel_at({})}, 0.005);
  feed(est, 60.0, {0.02, -0.015, 0}, accel_at({}));  // bias ~1 °/s, đứng yên
  EXPECT_NEAR(est.estimate().euler.roll, 0, deg2rad(0.5));
  EXPECT_NEAR(est.estimate().euler.pitch, 0, deg2rad(0.5));
  EXPECT_NEAR(est.estimate().rates.x, 0, 0.003);  // tốc độ đã trừ bias
}

TEST(Estimator, IgnoresAccelDuringHardManoeuvre) {
  Params p;
  Estimator est(p);
  est.update({0, {}, accel_at({})}, 0.005);
  // 2 g theo trục x thân: không được kéo pitch đi.
  feed(est, 1.0, {}, {2 * kGravity, 0, -kGravity});
  EXPECT_NEAR(est.estimate().euler.pitch, 0, 1e-9);
}

TEST(GyroCalibrator, NeedsStillTimeAndAverages) {
  Params p;
  GyroCalibrator cal(p);
  const Vec3 bias{0.01, -0.02, 0.005};
  for (int i = 0; i < 300; ++i) cal.update({i * 0.005, bias, accel_at({})}, 0.005);  // 1.5 s
  EXPECT_FALSE(cal.ready());
  for (int i = 0; i < 200; ++i) cal.update({i * 0.005, bias, accel_at({})}, 0.005);  // +1 s
  EXPECT_TRUE(cal.ready());
  EXPECT_NEAR(cal.bias().y, -0.02, 1e-9);
  cal.update({0, {0.5, 0, 0}, accel_at({})}, 0.005);  // bị xoay → đếm lại từ đầu
  EXPECT_FALSE(cal.ready());
}

TEST(GyroCalibrator, MeasuresVerticalSpecificForceBias) {
  Params p;
  GyroCalibrator cal(p);
  EXPECT_NEAR(cal.f_bias(), 0.0, 1e-12) << "chưa đo: không bù";
  for (int i = 0; i < 1000; ++i) cal.update({i * 0.005, {}, {0, 0, -(kGravity + 0.12)}}, 0.005);
  EXPECT_TRUE(cal.still());
  EXPECT_NEAR(cal.f_bias(), 0.12, 1e-6);
  cal.update({0, {0.5, 0, 0}, {0, 0, -(kGravity + 0.12)}}, 0.005);  // bị xoay: mẫu cuối không đứng yên
  EXPECT_FALSE(cal.still());
}

TEST(Estimator, InFlightTrustsGyroOverAccel) {
  // Bay nghiêng 20°: accel vẫn đo (0, 0, -g) vì lực đẩy dọc trục thân.
  Params p;
  Estimator est(p);
  est.set_attitude(Quat::from_euler({deg2rad(20), 0, 0}));
  feed(est, 1.0, {}, {0, 0, -kGravity});  // giả định "bay": dùng update với in_flight
  const double ground = rad2deg(est.estimate().euler.roll);
  Estimator fly(p);
  fly.set_attitude(Quat::from_euler({deg2rad(20), 0, 0}));
  for (int i = 0; i < 200; ++i) fly.update({i * 0.005, {}, {0, 0, -kGravity}}, 0.005, true);
  EXPECT_LT(ground, 10.0);                                     // Kp mặt đất: bị kéo sai về 0
  EXPECT_NEAR(rad2deg(fly.estimate().euler.roll), 20.0, 1.0);  // Kp bay: giữ đúng 20° sau 1 s
}

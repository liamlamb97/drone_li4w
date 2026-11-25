#include <gtest/gtest.h>

#include <cmath>

#include "core/altitude_controller.hpp"
#include "core/altitude_estimator.hpp"

using namespace drone;

namespace {

constexpr double kDt = 0.005;     // IMU 200 Hz
constexpr int kRangeEvery = 4;    // ToF 50 Hz

// Chạy estimator theo một quỹ đạo đứng: h_true(t), accel đo = a_true + bias.
template <typename HFn, typename AFn>
AltEstimate run_est(AltitudeEstimator& est, const Params& p, double& t, double seconds, HFn h_true,
                    AFn a_up_true, double accel_bias = 0, Euler tilt = {}) {
  const Quat q = Quat::from_euler(tilt);
  const int n = static_cast<int>(seconds / kDt + 0.5);
  for (int i = 0; i < n; ++i) {
    t += kDt;
    // Lực riêng trong NED: (0, 0, −g − a_up); đổi về thân.
    const Vec3 f_body = q.rotate_inv(Vec3{0, 0, -kGravity - a_up_true(t) - accel_bias});
    est.predict(q, f_body, kDt);
    if (i % kRangeEvery == 0) {
      const double cos_tilt = std::cos(tilt.roll) * std::cos(tilt.pitch);
      est.correct({t, (h_true(t) + p.range_offset_m) / cos_tilt}, q);
    }
  }
  return est.estimate(t);
}

}  // namespace

TEST(AltitudeEstimator, InvalidUntilFirstRange) {
  Params p;
  AltitudeEstimator est(p);
  EXPECT_FALSE(est.estimate(0).valid);
}

TEST(AltitudeEstimator, IgnoresNonFiniteRange) {
  // Lỗi đã gặp khi bay tay: mẫu ToF đầu tiên là NaN (Gazebo chưa gửi vị trí), độ cao
  // ước lượng thành NaN mãi mãi mà vẫn báo valid, ga tổng NaN, không cất cánh được.
  Params p;
  AltitudeEstimator est(p);
  est.correct({0.02, NAN}, Quat{});
  EXPECT_FALSE(est.estimate(0.02).valid);
  est.correct({0.04, p.range_offset_m + 0.5}, Quat{});
  const AltEstimate a = est.estimate(0.04);
  EXPECT_TRUE(a.valid);
  EXPECT_NEAR(a.h, 0.5, 1e-9);
}

TEST(AltitudeEstimator, StationaryConverges) {
  Params p;
  AltitudeEstimator est(p);
  double t = 0;
  const AltEstimate a = run_est(est, p, t, 3.0, [](double) { return 1.0; }, [](double) { return 0.0; });
  EXPECT_TRUE(a.valid);
  EXPECT_NEAR(a.h, 1.0, 1e-3);
  EXPECT_NEAR(a.vz, 0.0, 1e-3);
}

TEST(AltitudeEstimator, LearnsAccelBias) {
  Params p;
  AltitudeEstimator est(p);
  double t = 0;
  const AltEstimate a = run_est(est, p, t, 20.0, [](double) { return 0.0; }, [](double) { return 0.0; }, 0.2);
  EXPECT_NEAR(est.accel_bias(), 0.2, 0.01);
  EXPECT_NEAR(a.vz, 0.0, 0.01);
  EXPECT_NEAR(a.h, 0.0, 0.01);
}

TEST(AltitudeEstimator, TracksClimbRate) {
  Params p;
  AltitudeEstimator est(p);
  double t = 0;
  run_est(est, p, t, 1.0, [](double) { return 0.0; }, [](double) { return 0.0; });
  // Tăng tốc 1 m/s² trong 0.5 s rồi bay đều 0.5 m/s.
  auto h = [](double tt) {
    const double s = tt - 1.0;
    return s < 0.5 ? 0.5 * s * s : 0.125 + 0.5 * (s - 0.5);
  };
  auto a = [](double tt) { return tt - 1.0 < 0.5 ? 1.0 : 0.0; };
  const AltEstimate e = run_est(est, p, t, 2.0, h, a);
  EXPECT_NEAR(e.vz, 0.5, 0.02);
  EXPECT_NEAR(e.h, h(t), 0.02);
}

TEST(AltitudeEstimator, CorrectsForTilt) {
  Params p;
  AltitudeEstimator est(p);
  double t = 0;
  const AltEstimate a = run_est(est, p, t, 3.0, [](double) { return 1.5; }, [](double) { return 0.0; }, 0,
                                Euler{deg2rad(20), deg2rad(-10), 0});
  EXPECT_NEAR(a.h, 1.5, 0.01);
}

TEST(AltitudeEstimator, RejectsJumpAndTimesOut) {
  Params p;
  AltitudeEstimator est(p);
  double t = 0;
  run_est(est, p, t, 2.0, [](double) { return 1.0; }, [](double) { return 0.0; });
  // Bay qua mặt bàn: ToF nhảy lên 0.8 m (sàn gần lại). Không tin.
  t += 0.02;
  est.correct({t, 0.2 + p.range_offset_m}, Quat{});
  EXPECT_NEAR(est.estimate(t).h, 1.0, 0.01);
  // Không có số đo nào hợp lệ quá range_timeout_s → mất độ cao.
  EXPECT_TRUE(est.estimate(t + 0.25).valid);
  EXPECT_FALSE(est.estimate(t + 0.35).valid);
  // Số đo mới sau khi mất: lấy luôn.
  est.correct({t + 0.35, 0.2 + p.range_offset_m}, Quat{});
  EXPECT_TRUE(est.estimate(t + 0.35).valid);
  EXPECT_NEAR(est.estimate(t + 0.35).h, 0.2, 1e-9);
}

TEST(AltitudeController, StickSetsClimbRateAndReleaseHolds) {
  Params p;
  AltitudeController c(p);
  c.hold(1.0);
  EXPECT_NEAR(c.vz_setpoint(1.0, 1.2), p.climb_max_m_s, 1e-9);  // xa trần
  EXPECT_NEAR(c.vz_setpoint(-1.0, 1.4), -p.descent_max_m_s, 1e-9);
  // Thả cần ở 1.4 m: giữ 1.4 m, không quay về 1.0 m.
  EXPECT_NEAR(c.h_sp(), 1.4, 1e-9);
  EXPECT_NEAR(c.vz_setpoint(0.0, 1.5), -p.alt_kp * 0.1, 1e-9);
}

TEST(AltitudeController, CeilingStopsClimb) {
  Params p;
  AltitudeController c(p);
  c.hold(2.0);
  EXPECT_LE(c.vz_setpoint(1.0, p.alt_max_m + 0.1), 0.0);
  EXPECT_LE(c.h_sp(), p.alt_max_m);
  EXPECT_LE(c.vz_setpoint(0.0, p.alt_max_m), 1e-9);
  // Gần trần thì chậm dần dù đẩy hết cần.
  EXPECT_NEAR(c.vz_setpoint(1.0, p.alt_max_m - 0.3), p.alt_kp * 0.3, 1e-9);
}

TEST(AltitudeController, HoldsAltitudeWithUnknownHoverThrust) {
  // Drone thật cần 0.62 ga để hover (đoán 0.5). Tích phân phải tự bù.
  Params p;
  AltitudeController c(p);
  const double hover_true = 0.62;
  double h = 1.0, vz = 0, T = 0;
  c.hold(1.0);
  for (int i = 0; i < 4000; ++i) {  // 20 s
    const double vz_sp = c.vz_setpoint(0.0, h);
    T = c.collective(vz_sp, vz, 1.0, kDt);
    vz += kGravity * (T / hover_true - 1.0) * kDt;
    h += vz * kDt;
  }
  EXPECT_NEAR(h, 1.0, 0.02);
  EXPECT_NEAR(T, hover_true, 0.01);
}

TEST(AltitudeController, CollectiveClampedAndTiltCompensated) {
  Params p;
  AltitudeController c(p);
  EXPECT_NEAR(c.collective(0, 0, std::cos(deg2rad(30)), kDt), p.hover_thrust_guess / std::cos(deg2rad(30)), 1e-9);
  c.reset();
  EXPECT_EQ(c.collective(-10, 0, 1.0, kDt), p.collective_min);
  c.reset();
  EXPECT_EQ(c.collective(+10, 0, 1.0, kDt), p.collective_max);
}

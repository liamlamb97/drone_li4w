#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>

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

// ---- M5: vùng chậm, trần mềm, giới hạn khi chưa học hover, feedforward, slew (TC5/TC6) ----

TEST(TC5_Alt, VzSetpointSlowZoneClamp0p3) {
  Params p;
  AltitudeController c(p);
  c.hold(0.2);
  // Dưới 0.3 m: kéo hết cần xuống cũng chỉ hạ ≤ 0.3 m/s; thả cần (P độ cao) cũng bị kẹp.
  EXPECT_NEAR(c.vz_setpoint(-1.0, 0.25), -p.touchdown_vz_m_s, 1e-9);
  c.hold(0.0);
  EXPECT_GE(c.vz_setpoint(0.0, 0.25), -p.touchdown_vz_m_s - 1e-9);
  EXPECT_NEAR(c.clamp_slow_zone(-0.4, 0.1), -0.3, 1e-9);
  // Trên vùng chậm không kẹp; lên không bị kẹp.
  EXPECT_NEAR(c.vz_setpoint(-1.0, 0.6), -p.descent_max_m_s, 1e-9);
  EXPECT_NEAR(c.clamp_slow_zone(0.8, 0.1), 0.8, 1e-9);
}

TEST(TC5_Alt, SoftCeilingSqrt) {
  Params p;
  p.alt_kp = 2.0;
  p.ceiling_decel = 0.5;
  p.climb_max_m_s = 2.0;
  p.alt_max_m = 2.0;
  AltitudeController c(p);
  c.hold(0.5);
  // Cách trần 1 m: tuyến tính 2.0, căn bậc hai sqrt(2·0.5·1) = 1.0 → lấy giá trị chặt hơn.
  EXPECT_NEAR(c.vz_setpoint(1.0, 1.0), 1.0, 1e-9);
  // Cách trần 0.1 m: tuyến tính 0.2 < căn 0.316 → tuyến tính (không nới).
  EXPECT_NEAR(c.vz_setpoint(1.0, 1.9), 0.2, 1e-9);
  // Mọi h dưới trần: không bao giờ vượt cả hai luật.
  for (double h = 0.4; h < 2.0; h += 0.05) {
    const double x = p.alt_max_m - h;
    EXPECT_LE(c.vz_setpoint(1.0, h), std::min(p.alt_kp * x, std::sqrt(2 * p.ceiling_decel * x)) + 1e-9);
  }
  // Quá trần: không đặt lên.
  EXPECT_LE(c.vz_setpoint(1.0, 2.1), 0.0);
}

TEST(TC5_Alt, UnlearnedMaxClampUntilHoverLearned) {
  Params p;
  p.alt_max_m = 1.2;
  p.alt_unlearned_max_m = 0.3;
  AltitudeController c(p);
  c.hold(0.2);
  EXPECT_NEAR(c.ceiling_m(), 0.3, 1e-9);
  EXPECT_LE(c.vz_setpoint(1.0, 0.3), 1e-9);  // chưa học: đã ở 0.3 m thì không lên nữa
  EXPECT_LE(c.h_sp(), 0.3 + 1e-9);
  c.set_hover_learned(true);
  EXPECT_NEAR(c.ceiling_m(), 1.2, 1e-9);
  EXPECT_GT(c.vz_setpoint(1.0, 0.3), 0.3);
  // Mặc định (sim): alt_unlearned_max_m = alt_max_m → không tác dụng.
  Params d;
  AltitudeController c2(d);
  EXPECT_NEAR(c2.ceiling_m(), d.alt_max_m, 1e-9);
}

TEST(TC5_Alt, HoverRefFeedforwardOnlyWhenEnabled) {
  Params p;
  p.use_hover_ref_ff = 1;
  AltitudeController c(p);
  c.set_hover_ref(0.38);
  EXPECT_NEAR(c.collective(0, 0, 1.0, kDt), 0.38, 1e-9);
  // Ga hover thật 0.38 (đoán 0.5): feedforward đúng ngay, giữ được độ cao không cần chờ tích phân.
  double h = 0.5, vz = 0, T = 0;
  c.hold(0.5);
  c.reset();
  for (int i = 0; i < 400; ++i) {  // 2 s
    T = c.collective(c.vz_setpoint(0.0, h), vz, 1.0, kDt);
    vz += kGravity * (T / 0.38 - 1.0) * kDt;
    h += vz * kDt;
  }
  EXPECT_NEAR(h, 0.5, 0.005);
}

TEST(TC5_Alt, SimKeepsGuessFeedforward) {
  Params p;  // use_hover_ref_ff = 0 (sim)
  AltitudeController c(p);
  c.set_hover_ref(0.38);
  EXPECT_NEAR(c.collective(0, 0, 1.0, kDt), p.hover_thrust_guess, 1e-9);
}

TEST(TC5_Alt, StickReleaseHoldsAltitude) {
  Params p;
  AltitudeController c(p);
  c.hold(0.4);
  c.vz_setpoint(1.0, 0.7);  // đang leo, gạt cần
  EXPECT_NEAR(c.h_sp(), 0.7, 1e-9);
  c.vz_setpoint(0.0, 0.75);  // thả cần: giữ độ cao đã đặt, không về 0.4
  EXPECT_NEAR(c.h_sp(), 0.7, 1e-9);
  EXPECT_NEAR(c.vz_setpoint(0.0, 0.75), -p.alt_kp * 0.05, 1e-9);
}

TEST(TC5_Alt, SlewFromMeasuredVzAtRegain) {
  Params p;
  AltitudeController c(p);
  c.hold(1.0);
  c.begin_slew(-0.8);  // ToF có lại khi đang rơi −0.8 m/s, lệnh phi công = giữ độ cao (đích ≈ 0)
  const double dt = 0.01;
  double prev = -0.8;
  for (int i = 0; i < 20; ++i) {  // 0.2 s
    const double v = c.vz_setpoint(0.0, 1.0, dt);
    EXPECT_LE(v - prev, p.vz_sp_slew * dt + 1e-9);
    prev = v;
  }
  EXPECT_NEAR(prev, -0.8 + p.vz_sp_slew * 0.2, 1e-6);
  // Vùng chậm thắng slew: dưới 0.3 m kẹp ngay, không dịu dần.
  AltitudeController c2(p);
  c2.hold(0.2);
  c2.begin_slew(-0.8);
  EXPECT_NEAR(c2.vz_setpoint(-1.0, 0.2, dt), -p.touchdown_vz_m_s, 1e-9);
}

TEST(TC6_Alt, TouchdownVzLeq0p5FromSlowZone) {
  Params p;
  EXPECT_NEAR(p.landing_descent_m_s, 0.4, 1e-12);
  EXPECT_NEAR(p.land_time_s, 0.5, 1e-12);
  AltitudeController c(p);
  const double hover_true = p.hover_thrust_guess;
  double h = 0.6, vz = 0, T = 0, vz_touch = 0;
  c.hold(h);
  for (int i = 0; i < 6000 && h > 0; ++i) {
    const double vz_sp = c.vz_setpoint(-1.0, h);  // cần xuống hết
    T = c.collective(vz_sp, vz, 1.0, kDt);
    vz += kGravity * (T / hover_true - 1.0) * kDt;
    h += vz * kDt;
    vz_touch = vz;
  }
  EXPECT_LE(h, 0.0);
  EXPECT_GE(vz_touch, -0.5);
}

// ---- AT4 (TẠM, §16.7, §20.1): bias đóng băng khi mất ToF, có lại thì vz = độ dốc bình phương tối thiểu ----

TEST(AT4_Est, FreezeBiasAndReacquireSlope) {
  Params p;
  AltitudeEstimator est(p);
  double t = 0;
  // Học bias 0.2 m/s² khi đứng yên có ToF.
  run_est(est, p, t, 20.0, [](double) { return 0.5; }, [](double) { return 0.0; }, 0.2);
  const double learned = est.accel_bias();
  ASSERT_NEAR(learned, 0.2, 0.02) << "bias đứng học được (đo − thật)";
  // Mất ToF 2 s: chỉ dự đoán, bias không đổi.
  const Quat q;
  for (int i = 0; i < 400; ++i) {
    t += kDt;
    est.predict(q, Vec3{0, 0, -kGravity - 0.2}, kDt);
  }
  EXPECT_FALSE(est.estimate(t).valid);
  EXPECT_EQ(est.accel_bias(), learned) << "đóng băng lúc mất";
  // Có lại ToF: đang hạ đều −0.6 m/s, mẫu 30 Hz.
  const double t0 = t;
  auto h_of = [&](double tt) { return 0.4 - 0.6 * (tt - t0); };
  int fixes = 0;
  for (double tt = t0; tt < t0 + p.tof_regain_s + 1e-9; tt += 1.0 / 30) {
    est.correct({tt, h_of(tt) + p.range_offset_m}, q);
    ++fixes;
  }
  EXPECT_EQ(est.fixes_since_reacquired(), fixes);
  const double t_end = t0 + (fixes - 1) / 30.0;
  est.reacquire();
  const AltEstimate a = est.estimate(t_end);
  std::printf("[SỐ] có lại ToF: h %.3f (thật %.3f), vz %.3f (thật −0.600) từ %d mẫu\n", a.h, h_of(t_end), a.vz, fixes);
  EXPECT_NEAR(a.h, h_of(t_end), 1e-6);
  EXPECT_NEAR(a.vz, -0.6, 1e-6);
}

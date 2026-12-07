// TẠM (§21.2): dự phòng mất ToF. Mọi test ở đây là AT4_* / TC6b_*: chạy, in số, KHÔNG chấm PASS
// (CTest gắn nhãn "provisional", verify-flight.sh in TẠM-PASS / TẠM-FAIL).
// Mô hình: khối điểm 1-D, motor trễ bậc 1 40 ms, sàn đỡ (lực riêng = g khi nằm trên sàn), cảm biến
// lực riêng có bias b và nhiễu trắng sao cho σ sau LPF 5 Hz = σ. Lưới theo §20.6:
// b dư ∈ {−0.05, 0, +0.05} (đã học bias, sửa A) và b thô ∈ {−0.24, 0, +0.24} (chưa học), σ ∈ {0, 0.3, 0.8},
// sai hover_ref ban đầu e0 ∈ {−5 %, 0, +5 %}. Chạy lõi THẬT (AltFallback, HoverRef, AltitudeController).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "app/config.hpp"
#include "core/alt_fallback.hpp"
#include "core/altitude_controller.hpp"
#include "core/altitude_estimator.hpp"

using namespace drone;

namespace {

constexpr double kDt = 0.005;
constexpr double kH = 0.38;  // ga hover thật của mô hình

// Tham số drone thật: params.hpp + config/pi.conf.
Params pi_params() {
  Params p;
  load_config_file(p, std::string(DRONE_SOURCE_DIR) + "/config/flight.conf");
  load_config_file(p, std::string(DRONE_SOURCE_DIR) + "/config/pi.conf");
  return p;
}

struct Plant {
  double H = kH;
  double h = 0, v = 0;
  double c_act = kH;
  double b_raw = 0;
  double sigma_raw = 0;
  double gyro = 0.02;
  std::mt19937 rng{1};
  std::normal_distribution<double> n01{0.0, 1.0};
  // Kết quả
  double f_meas = kGravity;
  bool on_floor = false;
  double v_touch = -1;      // tốc độ chạm sàn lần đầu (m/s, dương)
  double t_touch = -1;
  bool lifted_again = false;
  double above_mg_s = 0;    // thời gian lực đẩy > mg (trên không)

  static double sigma_raw_for(double sigma_lpf) {
    const double tau = 1.0 / (2.0 * kPi * 5.0);
    const double a = kDt / (tau + kDt);
    return sigma_lpf * std::sqrt((2.0 - a) / a);
  }
  void step(double c_cmd, double t) {
    c_act += kDt / (0.040 + kDt) * (c_cmd - c_act);
    const double f_thrust = kGravity * c_act / H;
    double f_true;
    if (on_floor && f_thrust <= kGravity) {
      f_true = kGravity;  // sàn đỡ
    } else {
      if (on_floor) lifted_again = lifted_again || t_touch >= 0;
      on_floor = false;
      if (f_thrust > kGravity) above_mg_s += kDt;
      v += (f_thrust - kGravity) * kDt;
      h += v * kDt;
      f_true = f_thrust;
      if (h <= 0) {
        if (v_touch < 0) { v_touch = -v; t_touch = t; }
        h = 0;
        v = 0;
        on_floor = true;
      }
    }
    f_meas = f_true + b_raw + sigma_raw * n01(rng);
  }
};

struct Case {
  FallbackMode mode = FallbackMode::Blind;
  double stick = 0;
  double h0 = 0.6, v0 = 0;
  double b_raw = 0, b_learned = 0;  // b dư = b_raw − b_learned
  bool bias_learned = true;
  double sigma = 0;
  double e0 = 0;
  unsigned seed = 1;
  double run_s = 12;
  double gyro_floor = 0.02;  // |ω| đo được khi nằm trên sàn
};

struct Result {
  double v_touch = -1, climb = 0, above_mg_s = 0;
  bool confirmed = false, false_confirm = false, lifted_again = false;
  double confirm_delay = -1;      // xác nhận − chạm sàn
  double max_abort_s = 0;         // thử giảm ga trên không: lâu nhất tới khi hủy
  double max_probe_dv = 0;        // vận tốc rơi thêm do một lần thử (ước lượng)
  int air_aborts = 0;
  bool probe_before_tmin = false;
  double h_end = 0;
};

Result run_case(const Params& p, const Case& c) {
  Plant pl;
  pl.h = c.h0;
  pl.v = c.v0;
  pl.on_floor = c.h0 <= 0;
  pl.b_raw = c.b_raw;
  pl.sigma_raw = Plant::sigma_raw_for(c.sigma);
  pl.rng.seed(c.seed);
  AltFallback fb(p);
  // Bộ lọc của HoverRef đã chạy trước lúc mất (hover đều, ga = H).
  for (int i = 0; i < 200; ++i) fb.hover().track(kH, kGravity + c.b_raw - (c.bias_learned ? c.b_learned : 0), kDt);
  FallbackRef ref;
  ref.hover_ref = kH * (1 + c.e0);
  ref.vz_at_loss = c.v0;
  ref.t_loss = 0;
  ref.h_loss = c.h0;
  ref.accel_bias = c.b_learned;
  ref.bias_learned = c.bias_learned;
  ref.first_sample_t = -10;  // đã bay lâu: hết thời gian settle
  fb.enter(c.mode, ref);
  const Brake br = fallback_brake(c.v0, p);

  Result res;
  double h_brake = -1, h_max_after = -1;
  double c_prev = kH;
  bool was_probing = false;
  double probe_t0 = 0, probe_v0 = 0, probe_r0 = 1, last_r = 1;
  double pending_abort_t = -1, pending_v0 = 0, pending_rate = 0;
  for (double t = kDt; t < c.run_s; t += kDt) {
    FallbackInput in;
    in.t = t;
    in.dt = kDt;
    in.stick = c.mode == FallbackMode::Manual ? c.stick : NAN;
    in.f_up = pl.f_meas;
    in.a_up_world = pl.f_meas - kGravity;
    in.gyro = pl.on_floor ? c.gyro_floor : 0.02;
    in.cos_tilt = 1;
    in.c_prev = c_prev;
    const FallbackOutput o = fb.step(in);
    c_prev = o.collective;
    pl.step(o.collective, t);
    if (t >= br.seconds && h_brake < 0) h_brake = h_max_after = pl.h;
    if (h_brake >= 0 && pl.t_touch < 0) h_max_after = std::max(h_max_after, pl.h);
    if (o.probing && t < fb.t_min()) res.probe_before_tmin = true;
    // Thử giảm ga trên không: thời gian tới khi hủy, vận tốc rơi thêm so với giữ r cũ (đo 0.1 s sau hủy).
    if (o.probing && !was_probing) {
      probe_t0 = t;
      probe_v0 = pl.v;
      probe_r0 = last_r;
    }
    if (!o.probing && was_probing && !o.touchdown && !pl.on_floor) {
      res.max_abort_s = std::max(res.max_abort_s, t - probe_t0);
      ++res.air_aborts;
      pending_abort_t = t + 0.1;
      pending_v0 = probe_v0;
      pending_rate = (probe_r0 * o.hover_ref / kH - 1.0) * kGravity;  // gia tốc nếu giữ r cũ
    }
    if (pending_abort_t > 0 && t >= pending_abort_t) {
      const double dur = t - probe_t0;
      const double expected_v = pending_v0 + pending_rate * dur;
      res.max_probe_dv = std::max(res.max_probe_dv, expected_v - pl.v);
      pending_abort_t = -1;
    }
    was_probing = o.probing;
    if (!o.probing) last_r = o.r;
    if (o.touchdown && !res.confirmed) {
      res.confirmed = true;
      if (!pl.on_floor) res.false_confirm = true;
      res.confirm_delay = pl.t_touch >= 0 ? t - pl.t_touch : -1;
      break;
    }
  }
  res.v_touch = pl.v_touch;
  res.climb = h_brake >= 0 ? h_max_after - h_brake : 0;
  res.above_mg_s = pl.above_mg_s;
  res.lifted_again = pl.lifted_again;
  res.h_end = pl.h;
  return res;
}

// Cất cánh bằng bộ điều khiển độ cao THẬT (cần lên hết, ToF mỗi chu kỳ, bias chưa học = 0), mất ToF
// `after` giây sau khi bắt đầu rời đất, rồi chạy dự phòng tới khi xác nhận chạm đất. lifted = có rời đất trong 3 s.
Result run_liftoff(const Params& q, FallbackMode m, double b, double sigma, double after, unsigned seed, bool* lifted) {
  Plant pl;
  pl.on_floor = true;
  pl.c_act = q.idle_thrust;
  pl.b_raw = b;
  pl.sigma_raw = Plant::sigma_raw_for(sigma);
  pl.rng.seed(seed);
  AltFallback fb(q);
  AltitudeController ctl(q);
  ctl.reset();
  ctl.hold(0);
  double c_prev = q.idle_thrust, t = 0, t_lift = -1;
  for (int i = 0; i < 200; ++i) {  // ARMED trên sàn
    pl.step(c_prev, 0);
    fb.hover().track(c_prev, pl.f_meas, kDt);
  }
  while (t < 3.0) {
    t += kDt;
    fb.hover().track(c_prev, pl.f_meas, kDt);
    fb.hover().push_tof_sample(pl.h > q.tof_near_ground_m, t);
    ctl.set_hover_ref(fb.hover().value());
    const double vz_sp = ctl.vz_setpoint(1.0, pl.h, kDt);
    c_prev = ctl.collective(vz_sp, pl.v, 1.0, kDt);
    pl.step(c_prev, t);
    if (t_lift < 0 && pl.h > 0) t_lift = t;
    if (t_lift >= 0 && t - t_lift >= after) break;
  }
  *lifted = t_lift >= 0;
  FallbackRef ref;
  ref.hover_ref = fb.hover().value();
  ref.vz_at_loss = pl.v;
  ref.t_loss = t;
  ref.h_loss = pl.h;
  ref.bias_learned = false;
  ref.first_sample_t = fb.hover().first_sample_t();
  fb.enter(m, ref);
  const Brake br = fallback_brake(pl.v, q);
  pl.v_touch = -1;
  pl.t_touch = -1;
  pl.above_mg_s = 0;
  double h_brake = -1, h_max = -1;
  Result r;
  for (double t2 = t + kDt; t2 < t + 10; t2 += kDt) {
    FallbackInput in;
    in.t = t2;
    in.dt = kDt;
    in.stick = m == FallbackMode::Manual ? 0.0 : NAN;
    in.f_up = pl.f_meas;
    in.a_up_world = pl.f_meas - kGravity;
    in.gyro = 0.02;
    in.c_prev = c_prev;
    const FallbackOutput o = fb.step(in);
    c_prev = o.collective;
    pl.step(o.collective, t2);
    if (t2 >= t + br.seconds && h_brake < 0) h_brake = h_max = pl.h;
    if (h_brake >= 0 && pl.t_touch < 0) h_max = std::max(h_max, pl.h);
    if (o.touchdown) {
      r.confirmed = true;
      r.false_confirm = !pl.on_floor;
      r.confirm_delay = pl.t_touch >= 0 ? t2 - pl.t_touch : -1;
      break;
    }
  }
  r.v_touch = pl.v_touch;
  r.climb = h_brake >= 0 ? h_max - h_brake : 0;
  r.above_mg_s = pl.above_mg_s;
  r.lifted_again = pl.lifted_again;
  return r;
}

// Tổng hợp trên lưới: giá trị lớn nhất và p95.
struct Agg {
  std::vector<double> touch, climb, above_mg, confirm, abort_s, probe_dv;
  int runs = 0, false_confirm = 0, no_touch = 0, unconfirmed = 0, lifted = 0, probe_early = 0;
  void add(const Result& r) {
    ++runs;
    if (r.v_touch < 0) ++no_touch; else touch.push_back(r.v_touch);
    climb.push_back(r.climb);
    above_mg.push_back(r.above_mg_s);
    if (r.confirmed && !r.false_confirm && r.confirm_delay >= 0) confirm.push_back(r.confirm_delay);
    if (!r.confirmed) ++unconfirmed;
    if (r.air_aborts) { abort_s.push_back(r.max_abort_s); probe_dv.push_back(r.max_probe_dv); }
    false_confirm += r.false_confirm;
    lifted += r.lifted_again;
    probe_early += r.probe_before_tmin;
  }
  static double mx(const std::vector<double>& v) { return v.empty() ? 0 : *std::max_element(v.begin(), v.end()); }
  static double p95(std::vector<double> v) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[static_cast<std::size_t>(0.95 * static_cast<double>(v.size() - 1))];
  }
  void print(const char* name) const {
    std::printf("[SỐ] %s: %d lần; chạm max %.2f p95 %.2f m/s; leo sau hãm max %.3f m; lực>mg max %.3f s; "
                "xác nhận max %.2f p95 %.2f s; xác nhận nhầm %d; chưa xác nhận %d; không chạm %d; nhấc lại %d; "
                "hủy trên không max %.3f s, Δv max %.3f m/s; thử trước t_min %d\n",
                name, runs, mx(touch), p95(touch), mx(climb), mx(above_mg), mx(confirm), p95(confirm),
                false_confirm, unconfirmed, no_touch, lifted, mx(abort_s), mx(probe_dv), probe_early);
  }
};

// Lưới §20.6 cho một chế độ. h0 ≤ alt_max, v0 −0.7…+0.5 bị trần mềm giới hạn.
Agg grid(const Params& p, FallbackMode mode, const std::vector<double>& sticks, double h_max,
         const std::vector<double>& e0s = {-0.05, 0, 0.05}) {
  Agg a;
  unsigned seed = 1;
  for (double h0 : {0.05, 0.2, 0.4, h_max - 0.05, h_max})
    for (double v0 : {-0.7, -0.3, 0.0, 0.25, 0.5}) {
      if (v0 > std::sqrt(2 * p.ceiling_decel * std::max(p.alt_max_m - h0, 0.0)) + 1e-9) continue;
      for (int learned = 0; learned < 2; ++learned)
        for (double b : {-1.0, 0.0, 1.0})
          for (double sigma : {0.0, 0.3, 0.8})
            for (double e0 : e0s)
              for (double s : sticks) {
                Case c;
                c.mode = mode;
                c.stick = s;
                c.h0 = h0;
                c.v0 = v0;
                c.bias_learned = learned;
                c.b_raw = learned ? 0.24 * b : 0.24 * b;
                c.b_learned = learned ? 0.24 * b - 0.05 * b : 0;  // b dư ±0.05 sau sửa A
                c.sigma = sigma;
                c.e0 = e0;
                c.seed = seed++;
                a.add(run_case(p, c));
              }
    }
  return a;
}

class AT4_Fb : public ::testing::Test {
 protected:
  Params p = pi_params();
};
class TC6b_Blind : public AT4_Fb {};
class TC6b_Regain : public AT4_Fb {};

}  // namespace

// (a) §15.5: sau pha hãm, mọi vị trí cần cho r trong [manual_r_min, manual_r_max].
TEST_F(AT4_Fb, RBelow0p95AfterBrakeAllSticks) {
  double lo = 1, hi = 0;
  for (double s = -1.0; s <= 1.0001; s += 0.01) {
    const double r = fallback_stick_r(FallbackMode::Manual, s, p);
    lo = std::min(lo, r);
    hi = std::max(hi, r);
  }
  std::printf("[SỐ] r theo cần: %.3f..%.3f, giữa %.3f\n", lo, hi, fallback_stick_r(FallbackMode::Manual, 0.05, p));
  EXPECT_LE(hi, 0.95 + 1e-12);
  EXPECT_GE(lo, 0.93 - 1e-12);
  EXPECT_NEAR(fallback_stick_r(FallbackMode::Manual, 0.08, p), 0.94, 1e-12) << "deadband 0.1 quanh giữa";
}

// (d) §16.2: đang lên → hãm r = 1 − k; đang xuống → không vượt hover (r = 1, không 1 + k).
TEST_F(AT4_Fb, BrakeSignNeverAboveHoverWhenDescending) {
  for (double v0 : {-1.0, -0.7, -0.3, -0.2})
    EXPECT_LE(fallback_brake(v0, p).r, 1.0) << v0;
  const Brake up = fallback_brake(0.5, p);
  EXPECT_NEAR(up.r, 1.0 - p.fallback_brake_k, 1e-12);
  EXPECT_NEAR(up.seconds, 0.7 / (kGravity * p.fallback_brake_k), 1e-9);
}

TEST_F(AT4_Fb, AltManualTiltClampedTo10Deg) {
  const double max = deg2rad(p.alt_manual_tilt_max_deg);
  double roll = deg2rad(30), pitch = deg2rad(-30);
  clamp_tilt_sp(roll, pitch, max);
  std::printf("[SỐ] nghiêng đặt 30°/−30° → tổng %.2f°\n", rad2deg(std::hypot(roll, pitch)));
  EXPECT_NEAR(std::hypot(roll, pitch), max, 1e-12);
  EXPECT_NEAR(roll, -pitch, 1e-12) << "giữ hướng nghiêng";
  roll = deg2rad(5), pitch = 0;
  clamp_tilt_sp(roll, pitch, max);
  EXPECT_NEAR(roll, deg2rad(5), 1e-12) << "dưới 10° không đổi";
}

// §19.4: chặn leo phụ tính bằng lực riêng đứng THẾ GIỚI, không bằng f thân.
TEST_F(AT4_Fb, ClimbGuardUsesWorldFrameSpecificForce) {
  auto r_after = [&](double a_up_world) {
    AltFallback fb(p);
    FallbackRef ref;
    ref.hover_ref = kH;
    ref.vz_at_loss = -0.3;  // không hãm
    ref.bias_learned = true;
    ref.first_sample_t = -10;
    fb.enter(FallbackMode::Manual, ref);
    FallbackOutput o;
    for (double t = kDt; t < 2.0; t += kDt) {
      FallbackInput in;
      in.t = t;
      in.dt = kDt;
      in.stick = 1.0;
      in.f_up = kGravity * 0.95;   // thân: lực đẩy dưới g, nhìn như đang hạ
      in.a_up_world = a_up_world;  // thế giới: đang tăng tốc đi lên
      in.gyro = 0.5;               // không nghi chạm đất
      in.c_prev = kH;
      o = fb.step(in);
    }
    return o.r;
  };
  const double climbing = r_after(+0.5), sinking = r_after(-0.5);
  std::printf("[SỐ] r sau 2 s: a_up thế giới +0.5 → %.3f, −0.5 → %.3f\n", climbing, sinking);
  EXPECT_NEAR(sinking, 0.95, 1e-9);
  EXPECT_LT(climbing, 0.95 - p.climb_guard_step + 1e-9);
}

TEST_F(AT4_Fb, UnlearnedBiasAddsRMargin) {
  auto r_of = [&](bool learned) {
    AltFallback fb(p);
    FallbackRef ref;
    ref.hover_ref = kH;
    ref.vz_at_loss = -0.3;
    ref.bias_learned = learned;
    ref.first_sample_t = -10;
    fb.enter(FallbackMode::Manual, ref);
    FallbackInput in;
    in.t = 0.1;
    in.dt = kDt;
    in.stick = 1.0;
    in.f_up = kGravity;
    in.gyro = 0.5;
    in.c_prev = kH;
    return fb.step(in).r;
  };
  std::printf("[SỐ] r cần hết lên: đã học bias %.3f, chưa học %.3f\n", r_of(true), r_of(false));
  EXPECT_NEAR(r_of(true) - r_of(false), p.unlearned_r_margin, 1e-12);
}

// Sửa A: bias đóng băng lúc mất (FallbackRef.accel_bias) được trừ khỏi f của hover_ref.
TEST_F(AT4_Fb, BiasFrozenAtLoss) {
  auto hover_after = [&](double snapshot, bool learned) {
    Case c;
    c.mode = FallbackMode::Manual;
    c.h0 = 0.6;
    c.v0 = -0.3;
    c.b_raw = 0.24;
    c.b_learned = snapshot;
    c.bias_learned = learned;
    AltFallback fb(p);
    for (int i = 0; i < 200; ++i) fb.hover().track(kH, kGravity + 0.24 - (learned ? snapshot : 0), kDt);
    FallbackRef ref;
    ref.hover_ref = kH;
    ref.vz_at_loss = -0.3;
    ref.accel_bias = snapshot;
    ref.bias_learned = learned;
    ref.first_sample_t = -10;
    fb.enter(FallbackMode::Manual, ref);
    FallbackOutput o;
    // Trên không, ga = H: lực riêng thật = g, đo = g + 0.24.
    for (double t = kDt; t < 1.0; t += kDt) {
      FallbackInput in;
      in.t = t;
      in.dt = kDt;
      in.stick = 0;
      in.f_up = kGravity + 0.24;
      in.gyro = 0.5;
      in.c_prev = kH;
      o = fb.step(in);
    }
    return o.hover_ref;
  };
  const double frozen = hover_after(0.24, true), unlearned = hover_after(0.24, false);
  std::printf("[SỐ] hover_ref sau 1 s (thật %.3f): bias đóng băng 0.24 → %.4f; chưa học (bias 0) → %.4f\n", kH, frozen,
              unlearned);
  EXPECT_NEAR(frozen, kH, 0.002);
  EXPECT_NEAR(unlearned, kH * kGravity / (kGravity + 0.24), 0.002);
}

// §20.6 dòng BLIND: h0 ≤ 0.6, v0 −0.7…+0.5: chạm ≤ 1.5; lực > mg ≤ 0.1 s; leo sau hãm ≤ 0.02 m.
TEST_F(AT4_Fb, BlindDescentFromReachableStates) {
  const Agg a = grid(p, FallbackMode::Blind, {0.0}, p.alt_max_m);
  a.print("BLIND lưới §20.6");
  EXPECT_EQ(a.no_touch, 0);
  EXPECT_LE(Agg::mx(a.touch), 1.5);
  EXPECT_LE(Agg::mx(a.climb), 0.02);
  EXPECT_EQ(a.false_confirm, 0);
}

TEST_F(AT4_Fb, BlindThrustAboveMgUnder0p1s) {
  const Agg a = grid(p, FallbackMode::Blind, {0.0}, p.alt_max_m);
  std::printf("[SỐ] BLIND lực > mg cộng dồn: max %.3f s, p95 %.3f s\n", Agg::mx(a.above_mg), Agg::p95(a.above_mg));
  EXPECT_LE(Agg::mx(a.above_mg), 0.1);
}

// §20.6 dòng ALT_MANUAL r 0.93–0.95: leo sau hãm ≤ 0.02 m; lực > mg ≤ 1.1 s.
TEST_F(AT4_Fb, AltManualGridNoClimbAfterBrake) {
  const Agg a = grid(p, FallbackMode::Manual, {-1.0, 0.0, 1.0}, p.alt_max_m);
  a.print("ALT_MANUAL lưới §20.6");
  EXPECT_LE(Agg::mx(a.climb), 0.02);
  EXPECT_LE(Agg::mx(a.above_mg), 1.1);
  EXPECT_EQ(a.false_confirm, 0);
}

// §20.1: b ±0.24, σ 0.8, b dư ±0.05 sau sửa A; ALT_MANUAL r 0.95 không leo kể cả hover_ref sai +9 %.
TEST_F(AT4_Fb, HoverRefWithVibrationBiasRemoved) {
  Agg a;
  unsigned seed = 100;
  for (double b : {-0.24, 0.24})
    for (double res : {-0.05, 0.0, 0.05})
      for (double e0 : {0.0, 0.09})
        for (double h0 : {0.3, 0.6})
          for (int k = 0; k < 5; ++k) {
            Case c;
            c.mode = FallbackMode::Manual;
            c.stick = 1.0;
            c.h0 = h0;
            c.v0 = 0;
            c.b_raw = b;
            c.b_learned = b - res;
            c.sigma = 0.8;
            c.e0 = e0;
            c.seed = seed++;
            a.add(run_case(p, c));
          }
  a.print("ALT_MANUAL r 0.95, b ±0.24, σ 0.8, e0 +9 %");
  EXPECT_LE(Agg::mx(a.climb), 0.02);
  EXPECT_LE(Agg::mx(a.above_mg), 1.1);
}

// §17.1 / §17.6: số đoán sai −30…+30 %, mất ToF 0.1 / 0.5 / 1 / 2 s sau rời đất → không leo sau hãm,
// chạm ≤ 1.5 m/s. In thêm thời gian lực đẩy > mg sau pha hãm.
TEST_F(AT4_Fb, HoverRefConvergesFromBadInit) {
  Agg a;
  unsigned seed = 300;
  int no_lift = 0;
  for (FallbackMode m : {FallbackMode::Manual, FallbackMode::Blind})
    for (double guess : {0.7, 0.85, 1.15, 1.3})
      for (double sigma : {0.0, 0.8})
        for (double after : {0.1, 0.5, 1.0, 2.0}) {
          Params q = p;
          q.hover_thrust_guess = kH * guess;
          q.hover_tether = 0;
          bool lifted = false;
          const Result r = run_liftoff(q, m, 0.0, sigma, after, seed++, &lifted);
          if (lifted) a.add(r); else ++no_lift;
        }
  a.print("số đoán sai ±30 %, mất ToF 0.1–2 s sau rời đất");
  std::printf("[SỐ] không rời đất trong 3 s (bỏ qua): %d\n", no_lift);
  EXPECT_EQ(a.no_touch, 0);
  EXPECT_LE(Agg::mx(a.touch), 1.5);
  EXPECT_LE(Agg::mx(a.climb), 0.02);
}

// §20.6: trên sàn σ 0.8 → xác nhận p95 ≤ 1.0 s, tối đa ≤ 2 s.
TEST_F(AT4_Fb, TouchdownConfirmOnFloorWithVibration) {
  Agg a;
  unsigned seed = 500;
  for (FallbackMode m : {FallbackMode::Manual, FallbackMode::Blind})
    for (double b : {-0.05, 0.0, 0.05})
      for (double e0 : {-0.05, 0.0, 0.05})
        for (double h0 : {0.2, 0.6})
          for (int k = 0; k < 4; ++k) {
            Case c;
            c.mode = m;
            c.stick = 0;
            c.h0 = h0;
            c.v0 = -0.3;
            c.b_raw = 0.24 + b;
            c.b_learned = 0.24;
            c.sigma = 0.8;
            c.e0 = e0;
            c.seed = seed++;
            a.add(run_case(p, c));
          }
  a.print("nhận chạm σ 0.8");
  EXPECT_EQ(a.unconfirmed, 0);
  EXPECT_EQ(a.false_confirm, 0);
  EXPECT_LE(Agg::p95(a.confirm), 1.0);
  EXPECT_LE(Agg::mx(a.confirm), 2.0);
}

// §20.6 trên không: 0 xác nhận nhầm, hủy ≤ 0.3 s, Δv ≤ 0.35 m/s.
TEST_F(AT4_Fb, ProbeAbortsInAirWithin0p3s) {
  Agg a = grid(p, FallbackMode::Manual, {-1.0, 1.0}, p.alt_max_m);
  const Agg b = grid(p, FallbackMode::Blind, {0.0}, p.alt_max_m);
  for (double x : b.abort_s) a.abort_s.push_back(x);
  for (double x : b.probe_dv) a.probe_dv.push_back(x);
  std::printf("[SỐ] thử giảm ga trên không: %zu lần chạy có hủy; hủy max %.3f s p95 %.3f s; Δv max %.3f m/s; "
              "xác nhận nhầm %d\n",
              a.abort_s.size(), Agg::mx(a.abort_s), Agg::p95(a.abort_s), Agg::mx(a.probe_dv),
              a.false_confirm + b.false_confirm);
  EXPECT_EQ(a.false_confirm + b.false_confirm, 0);
  EXPECT_LE(Agg::mx(a.abort_s), 0.3);
  EXPECT_LE(Agg::mx(a.probe_dv), 0.35);
}

// §20.3: không thử giảm ga trước t_min.
TEST_F(AT4_Fb, NoTouchdownProbeBeforeTmin) {
  Agg a;
  unsigned seed = 700;
  for (double h0 : {0.2, 0.4, 0.6})
    for (double v0 : {-0.7, 0.0, 0.3})
      for (double sigma : {0.0, 0.8}) {
        Case c;
        c.mode = FallbackMode::Blind;
        c.h0 = h0;
        c.v0 = v0;
        c.sigma = sigma;
        c.seed = seed++;
        a.add(run_case(p, c));
      }
  AltFallback fb(p);
  FallbackRef ref;
  ref.h_loss = 0.6;
  ref.bias_learned = true;
  fb.enter(FallbackMode::Blind, ref);
  std::printf("[SỐ] t_min từ 0.6 m, v0 0: %.3f s; số lần thử trước t_min: %d\n", fb.t_min(), a.probe_early);
  EXPECT_EQ(a.probe_early, 0);
  EXPECT_GT(fb.t_min(), 0.5);
}

// §18.1: nằm trên sàn 60 s không xác nhận được (|ω| lớn), σ 0.8, hover_ref sai lên → không nhấc lại.
TEST_F(AT4_Fb, RestingOnFloorUnconfirmed60sWithVibrationNeverLifts) {
  double h_max = 0;
  int lifted = 0, confirmed = 0;
  unsigned seed = 900;
  for (FallbackMode m : {FallbackMode::Manual, FallbackMode::Blind})
    for (double res : {-0.05, 0.05})
      for (double e0 : {0.05, 0.09}) {
        Case c;
        c.mode = m;
        c.stick = 1.0;
        c.h0 = 0;
        c.v0 = 0;
        c.b_raw = 0.24 + res;
        c.b_learned = 0.24;
        c.sigma = 0.8;
        c.e0 = e0;
        c.seed = seed++;
        c.run_s = 60;
        c.gyro_floor = 1.0;  // không bao giờ nghi chạm
        const Result r = run_case(p, c);
        h_max = std::max(h_max, r.h_end);
        lifted += r.v_touch >= 0 || r.h_end > 0;
        confirmed += r.confirmed;
      }
  std::printf("[SỐ] nằm sàn 60 s: nhấc lên %d lần, h cuối max %.4f m, xác nhận %d\n", lifted, h_max, confirmed);
  EXPECT_EQ(lifted, 0);
  EXPECT_EQ(confirmed, 0);
}

// §19.1 / §20.5: mất ToF 0–0.3 s sau khi bắt đầu rời đất, guess ±30 %, σ 0.8, b ±0.24 (chưa học).
// In thêm bản §21.2 (hover_tether đo, sai ±5 %), không chấm riêng.
TEST_F(AT4_Fb, LossAtLiftoffBeforeFirstSample) {
  auto sweep = [&](const std::vector<double>& errs, bool tether, unsigned seed, int* no_lift) {
    Agg a;
    double worst_after = -1, worst_climb = -1;
    for (FallbackMode m : {FallbackMode::Manual, FallbackMode::Blind})
      for (double e : errs)
        for (double b : {-0.24, 0.0, 0.24})
          for (double sigma : {0.0, 0.8})
            for (double after : {0.0, 0.05, 0.1, 0.2, 0.3}) {
              Params q = p;
              q.hover_thrust_guess = kH * (tether ? 1.0 : e);
              q.hover_tether = tether ? kH * e : 0;
              bool lifted = false;
              const Result r = run_liftoff(q, m, b, sigma, after, seed++, &lifted);
              if (!lifted) { ++*no_lift; continue; }
              a.add(r);
              if (r.climb > worst_climb) { worst_climb = r.climb; worst_after = after; }
            }
    std::printf("[SỐ]   leo lớn nhất %.3f m khi mất ToF %.2f s sau rời đất\n", worst_climb, worst_after);
    return a;
  };
  int nl_guess = 0, nl_tether = 0;
  const Agg guess = sweep({0.7, 1.0, 1.3}, false, 1100, &nl_guess);
  guess.print("mất ToF lúc rời đất, số đoán ±30 % (tether_mode)");
  const Agg tether = sweep({0.95, 1.0, 1.05}, true, 2100, &nl_tether);
  tether.print("mất ToF lúc rời đất, hover_tether ±5 % (§21.2, thông tin)");
  std::printf("[SỐ] không rời đất trong 3 s (bỏ qua): số đoán %d, hover_tether %d\n", nl_guess, nl_tether);
  EXPECT_EQ(guess.no_touch, 0);
  EXPECT_LE(Agg::mx(guess.touch), 1.5);
  EXPECT_LE(Agg::mx(guess.climb), 0.02);
  EXPECT_EQ(guess.false_confirm, 0);
}

// TC6 hạ mù (goal): chạm ≤ 1.5 m/s từ alt_max (0.6 m drone thật). In thêm 0.8 m (độ cao kịch bản Gazebo), không chấm.
TEST_F(TC6b_Blind, TouchdownLeq1p5) {
  const Agg a = grid(p, FallbackMode::Blind, {0.0}, p.alt_max_m);
  Params q = p;
  q.alt_max_m = 0.8;
  const Agg b = grid(q, FallbackMode::Blind, {0.0}, 0.8);
  std::printf("[SỐ] BLIND chạm: h0 ≤ 0.6 max %.2f m/s; h0 ≤ 0.8 (thông tin) max %.2f m/s\n", Agg::mx(a.touch),
              Agg::mx(b.touch));
  EXPECT_LE(Agg::mx(a.touch), 1.5);
}

// §19.2: ToF có lại khi đang hạ: h > 0.20 m → chạm ≤ 0.5 m/s; h ≤ 0.20 m (vz < −0.5) → ≤ 1.5 m/s.
// Bộ điều khiển độ cao THẬT (pi.conf), tích phân 0, trần ga 1.3·hover_ref, vùng chậm thắng slew.
TEST_F(TC6b_Regain, RegainTofNearGround) {
  double worst_low = 0, worst_high = 0;
  for (double h0 : {0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.4})
    for (double v0 : {-0.5, -0.7, -0.9, -1.1})
      for (double e0 : {-0.05, 0.0, 0.05}) {
        Plant pl;
        pl.h = h0;
        pl.v = v0;
        pl.c_act = 0.93 * kH;  // đang hạ trong ALT_MANUAL
        AltitudeController ctl(p);
        ctl.reset();
        ctl.hold(h0);
        ctl.begin_slew(v0);
        ctl.set_hover_ref(kH * (1 + e0));
        ctl.set_collective_cap(p.regain_collective_max_ratio * kH * (1 + e0));
        for (double t = kDt; t < 3.0 && pl.t_touch < 0; t += kDt) {
          const double vz_sp = ctl.vz_setpoint(0.0, pl.h, kDt);
          pl.step(ctl.collective(vz_sp, pl.v, 1.0, kDt), t);
        }
        const double vt = std::max(pl.v_touch, 0.0);
        if (h0 <= p.tof_regain_low_h_m + 1e-9) worst_low = std::max(worst_low, vt);
        else worst_high = std::max(worst_high, vt);
      }
  std::printf("[SỐ] có lại ToF: h ≤ 0.20 chạm max %.2f m/s (≤ 1.5); h > 0.20 chạm max %.2f m/s (≤ 0.5)\n", worst_low,
              worst_high);
  EXPECT_LE(worst_low, 1.5);
  EXPECT_LE(worst_high, 0.5);
}

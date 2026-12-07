#include "core/flight_loop.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace drone {

namespace {
// Chép chuỗi vào mảng cố định, cắt ở ranh giới ký tự UTF-8 (không cắt giữa ký tự).
void copy_utf8(const std::string& src, std::array<char, 96>& dst) {
  std::size_t n = std::min(src.size(), dst.size() - 1);
  while (n > 0 && n < src.size() && (static_cast<unsigned char>(src[n]) & 0xC0) == 0x80) --n;
  std::memcpy(dst.data(), src.data(), n);
  dst[n] = '\0';
}
}  // namespace

FlightLoop::FlightLoop(const Params& p, ImuSource& imu, RangeSource& range, PilotInput& pilot,
                       MotorSink& motors, Clock& clock, Options options)
    : p_(p), imu_(imu), range_(range), pilot_(pilot), motors_(motors), clock_(clock), estimator_(p),
      gyro_cal_(p), alt_est_(p), alt_ctl_(p), mapper_(p), fsm_(p, options), att_ctl_(p), rate_ctl_(p), gate_(p),
      fallback_(p) {}

bool FlightLoop::sample_valid(const ImuSample& s, double dt) const {
  if (!s.gyro.finite() || !s.accel.finite() || !std::isfinite(s.t)) return false;
  if (s.gyro.norm() > p_.gyro_max_rad_s || s.accel.norm() > p_.accel_max_m_s2) return false;
  // Mẫu đầu tiên chưa có dt để so.
  if (dt >= 0 && (dt < p_.imu_dt_min_s || dt > p_.imu_dt_max_s)) return false;
  return true;
}

CycleRecord FlightLoop::step() {
  CycleRecord r;
  const double nominal_dt = 1.0 / p_.loop_rate_hz;

  // 1. Chờ IMU: chỗ chặn duy nhất.
  const auto sample = imu_.wait_sample(p_.imu_timeout_s);
  r.t = clock_.now();
  if (last_good_imu_t_ < 0) last_good_imu_t_ = r.t;  // tính timeout từ lúc khởi động

  double dt = nominal_dt;
  Vec3 accel_c;        // lực riêng đã trừ f_bias theo trục z thân (§17.2)
  if (sample) {
    const double sdt = prev_sample_t_ < 0 ? -1.0 : sample->t - prev_sample_t_;
    if (sample_valid(*sample, sdt)) {
      if (sdt > 0) dt = sdt;
      prev_sample_t_ = sample->t;
      bad_samples_ = 0;
      last_good_imu_t_ = r.t;
      r.imu_ok = true;
      r.imu = *sample;
      if (prev_state_ == FlightState::Disarmed) {
        // Chỉ đo bias khi motor tắt; lúc bay giữ nguyên giá trị đã đo.
        gyro_cal_.update(*sample, dt);
        if (gyro_cal_.ready()) estimator_.set_gyro_bias(gyro_cal_.bias());
        if (gyro_cal_.ready() && gyro_cal_.still()) {
          f_bias_ = gyro_cal_.f_bias();
          f_bias_t_ = r.t;
        }
      }
      const bool in_flight = airborne(prev_state_);
      estimator_.update(*sample, dt, in_flight);
      accel_c = sample->accel;
      accel_c.z += f_bias_;  // f_z = −accel.z: trừ f_bias
      alt_est_.predict(estimator_.estimate().q, accel_c, dt);
    } else {
      // Mẫu sai: bỏ, nhưng vẫn lấy tem thời gian để dt lần sau đúng.
      if (std::isfinite(sample->t)) prev_sample_t_ = sample->t;
      ++bad_samples_;
    }
  }
  r.imu_fault = !estimator_.initialized() ||
                r.t - last_good_imu_t_ > p_.imu_timeout_s ||
                bad_samples_ >= p_.imu_bad_limit;

  // 2. Thời gian chu kỳ.
  r.cycle_s = prev_cycle_t_ < 0 ? nominal_dt : r.t - prev_cycle_t_;
  prev_cycle_t_ = r.t;
  overruns_ = r.cycle_s > p_.overrun_s ? overruns_ + 1 : 0;
  r.loop_fault = overruns_ >= p_.overrun_limit;

  // 3. Độ cao, phi công và state machine.
  const AttitudeEstimate est = estimator_.estimate();
  r.att = est.euler;
  if (const auto range = range_.poll()) {
    alt_est_.correct(*range, est.q);
    r.range_new = true;
    r.range_m = range->range_m;
  }
  r.alt = alt_est_.estimate(r.t);
  r.pilot = mapper_.update(pilot_.poll());
  r.gyro_calibrated = gyro_cal_.ready();
  r.esc = motors_.status();
  r.esc_detail = motors_.detail();
  FsmInput in;
  in.t = r.t;
  in.pilot = r.pilot;
  in.attitude = r.att;
  in.imu_fault = r.imu_fault;
  in.loop_fault = r.loop_fault;
  in.gyro_calibrated = r.gyro_calibrated;
  in.alt = r.alt;
  in.esc = r.esc;
  in.cycle_s = r.cycle_s;
  in.cmd_fault = cmd_fault_;
  in.f_bias_age_s = f_bias_t_ < 0 ? INFINITY : r.t - f_bias_t_;
  in.vib_sigma = vib_.sigma();
  in.tof_frames = r.alt.valid ? alt_est_.fixes_since_reacquired() : 0;
  in.touchdown = touchdown_;
  const FlightState state = fsm_.update(in);
  r.state = state;
  r.batt_low_warn = r.esc.battery_v <= p_.battery_warn_v;
  if (fsm_.reason() != reason_cache_) {  // chỉ sao chép khi đổi (không cấp phát mỗi chu kỳ)
    reason_cache_ = fsm_.reason();
    copy_utf8(reason_cache_, reason_text_);
  }
  r.reason = reason_text_;
  const bool fb_state = state == FlightState::AltManual || state == FlightState::BlindLanding;
  const bool fb_prev = prev_state_ == FlightState::AltManual || prev_state_ == FlightState::BlindLanding;
  const double bias_live = tof_flight_s_ >= p_.accel_bias_learn_min_s ? alt_est_.accel_bias() : 0.0;
  if (state != prev_state_) {
    rate_ctl_.reset();
    const FallbackMode mode = state == FlightState::BlindLanding ? FallbackMode::Blind : FallbackMode::Manual;
    if (fb_state && !fb_prev) {
      // Vào dự phòng: chụp hover_ref, vz và độ cao lúc mất, bias đóng băng (§15.2, §20.1, §20.3).
      FallbackRef ref;
      ref.hover_ref = fallback_.hover().value();
      ref.vz_at_loss = r.alt.vz;
      ref.t_loss = r.t;
      ref.h_loss = r.alt.h;
      ref.accel_bias = alt_est_.accel_bias();
      ref.bias_learned = tof_flight_s_ >= p_.accel_bias_learn_min_s;
      ref.first_sample_t = fallback_.hover().first_sample_t();
      fallback_.enter(mode, ref);
    } else if (fb_state) {
      fallback_.set_mode(mode);
    } else if (fb_prev) {
      fallback_.leave();
      touchdown_ = false;
      if (airborne(state)) {
        // Có lại ToF (§16.7, §17.5, §19.2): vz từ độ dốc ToF, tích phân 0, slew từ vz đo, trần ga 1.3·hover_ref.
        alt_est_.reacquire();
        r.alt = alt_est_.estimate(r.t);
        alt_ctl_.reset();
        alt_ctl_.hold(r.alt.h);
        alt_ctl_.begin_slew(r.alt.vz);
        alt_ctl_.set_collective_cap(p_.regain_collective_max_ratio * fallback_.hover_value());
      }
    }
    if (state == FlightState::Flying && !fb_prev) {
      // Cất cánh: bắt đầu từ độ cao hiện tại, tích phân sạch. Lấy lại điều khiển
      // từ LANDING: giữ tích phân (nó đang bù đúng ga hover).
      if (prev_state_ != FlightState::Landing) {
        alt_ctl_.reset();
        alt_ctl_.set_collective_cap(INFINITY);
      }
      alt_ctl_.hold(r.alt.h);
    }
  }
  if (!airborne(state)) {  // trên đất: lần bay sau đo lại hover_ref, học lại bias
    fallback_.hover().reset();
    alt_ctl_.set_hover_ref(0);
    tof_flight_s_ = 0;
    touchdown_ = false;
  }
  if (!motors_on(state)) {  // xuống đất: lần bay sau học lại
    hover_still_s_ = 0;
    alt_ctl_.set_hover_learned(false);
  }
  // σ_f ở ARMED (cổng rung §18.3): LPF touchdown_lpf_hz rồi σ.
  if (state == FlightState::Armed && r.imu_ok) {
    vib_.add(vib_lpf_.update(-accel_c.z, dt, p_.touchdown_lpf_hz));
  } else if (state != FlightState::Armed) {
    vib_lpf_.reset();
    vib_.reset();
  }
  prev_state_ = state;

  // 4. Điều khiển (chỉ khi đang bay).
  MotorThrust requested{};
  const bool flying = airborne(state);
  if (flying && r.imu_ok) {
    double roll_sp = r.pilot.roll_sp, pitch_sp = r.pilot.pitch_sp, yaw_rate_sp = r.pilot.yaw_rate_sp;
    const double cos_tilt = std::cos(tilt_of(r.att));
    if (!fb_state) {
      // Có ToF: hover_ref đo từ lực riêng (§16.1, §19.1), là feedforward của bộ điều khiển (§17.5).
      fallback_.hover().track(c_prev_, -accel_c.z - bias_live, dt);
      if (r.alt.valid) {
        tof_flight_s_ += dt;
        fallback_.hover().push_tof_sample(r.alt.h > p_.tof_near_ground_m, r.t);
      }
      alt_ctl_.set_hover_ref(fallback_.hover().value());
    }
    if (state == FlightState::Flying) {
      r.vz_sp = alt_ctl_.vz_setpoint(r.pilot.climb, r.alt.h, dt);
      r.collective = alt_ctl_.collective(r.vz_sp, r.alt.vz, cos_tilt, dt);
      // Học ga hover: bay có độ cao, |vz| nhỏ, liên tục hover_learn_s (chỉ dùng cho trần alt_unlearned_max_m).
      if (r.alt.valid && std::abs(r.alt.vz) < p_.hover_learn_vz_tol) hover_still_s_ += dt;
      else hover_still_s_ = 0;
      if (hover_still_s_ >= p_.hover_learn_s) alt_ctl_.set_hover_learned(true);
    } else if (state == FlightState::Landing) {
      roll_sp = pitch_sp = yaw_rate_sp = 0;  // LANDING: giữ thăng bằng
      r.vz_sp = alt_ctl_.clamp_slow_zone(-p_.landing_descent_m_s, r.alt.h);
      r.collective = alt_ctl_.collective(r.vz_sp, r.alt.vz, cos_tilt, dt);
    } else {
      // ALT_MANUAL: nghiêng ≤ 10° (§19.4); BLIND_LANDING: giữ thăng bằng.
      if (state == FlightState::AltManual) clamp_tilt_sp(roll_sp, pitch_sp, deg2rad(p_.alt_manual_tilt_max_deg));
      else roll_sp = pitch_sp = yaw_rate_sp = 0;
      FallbackInput fi;
      fi.t = r.t;
      fi.dt = dt;
      fi.stick = state == FlightState::AltManual ? r.pilot.climb : NAN;
      fi.f_up = -accel_c.z;
      fi.a_up_world = -est.q.rotate(accel_c).z - kGravity;
      fi.gyro = est.rates.norm();
      fi.cos_tilt = cos_tilt;
      fi.c_prev = c_prev_;
      const FallbackOutput fo = fallback_.step(fi);
      r.collective = fo.collective;
      touchdown_ = fo.touchdown;
      r.fb_r = fo.r;
      r.td_suspect = fo.suspect || fo.probing;
      r.td_confirm = fo.touchdown;
    }
    r.h_sp = alt_ctl_.h_sp();
    r.rate_sp = att_ctl_.update(r.att, roll_sp, pitch_sp, yaw_rate_sp);
    r.u = rate_ctl_.update(r.rate_sp, est.rates, dt, /*integrate=*/true);
    requested = mixer_.mix(r.collective, r.u, p_.idle_thrust);
  } else if (flying) {
    // Lỡ một mẫu IMU khi đang bay: giữ lệnh đã gửi chu kỳ trước. Nếu kéo dài quá
    // imu_timeout_s thì FSM đã chuyển FAULT ở trên.
    requested = last_sent_;
  }
  c_prev_ = flying ? r.collective : (motors_on(state) ? p_.idle_thrust : 0.0);
  if (!flying && r.imu_ok) fallback_.hover().track(c_prev_, -accel_c.z, dt);  // bộ lọc chạy sẵn trước khi cất cánh
  r.hover_ref = fb_state ? fallback_.hover_value() : fallback_.hover().value();
  r.hover_learned = alt_ctl_.hover_learned();
  r.accel_bias_z = alt_est_.accel_bias();
  r.vz_at_loss = fb_state ? fallback_.ref().vz_at_loss : NAN;
  r.vib_sigma = vib_.sigma();

  // 5. Cổng an toàn → motor.
  const SafeCommand cmd = gate_.apply(state, requested);
  motors_.write(cmd);
  last_sent_ = cmd.thrust();  // trên đất = 0 / không tải: lệnh giữ lại chỉ đến từ lần bay này
  cmd_fault_ = cmd.non_finite();
  r.armed_sent = cmd.armed();
  r.thrust = cmd.thrust();
  return r;
}

}  // namespace drone

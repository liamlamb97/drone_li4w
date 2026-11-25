#include "core/flight_loop.hpp"

#include <cmath>

namespace drone {

FlightLoop::FlightLoop(const Params& p, ImuSource& imu, RangeSource& range, PilotInput& pilot,
                       MotorSink& motors, Clock& clock)
    : p_(p), imu_(imu), range_(range), pilot_(pilot), motors_(motors), clock_(clock), estimator_(p),
      gyro_cal_(p), alt_est_(p), alt_ctl_(p), mapper_(p), fsm_(p), att_ctl_(p), rate_ctl_(p), gate_(p), hover_est_(p.hover_thrust_guess) {}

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
      }
      const bool in_flight = prev_state_ == FlightState::Flying || prev_state_ == FlightState::Landing;
      estimator_.update(*sample, dt, in_flight);
      alt_est_.predict(estimator_.estimate().q, sample->accel, dt);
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
  }
  r.alt = alt_est_.estimate(r.t);
  r.pilot = mapper_.update(pilot_.poll());
  r.gyro_calibrated = gyro_cal_.ready();
  FsmInput in{r.t, r.pilot, r.att, r.imu_fault, r.loop_fault, r.gyro_calibrated, r.alt};
  const FlightState state = fsm_.update(in);
  r.state = state;
  if (state != prev_state_) {
    rate_ctl_.reset();
    if (state == FlightState::Flying) {
      // Cất cánh: bắt đầu từ độ cao hiện tại, tích phân sạch. Lấy lại điều khiển
      // từ LANDING: giữ tích phân (nó đang bù đúng ga hover).
      if (prev_state_ != FlightState::Landing) alt_ctl_.reset();
      alt_ctl_.hold(r.alt.h);
    }
  }
  prev_state_ = state;

  // 4. Điều khiển (chỉ khi đang bay).
  MotorThrust requested{};
  const bool flying = state == FlightState::Flying || state == FlightState::Landing;
  if (flying && r.imu_ok) {
    double roll_sp = r.pilot.roll_sp, pitch_sp = r.pilot.pitch_sp, yaw_rate_sp = r.pilot.yaw_rate_sp;
    const double cos_tilt = std::cos(tilt_of(r.att));
    if (state == FlightState::Flying) {
      r.vz_sp = alt_ctl_.vz_setpoint(r.pilot.climb, r.alt.h);
      r.collective = alt_ctl_.collective(r.vz_sp, r.alt.vz, cos_tilt, dt);
      // Ước lượng ga hover (lọc τ ≈ 1 s) để dành cho lúc phải hạ hở vòng.
      hover_est_ += (dt / (1.0 + dt)) * (r.collective * cos_tilt - hover_est_);
    } else {
      roll_sp = pitch_sp = yaw_rate_sp = 0;  // LANDING: giữ thăng bằng
      if (fsm_.landing_blind()) {
        r.collective = p_.landing_thrust_ratio * hover_est_;
      } else {
        r.vz_sp = -p_.landing_descent_m_s;
        r.collective = alt_ctl_.collective(r.vz_sp, r.alt.vz, cos_tilt, dt);
      }
    }
    r.h_sp = alt_ctl_.h_sp();
    r.rate_sp = att_ctl_.update(r.att, roll_sp, pitch_sp, yaw_rate_sp);
    r.u = rate_ctl_.update(r.rate_sp, est.rates, dt, /*integrate=*/true);
    requested = mixer_.mix(r.collective, r.u, p_.idle_thrust);
    last_requested_ = requested;
  } else if (flying) {
    // Lỡ một mẫu IMU khi đang bay: giữ lệnh chu kỳ trước. Nếu kéo dài quá
    // imu_timeout_s thì FSM đã chuyển FAULT ở trên.
    requested = last_requested_;
  }

  // 5. Cổng an toàn → motor.
  const SafeCommand cmd = gate_.apply(state, requested);
  motors_.write(cmd);
  r.thrust = cmd.thrust();
  return r;
}

}  // namespace drone

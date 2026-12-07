#include "core/alt_fallback.hpp"

#include <algorithm>

namespace drone {

void clamp_tilt_sp(double& roll, double& pitch, double max_rad) {
  const double n = std::hypot(roll, pitch);
  if (n > max_rad && n > 0) {
    roll *= max_rad / n;
    pitch *= max_rad / n;
  }
}

// ---------- HoverRef ----------

void HoverRef::reset() {
  head_ = n_ = 0;
  sum_ = 0;
  first_t_ = -1;
}

void HoverRef::track(double c_cmd, double f_up, double dt) {
  c_lag_ += dt / (p_.esc_lag_tau_s + dt) * (c_cmd - c_lag_);
  const double c = c_lpf_.update(c_lag_, dt, p_.touchdown_lpf_hz);
  const double f = f_lpf_.update(f_up, dt, p_.touchdown_lpf_hz);
  x_now_ = f >= p_.f_valid_min_g * kGravity ? c * kGravity / f : NAN;
}

void HoverRef::push_tof_sample(bool above_ground, double t) {
  // Bỏ mẫu: còn nằm trên sàn (f = g + b không mang thông tin hover), ga chưa tới nửa mức hover, f xấu.
  if (!above_ground || !std::isfinite(x_now_) || c_lag_ < 0.5 * init_value()) return;
  const int w = std::clamp(p_.hover_ref_init_window, 1, kWindow);
  if (first_t_ < 0) first_t_ = t;
  if (n_ == w) {
    sum_ -= win_[static_cast<std::size_t>(head_)];
  } else {
    ++n_;
  }
  win_[static_cast<std::size_t>(head_)] = x_now_;
  sum_ += x_now_;
  head_ = (head_ + 1) % w;
}

double HoverRef::value() const { return has_samples() ? sum_ / n_ : init_value(); }

// ---------- hàm thuần ----------

double fallback_stick_r(FallbackMode mode, double stick, const Params& p) {
  if (mode == FallbackMode::Blind || !std::isfinite(stick)) return p.blind_r_max;
  double s = clamp(stick, -1.0, 1.0);
  const double a = std::fabs(s);
  s = a <= p.manual_deadband ? 0.0 : std::copysign((a - p.manual_deadband) / (1.0 - p.manual_deadband), s);
  return p.manual_r_min + (p.manual_r_max - p.manual_r_min) * (s + 1.0) / 2.0;
}

Brake fallback_brake(double vz_at_loss, const Params& p) {
  const double dv = p.fallback_v_target - vz_at_loss;
  if (dv >= 0) return {1.0, 0.0};  // đang xuống nhanh hơn đích: không hãm, không vượt hover (§16.2)
  return {1.0 - p.fallback_brake_k, -dv / (kGravity * p.fallback_brake_k)};
}

double touchdown_t_min(double h_loss, double vz_at_loss, double r_min, const Params& p) {
  const double a = (1.0 - p.touchdown_tmin_r_factor * r_min) * kGravity;  // gia tốc xuống nhanh nhất
  if (a <= 0) return INFINITY;
  const double h = std::max(h_loss, 0.0);
  return (vz_at_loss + std::sqrt(vz_at_loss * vz_at_loss + 2.0 * a * h)) / a;
}

// ---------- TouchdownDetector ----------

void TouchdownDetector::reset() {
  head_ = filled_ = aborts_ = 0;
  suspect_ = probing_ = confirmed_ = false;
  m_pre_ = 0;
  r_probe_ = 1;
  hold_s_ = 0;
}

double TouchdownDetector::tol(int n) const {
  return std::max(p_.touchdown_acc_tol, 3.0 * p_.vib_sigma_flight / std::sqrt(n / p_.lpf_corr_factor));
}

double TouchdownDetector::mean_e(int n) const {
  double s = 0;
  for (int i = 1; i <= n; ++i) s += e_[static_cast<std::size_t>((head_ - i + kRing) % kRing)];
  return s / n;
}

double TouchdownDetector::mean_w(int n) const {
  double s = 0;
  for (int i = 1; i <= n; ++i) s += w_[static_cast<std::size_t>((head_ - i + kRing) % kRing)];
  return s / n;
}

double TouchdownDetector::step(double e, double gyro, double dt, bool allowed, double r_now) {
  if (confirmed_) return std::min(r_now, p_.touchdown_c_ratio);
  e_[static_cast<std::size_t>(head_)] = e;
  w_[static_cast<std::size_t>(head_)] = gyro;
  head_ = (head_ + 1) % kRing;
  filled_ = std::min(filled_ + 1, kRing);

  const int pre = std::clamp(p_.touchdown_pre_window_n, 1, kRing);
  if (!probing_) {
    // Bước 1: trung bình có dấu của f − g nhỏ và gần như không quay (§18.2), chỉ sau t_min (§20.3).
    suspect_ = allowed && filled_ >= pre && std::fabs(mean_e(pre)) < tol(pre) &&
               mean_w(pre) < p_.touchdown_gyro_tol;
    if (!suspect_) return r_now;
    probing_ = true;
    m_pre_ = mean_e(pre);
    r_probe_ = r_now;
    hold_s_ = 0;
  }
  // Bước 2: giảm ga; trên không f giảm theo ⇒ hủy theo độ giảm tương đối (§20.2).
  r_probe_ = std::max(r_probe_ - p_.touchdown_ramp_per_s * dt, p_.touchdown_c_ratio);
  const int ab = std::clamp(p_.touchdown_abort_window_n, 1, kRing);
  bool abort = mean_e(ab) - m_pre_ < -p_.touchdown_abort_acc;
  if (!abort && r_probe_ <= p_.touchdown_c_ratio) {
    hold_s_ += dt;
    // §18.2: xác nhận khi |trung bình 100 mẫu| < tol; chưa đạt thì giữ ga c_ratio và xét lại mỗi chu kỳ.
    // Trên không f tụt theo ga nên luật hủy tương đối ở trên bắt được; không hủy ở đây (làm chậm xác nhận).
    if (hold_s_ >= p_.land_time_s) {
      const int n = std::min(100, kRing);
      if (std::fabs(mean_e(n)) < tol(n)) confirmed_ = true;
    }
  }
  if (abort) {
    probing_ = suspect_ = false;
    filled_ = 0;  // chờ đầy lại cửa sổ trước khi thử lại (§20.2)
    ++aborts_;
    return r_now;
  }
  return confirmed_ ? std::min(r_now, p_.touchdown_c_ratio) : std::min(r_now, r_probe_);
}

// ---------- AltFallback ----------

void AltFallback::enter(FallbackMode mode, const FallbackRef& ref) {
  mode_ = mode;
  ref_ = ref;
  active_ = true;
  td_.reset();
  brake_ = fallback_brake(ref.vz_at_loss, p_);
  braked_ = false;
  hover_lpf_ = ref.hover_ref;
  hover_cap_ = INFINITY;
  // Trong hover_ref_settle_s sau mẫu đầu (chưa có mẫu: sau lúc mất) dùng r_min cố định (§17.1, §19.1).
  settle_until_ = (ref.first_sample_t >= 0 ? ref.first_sample_t : ref.t_loss) + p_.hover_ref_settle_s;
  const double margin = ref.bias_learned ? 0.0 : p_.unlearned_r_margin;
  const double r_min = std::min(p_.manual_r_min, p_.blind_r_max) - margin;
  t_min_ = ref.t_loss + touchdown_t_min(ref.h_loss, ref.vz_at_loss, r_min, p_);
  v_up_ = ref.vz_at_loss;
  guard_since_ = -1;
  guard_next_ = 0;
  r_penalty_ = 0;
}

FallbackOutput AltFallback::step(const FallbackInput& in) {
  FallbackOutput out;
  const double bias = ref_.bias_learned ? ref_.accel_bias : 0.0;  // sửa A: bias đóng băng lúc mất
  hover_.track(in.c_prev, in.f_up - bias, in.dt);

  const bool in_brake = in.t < ref_.t_loss + brake_.seconds;
  if (!in_brake && !braked_) {
    braked_ = true;
    hover_cap_ = p_.hover_ref_cap_ratio * hover_lpf_;  // §18.1: từ đây không tăng quá 2 %
    v_up_ = p_.fallback_v_target;
  }
  // hover_ref tự sửa (§16.1), dừng khi đang thử giảm ga (§17.2), trần sau hãm (§18.1).
  if (!td_.probing() && std::isfinite(hover_.x()))
    hover_lpf_ += in.dt / (p_.hover_ref_tau_s + in.dt) * (hover_.x() - hover_lpf_);
  hover_lpf_ = std::min(hover_lpf_, hover_cap_);

  // Chặn leo phụ (§17.2, §18.4): tích phân lực riêng đứng THẾ GIỚI (§19.4).
  if (braked_) {
    v_up_ += (in.a_up_world - bias) * in.dt;
    if (v_up_ > p_.climb_guard_v) {
      if (guard_since_ < 0) guard_since_ = in.t;
      if (in.t - guard_since_ >= p_.climb_guard_s && in.t >= guard_next_) {
        r_penalty_ += p_.climb_guard_step;
        guard_next_ = in.t + 0.5;
      }
    } else {
      guard_since_ = -1;
    }
  }

  double r;
  if (in_brake) {
    r = brake_.r;
  } else {
    r = fallback_stick_r(mode_, in.stick, p_);
    if (in.t < settle_until_) r = std::min(r, p_.manual_r_min);
    if (!ref_.bias_learned) r -= p_.unlearned_r_margin;
    r = std::max(r - r_penalty_, std::min(r, p_.manual_r_min - p_.climb_guard_floor));
  }
  const bool allowed = !in_brake && in.t >= t_min_;
  r = td_.step(hover_.f_filtered() - kGravity, in.gyro, in.dt, allowed, r);

  out.r = r;
  out.hover_ref = hover_lpf_;
  out.collective = clamp(r * hover_lpf_ / std::max(in.cos_tilt, 0.5), p_.collective_min, p_.collective_max);
  out.suspect = td_.suspect();
  out.probing = td_.probing();
  out.touchdown = td_.confirmed();
  return out;
}

}  // namespace drone

#pragma once
// TẠM (Drone/architecture-flight.md §21.2): dự phòng mất ToF khi bay, chưa chấm PASS tới khi đo P1–P3.
// Ga ALT_MANUAL / BLIND_LANDING = r·hover_ref (§15.2, §16.2, §19.3, §19.6), hover_ref đo từ lực riêng
// (§16.1, §17.3, §19.1, §20.1, §20.5), trần sau pha hãm (§18.1), chặn leo phụ (§17.2, §19.4),
// nhận chạm đất bằng thử giảm ga (§15.3, §18.2, §20.2, §20.3). Thuần: không gọi hệ điều hành.
// Đơn vị lực riêng: m/s², trục z thân hướng LÊN (đứng yên ≈ +g).

#include <array>
#include <cmath>
#include <cstdint>

#include "core/math.hpp"
#include "core/params.hpp"

namespace drone {

// Lọc thông thấp bậc 1 theo tần số cắt.
class Lpf {
 public:
  double update(double x, double dt, double hz) {
    if (!init_) {
      y_ = x;
      init_ = true;
    } else {
      const double tau = 1.0 / (2.0 * kPi * hz);
      y_ += dt / (tau + dt) * (x - y_);
    }
    return y_;
  }
  void reset() { init_ = false; }
  double value() const { return y_; }

 private:
  double y_ = 0;
  bool init_ = false;
};

// σ của một tín hiệu (Welford), dùng cho σ_f lúc ARMED (§18.3, §19.7).
class RunningStats {
 public:
  void add(double x) {
    ++n_;
    const double d = x - mean_;
    mean_ += d / n_;
    m2_ += d * (x - mean_);
  }
  void reset() { *this = RunningStats{}; }
  int count() const { return n_; }
  double sigma() const { return n_ > 1 ? std::sqrt(m2_ / n_) : INFINITY; }

 private:
  int n_ = 0;
  double mean_ = 0, m2_ = 0;
};

// Kẹp góc nghiêng đặt TỔNG (roll, pitch) ≤ max_rad (ALT_MANUAL ≤ 10°, §19.4).
void clamp_tilt_sp(double& roll, double& pitch, double max_rad);

// Ga hover (đơn vị ga, lực dọc trục thân) đo từ lực riêng: x = c_trễ·g / f (§17.3).
// c_trễ = ga lệnh qua mô hình trễ motor bậc 1 (esc_lag_tau_s, §20.5); c_trễ và f cùng qua LPF
// touchdown_lpf_hz (f lọc 5 Hz §16.1; lọc c giống hệt để hai bên cùng trễ, không lệch khi tăng tốc).
// Khi bay có ToF: trung bình trượt hover_ref_init_window mẫu (§19.1), bỏ mẫu khi còn sát sàn (§20.5).
// Giá trị khởi tạo = hover_tether nếu đã đo, không thì hover_thrust_guess (§21.2 thắng §19.1/§20.5).
class HoverRef {
 public:
  explicit HoverRef(const Params& p) : p_(p) {}

  void reset();  // trên đất: lần bay sau đo lại (bộ lọc vẫn chạy)
  // Mỗi chu kỳ: ga tổng đã lệnh chu kỳ trước + lực riêng (đã khử bias, sửa A).
  void track(double c_cmd, double f_up, double dt);
  // Bay có ToF: đưa mẫu x hiện tại vào cửa sổ; above_ground = ToF > tof_near_ground_m.
  void push_tof_sample(bool above_ground, double t);

  double init_value() const { return p_.hover_tether > 0 ? p_.hover_tether : p_.hover_thrust_guess; }
  bool has_samples() const { return n_ >= p_.hover_ref_init_min_n; }
  double value() const;      // trung bình cửa sổ khi đủ mẫu, không thì giá trị khởi tạo
  double x() const { return x_now_; }  // mẫu hiện tại; NaN khi f < f_valid_min_g·g
  double f_filtered() const { return f_lpf_.value(); }
  double lagged_command() const { return c_lag_; }
  double first_sample_t() const { return first_t_; }  // < 0: chưa có mẫu nào trên không

 private:
  static constexpr int kWindow = 256;  // ≥ hover_ref_init_window
  const Params& p_;
  std::array<double, kWindow> win_{};
  int head_ = 0, n_ = 0;
  double sum_ = 0;
  double c_lag_ = 0;
  Lpf c_lpf_, f_lpf_;
  double x_now_ = NAN;
  double first_t_ = -1;
};

enum class FallbackMode : uint8_t { Manual, Blind };

// Chụp ở chu kỳ vào ALT_MANUAL / BLIND_LANDING (§15.2).
struct FallbackRef {
  double hover_ref = 0;      // ga hover lúc mất (HoverRef::value())
  double vz_at_loss = 0;     // m/s, dương = lên
  double t_loss = 0;         // s
  double h_loss = 0;         // m, độ cao ToF cuối (tính t_min, §20.3)
  double accel_bias = 0;     // m/s², bias đứng của AltitudeEstimator, đóng băng lúc mất (§20.1)
  bool bias_learned = false; // ToF hợp lệ trong FLYING ≥ accel_bias_learn_min_s
  double first_sample_t = -1;  // HoverRef::first_sample_t()
};

struct FallbackInput {
  double t = 0, dt = 0;
  double stick = NAN;      // cần trái −1..1 (ALT_MANUAL); NaN = mù
  double f_up = 0;         // lực riêng trục z thân, đã trừ f_bias, CHƯA trừ accel_bias
  double a_up_world = 0;   // (R·f)_z − g theo trục đứng thế giới (chặn leo, §19.4)
  double gyro = 0;         // |ω|, rad/s
  double cos_tilt = 1;
  double c_prev = 0;       // ga tổng chu kỳ trước (mô hình trễ motor)
};

struct FallbackOutput {
  double collective = 0;
  double r = 0;            // tỉ lệ so với hover_ref đang dùng
  double hover_ref = 0;
  bool suspect = false;    // bước 1 nghi chạm đất
  bool probing = false;    // bước 2 đang thử giảm ga
  bool touchdown = false;  // đã xác nhận chạm đất chắc chắn (chốt)
};

// r sau pha hãm theo cần (ALT_MANUAL) hoặc mù; chưa trừ lề / chặn leo.
double fallback_stick_r(FallbackMode mode, double stick, const Params& p);
// Pha hãm: r1 và thời gian; đang xuống thì không hãm (§16.2, Drone/blind_descent_sim.py).
struct Brake { double r; double seconds; };
Brake fallback_brake(double vz_at_loss, const Params& p);
// Thời điểm sớm nhất có thể chạm đất kể từ lúc mất (§20.3), với r nhỏ nhất của chế độ.
double touchdown_t_min(double h_loss, double vz_at_loss, double r_min, const Params& p);

// Nhận chạm đất (§15.3 + §18.2 + §20.2 + §20.3): nghi (cửa sổ 40) → thử giảm ga → hủy / xác nhận.
class TouchdownDetector {
 public:
  explicit TouchdownDetector(const Params& p) : p_(p) {}
  void reset();
  // e = f_up(lọc 5 Hz, đã khử bias) − g. allowed = đã qua t_min và hết pha hãm.
  // r_now: r chưa giảm. Trả về trần r của chu kỳ này (≥ r_now nếu không thử).
  double step(double e, double gyro, double dt, bool allowed, double r_now);
  bool suspect() const { return suspect_; }
  bool probing() const { return probing_; }
  bool confirmed() const { return confirmed_; }
  int aborts() const { return aborts_; }
  double tol(int n) const;

 private:
  double mean_e(int n) const;
  double mean_w(int n) const;
  static constexpr int kRing = 128;  // ≥ 100 mẫu
  const Params& p_;
  std::array<double, kRing> e_{}, w_{};
  int head_ = 0, filled_ = 0;   // filled_: số mẫu từ lần reset / hủy gần nhất
  bool suspect_ = false, probing_ = false, confirmed_ = false;
  double m_pre_ = 0, r_probe_ = 1, hold_s_ = 0;
  int aborts_ = 0;
};

class AltFallback {
 public:
  explicit AltFallback(const Params& p) : p_(p), hover_(p), td_(p) {}

  HoverRef& hover() { return hover_; }
  const HoverRef& hover() const { return hover_; }

  void enter(FallbackMode mode, const FallbackRef& ref);
  void set_mode(FallbackMode mode) { mode_ = mode; }  // ALT_MANUAL ↔ BLIND giữ nguyên mọi thứ khác
  FallbackOutput step(const FallbackInput& in);

  bool active() const { return active_; }
  void leave() { active_ = false; }
  const FallbackRef& ref() const { return ref_; }
  double t_min() const { return t_min_; }
  double hover_value() const { return hover_lpf_; }

 private:
  const Params& p_;
  HoverRef hover_;
  TouchdownDetector td_;
  FallbackMode mode_ = FallbackMode::Manual;
  FallbackRef ref_;
  bool active_ = false;
  Brake brake_{1, 0};
  bool braked_ = false;        // pha hãm đã xong (chụp trần hover_ref)
  double hover_lpf_ = 0;       // hover_ref đang dùng (LPF τ hover_ref_tau_s)
  double hover_cap_ = INFINITY;
  double settle_until_ = 0;
  double t_min_ = 0;
  double v_up_ = 0;            // tích phân lực riêng đứng thế giới (chặn leo phụ)
  double guard_since_ = -1, guard_next_ = 0;
  double r_penalty_ = 0;
};

}  // namespace drone

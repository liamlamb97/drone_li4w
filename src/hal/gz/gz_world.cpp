#include "hal/gz/gz_world.hpp"

#include <chrono>
#include <cmath>
#include <thread>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/world_control.pb.h>
#include <gz/transport/Node.hh>

namespace drone {

namespace {

double stamp_of(const gz::msgs::Header& h) {
  return static_cast<double>(h.stamp().sec()) + static_cast<double>(h.stamp().nsec()) * 1e-9;
}

// Thân FLU → FRD (và world FLU → NED-giống): (x, y, z) → (x, -y, -z).
Vec3 flu_to_frd(const gz::msgs::Vector3d& v) { return {v.x(), -v.y(), -v.z()}; }

}  // namespace

struct GzWorld::Pub {
  gz::transport::Node::Publisher motors;
};

GzWorld::GzWorld(GzOptions opt)
    : opt_(std::move(opt)), node_(std::make_unique<gz::transport::Node>()), pub_(std::make_unique<Pub>()) {
  pub_->motors = node_->Advertise<gz::msgs::Actuators>("/" + opt_.model + "/command/motor_speed");
  node_->Subscribe("/" + opt_.model + "/imu", &GzWorld::on_imu, this);
  node_->Subscribe("/model/" + opt_.model + "/odometry", &GzWorld::on_odom, this);
}

GzWorld::~GzWorld() = default;

void GzWorld::on_imu(const gz::msgs::IMU& msg) {
  ImuSample s;
  s.t = stamp_of(msg.header());
  s.gyro = flu_to_frd(msg.angular_velocity());
  s.accel = flu_to_frd(msg.linear_acceleration());
  {
    std::lock_guard<std::mutex> lk(mu_);
    latest_imu_ = s;
    have_imu_ = true;
  }
  cv_.notify_all();
}

void GzWorld::on_odom(const gz::msgs::Odometry& msg) {
  const auto& o = msg.pose().orientation();
  // Quay 180° quanh x ở cả hai phía (FLU→FRD, world FLU→NED): (w, x, y, z) → (w, x, -y, -z).
  const Quat q{o.w(), o.x(), -o.y(), -o.z()};
  std::lock_guard<std::mutex> lk(mu_);
  truth_.att = q.to_euler();
  truth_.alt = msg.pose().position().z();
  cos_tilt_ = 1 - 2 * (o.x() * o.x() + o.y() * o.y());
}

bool GzWorld::step(int n) {
  gz::msgs::WorldControl req;
  req.set_pause(true);
  req.set_multi_step(static_cast<uint32_t>(n));
  gz::msgs::Boolean rep;
  bool result = false;
  const unsigned int timeout_ms = static_cast<unsigned int>(opt_.wall_timeout_s * 1000);
  const bool ok = node_->Request("/world/" + opt_.world + "/control", req, timeout_ms, rep, result);
  return ok && result && rep.data();
}

bool GzWorld::wait_ready(double wall_timeout_s) {
  // Bước từng nhịp vật lý tới khi có mẫu IMU đầu tiên. Từ đó mỗi lần bước
  // imu_period_s sẽ ra đúng một mẫu mới (IMU 200 Hz trên lưới 5 ms).
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration<double>(wall_timeout_s);
  while (std::chrono::steady_clock::now() < deadline) {
    if (step(1)) {
      std::unique_lock<std::mutex> lk(mu_);
      if (cv_.wait_for(lk, std::chrono::milliseconds(200), [this] { return have_imu_; })) {
        sim_time_ = latest_imu_.t;
        last_sample_t_ = latest_imu_.t;
        return true;
      }
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
  }
  return false;
}

std::optional<ImuSample> GzWorld::wait_sample(double /*timeout_s*/) {
  // Bước đúng một chu kỳ IMU rồi chờ mẫu MỚI. Thời gian mô phỏng luôn tiến, kể cả
  // khi giả lập mất IMU, nên FlightLoop thấy timeout theo đồng hồ mô phỏng giống
  // như trên drone thật.
  const int n = static_cast<int>(std::lround(opt_.imu_period_s / opt_.physics_step_s));
  if (!step(n)) return std::nullopt;

  std::unique_lock<std::mutex> lk(mu_);
  const bool got = cv_.wait_for(lk, std::chrono::duration<double>(opt_.wall_timeout_s),
                                [&] { return latest_imu_.t > last_sample_t_ + 1e-6; });
  if (!got) {
    sim_time_ += opt_.imu_period_s;
    return std::nullopt;
  }
  last_sample_t_ = latest_imu_.t;
  sim_time_ = latest_imu_.t;
  if (imu_drop_) return std::nullopt;
  return latest_imu_;
}

double GzWorld::now() {
  std::lock_guard<std::mutex> lk(mu_);
  return sim_time_;
}

std::optional<RangeSample> GzWorld::poll() {
  std::lock_guard<std::mutex> lk(mu_);
  if (sim_time_ + 1e-9 < next_range_t_) return std::nullopt;
  next_range_t_ = sim_time_ + opt_.range_period_s;
  // Chưa nhận odometry (độ cao thật còn NaN) thì chưa có gì để đo.
  if (range_drop_ || !std::isfinite(truth_.alt) || cos_tilt_ <= 0.1) return std::nullopt;
  // Sàn phẳng ở z = 0: khoảng cách dọc trục z thân = độ cao / cos(nghiêng).
  const double r = truth_.alt / cos_tilt_;
  std::normal_distribution<double> noise(0.0, opt_.range_noise_m + opt_.range_noise_ratio * r);
  const double meas = r + noise(rng_);
  if (meas > opt_.range_max_m || meas < 0) return std::nullopt;
  return RangeSample{sim_time_, meas};
}

Truth GzWorld::truth() {
  std::lock_guard<std::mutex> lk(mu_);
  return truth_;
}

void GzWorld::write(const SafeCommand& cmd) {
  gz::msgs::Actuators msg;
  for (int i = 0; i < kMotors; ++i) {
    // T = k_F·ω² và t = T / T_max  ⇒  ω = ω_max·√t
    const double t = cmd.thrust()[i];
    msg.add_velocity(i == motor_fail_ ? 0.0 : opt_.omega_max * std::sqrt(t));
  }
  pub_->motors.Publish(msg);
  // Lệnh motor (topic) và lệnh bước (service) đi hai kênh khác nhau, không đảm bảo
  // thứ tự. Chờ một chút để plugin motor nhận lệnh trước nhịp bước kế tiếp.
  std::this_thread::sleep_for(std::chrono::microseconds(opt_.cmd_settle_us));
}

}  // namespace drone

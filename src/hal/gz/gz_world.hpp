#pragma once
// HAL Gazebo: IMU, motor và đồng hồ của mô hình quad_x450.
// Chạy kiểu "bước tất định": mỗi lần wait_sample() ra lệnh cho Gazebo (đang
// dừng) bước đúng một chu kỳ IMU rồi chờ mẫu IMU của thời điểm đó.
// Đổi hệ trục ở đây và CHỈ ở đây: Gazebo FLU (thân) / FLU-world → FRD / NED.

#include <condition_variable>
#include <memory>
#include <mutex>
#include <random>
#include <string>

#include "hal/interfaces.hpp"

namespace gz::transport { inline namespace v13 { class Node; } }
namespace gz::msgs { class IMU; class Odometry; }

namespace drone {

struct GzOptions {
  std::string world = "indoor";
  std::string model = "quad_x450";
  double physics_step_s = 0.001;  // phải khớp sim/models/quad_x450/params.yaml
  double imu_period_s = 0.005;    // 200 Hz
  double omega_max = 838.0;       // rad/s, khớp params.yaml
  double wall_timeout_s = 5.0;    // Gazebo không trả lời chừng này → lỗi
  int cmd_settle_us = 1000;       // chờ sau khi gửi lệnh motor, xem write()
  // ToF giả lập kiểu VL53L1X: lấy độ cao thật, thêm nhiễu. Đặt ở gốc thân drone,
  // nên đứng trên sàn đọc 0.10 m (chiều cao chân).
  double range_period_s = 0.020;  // 50 Hz
  double range_max_m = 4.0;
  double range_noise_m = 0.01;    // σ = range_noise_m + range_noise_ratio · khoảng cách
  double range_noise_ratio = 0.01;
};

class GzWorld : public ImuSource, public RangeSource, public MotorSink, public Clock {
 public:
  explicit GzWorld(GzOptions opt);
  ~GzWorld() override;

  // Chờ server Gazebo sẵn sàng (đã nạp world, nhận lệnh bước). false nếu quá hạn.
  bool wait_ready(double wall_timeout_s);

  std::optional<ImuSample> wait_sample(double timeout_s) override;
  std::optional<RangeSample> poll() override;
  void write(const SafeCommand& cmd) override;
  EscSummary status() override { return EscSummary::healthy(); }  // ESC mô phỏng luôn khỏe
  double now() override;

  Truth truth();
  // Giả lập lỗi cho test (ngoài bộ điều khiển):
  void set_imu_drop(bool drop) { imu_drop_ = drop; }        // IMU im lặng
  void set_motor_fail(int index) { motor_fail_ = index; }   // một motor chết (-1 = không)
  void set_range_drop(bool drop) { range_drop_ = drop; }    // ToF không trả số

 private:
  bool step(int n);
  void on_imu(const gz::msgs::IMU& msg);
  void on_odom(const gz::msgs::Odometry& msg);

  GzOptions opt_;
  std::unique_ptr<gz::transport::Node> node_;
  struct Pub;
  std::unique_ptr<Pub> pub_;

  std::mutex mu_;
  std::condition_variable cv_;
  bool have_imu_ = false;
  ImuSample latest_imu_;  // đã đổi sang FRD
  Truth truth_;
  double cos_tilt_ = 1;   // của tư thế thật, cho ToF giả lập
  double next_range_t_ = 0;
  std::mt19937 rng_{1};   // hạt giống cố định: chạy lại ra cùng nhiễu
  double sim_time_ = 0;   // thời gian mô phỏng đã bước tới
  double last_sample_t_ = -1;  // tem của mẫu IMU đã trả về gần nhất

  bool imu_drop_ = false;
  int motor_fail_ = -1;
  bool range_drop_ = false;
};

}  // namespace drone

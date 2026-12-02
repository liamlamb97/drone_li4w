#pragma once
// RangeSource thật: ToF VL53L8CX (X-NUCLEO-53L8A1) nhìn xuống, I2C-1, 4×4 vùng.
// Một thread riêng đọc cảm biến (đọc I2C mất vài chục ms, không được chặn vòng 200 Hz); poll() chỉ lấy mẫu mới.
// Driver ULD của ST nằm ngoài repo; lớp này chỉ build khi bật DRONE_WITH_VL53L8CX.
//
// Nối dây: SDA GPIO2, SCL GPIO3, PWR_EN GPIO17, LPn GPIO27 (gpiochip0), 5 V, GND.
// Lỗi I2C liên tiếp hoặc cảm biến im lặng → khởi tạo lại sau 1 s; trong lúc đó không có mẫu
// (AltitudeEstimator tự coi là mất độ cao sau range_timeout_s).

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "hal/interfaces.hpp"
#include "hal/linux/tof_zones.hpp"

namespace drone {

class Vl53l8cxRange : public RangeSource {
 public:
  struct Options {
    std::string i2c_dev = "/dev/i2c-1";
    std::string gpiochip = "/dev/gpiochip0";
    unsigned gpio_pwr_en = 17;
    unsigned gpio_lpn = 27;
    int hz = 30;  // 4×4 tối đa 60 Hz
    tof::ZoneRule rule;
  };
  struct Stats {
    long frames = 0;       // khung đọc được
    long samples = 0;      // khung cho ra số đo
    long no_range = 0;     // khung không đủ vùng hợp lệ
    long i2c_errors = 0;
    long inits = 0;        // số lần nạp firmware (1 = bình thường)
    double init_s = 0;     // thời gian nạp lần gần nhất
  };

  Vl53l8cxRange(const Options& opt, Clock& clock);  // khởi động thread; nạp firmware chạy trong thread
  ~Vl53l8cxRange() override;
  Vl53l8cxRange(const Vl53l8cxRange&) = delete;
  Vl53l8cxRange& operator=(const Vl53l8cxRange&) = delete;

  std::optional<RangeSample> poll() override;  // không chặn
  bool running() const { return running_.load(); }  // đã nạp firmware và đang đo
  Stats stats() const;
  std::string last_error() const;

 private:
  struct Impl;
  void loop();

  Options opt_;
  Clock& clock_;
  std::unique_ptr<Impl> impl_;
  std::thread thread_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> running_{false};
  mutable std::mutex mu_;
  std::optional<RangeSample> latest_;  // mẫu chưa lấy
  Stats stats_;
  std::string last_error_;
};

}  // namespace drone

#pragma once
// ImuSource cho BNO055 qua UART, chế độ AMG (đọc thô, tự lọc bằng Mahony).
// wait_sample: ngủ tới mốc chu kỳ kế tiếp (clock_nanosleep tuyệt đối) rồi đọc
// 18 byte (~3 ms ở 115200). Lỗi đọc: thử tối đa 3 lần, không được thì trả nullopt.

#include <array>
#include <cstdint>
#include <string>

#include "hal/interfaces.hpp"
#include "hal/linux/bno055_protocol.hpp"
#include "hal/linux/serial_port.hpp"

namespace drone {

class Bno055Imu : public ImuSource {
 public:
  // Mở cổng và cấu hình chip. Ném std::runtime_error nếu không thấy chip.
  Bno055Imu(const std::string& port, const bno055::AxisMap& map, double period_s);

  std::optional<ImuSample> wait_sample(double timeout_s) override;

  // Số đo của lần wait_sample gần nhất, để đo jitter.
  double last_wake_late_s() const { return wake_late_s_; }  // thức dậy trễ so với mốc
  double last_read_s() const { return read_s_; }            // thời gian giao dịch UART
  uint64_t retries() const { return retries_; }
  uint64_t failures() const { return failures_; }
  uint8_t last_error() const { return last_error_; }        // mã lỗi EE xx gần nhất
  // Lý do các lần đọc hỏng: timeouts = không có trả lời đủ; error_counts[c] = số lần nhận EE c.
  uint64_t timeouts() const { return timeouts_; }
  const std::array<uint64_t, 256>& error_counts() const { return error_counts_; }

 private:
  bool read_regs(uint8_t reg, uint8_t* out, uint8_t len);
  bool write_reg(uint8_t reg, uint8_t value);
  void configure();

  SerialPort port_;
  bno055::AxisMap map_;
  double period_s_;
  double next_tick_ = 0;
  double wake_late_s_ = 0;
  double read_s_ = 0;
  uint64_t retries_ = 0;
  uint64_t failures_ = 0;
  uint8_t last_error_ = 0;
  uint64_t timeouts_ = 0;
  std::array<uint64_t, 256> error_counts_{};
};

}  // namespace drone

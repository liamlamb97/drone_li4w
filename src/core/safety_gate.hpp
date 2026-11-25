#pragma once
// Cổng an toàn: nơi DUY NHẤT tạo được SafeCommand. MotorSink::write chỉ nhận
// SafeCommand, nên mọi đường ra motor buộc phải đi qua đây (kiểm lúc biên dịch).

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

class SafeCommand {
 public:
  const MotorThrust& thrust() const { return thrust_; }

 private:
  explicit SafeCommand(const MotorThrust& t) : thrust_(t) {}
  MotorThrust thrust_;
  friend class SafetyGate;
};

class SafetyGate {
 public:
  explicit SafetyGate(const Params& p) : p_(p) {}

  // DISARMED / FAULT: 0. ARMED: không tải. FLYING / LANDING: kẹp [0, 1];
  // có giá trị không hữu hạn thì cả 4 motor = 0.
  SafeCommand apply(FlightState state, const MotorThrust& requested);

  // Lệnh 0 cho cả 4 motor, dùng khi thoát chương trình.
  static SafeCommand all_off() { return SafeCommand(MotorThrust{}); }

  int non_finite_count() const { return non_finite_count_; }

 private:
  const Params& p_;
  int non_finite_count_ = 0;
};

}  // namespace drone

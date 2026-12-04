#pragma once
// Cổng an toàn: nơi DUY NHẤT tạo được SafeCommand. MotorSink::write chỉ nhận
// SafeCommand, nên mọi đường ra motor buộc phải đi qua đây (kiểm lúc biên dịch).

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

class SafeCommand {
 public:
  const MotorThrust& thrust() const { return thrust_; }
  const MotorRpm& rpm() const { return rpm_; }
  // true khi motor được phép quay (Starting, Armed, Flying, Landing, AltManual, BlindLanding)
  // và lệnh không có giá trị không hữu hạn.
  bool armed() const { return armed_; }
  // Lệnh yêu cầu có giá trị không hữu hạn: cả 4 motor bị đặt 0 (FSM đưa vào FAULT).
  bool non_finite() const { return non_finite_; }

 private:
  SafeCommand(const MotorThrust& t, const MotorRpm& r, bool armed, bool non_finite)
      : thrust_(t), rpm_(r), armed_(armed), non_finite_(non_finite) {}
  MotorThrust thrust_;
  MotorRpm rpm_;
  bool armed_;
  bool non_finite_;
  friend class SafetyGate;
};

class SafetyGate {
 public:
  explicit SafetyGate(const Params& p) : p_(p) {}

  // DISARMED / FAULT: 0. STARTING / ARMED: không tải (idle_thrust). Các trạng thái bay:
  // kẹp [0, 1]; có giá trị không hữu hạn thì cả 4 motor = 0.
  SafeCommand apply(FlightState state, const MotorThrust& requested);

  // Lệnh 0 cho cả 4 motor, DISARMED, dùng khi thoát chương trình.
  static SafeCommand all_off() { return SafeCommand(MotorThrust{}, MotorRpm{}, false, false); }

  int non_finite_count() const { return non_finite_count_; }

 private:
  SafeCommand make(const MotorThrust& t, FlightState state) const;

  const Params& p_;
  int non_finite_count_ = 0;
};

}  // namespace drone

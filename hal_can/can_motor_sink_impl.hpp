#pragma once
// Cài đặt MotorSink qua CAN. Chỉ nhận SafeCommand nên mọi lệnh ESC buộc phải đi qua SafetyGate.
// Header này ở hal_can/ (ngoài include path của drone_pi): main_pi chỉ dùng make_can_motor_sink().

#include <array>
#include <memory>

#include "core/params.hpp"
#include "hal/interfaces.hpp"
#include "hal_can/can_bus.hpp"
#include "hal_can/esc_monitor.hpp"

namespace drone {

class CanMotorSink : public MotorSink {
 public:
  CanMotorSink(std::unique_ptr<CanBus> bus, const Params& p, Clock& clock);
  ~CanMotorSink() override;  // gọi shutdown() nếu chưa

  // Mỗi chu kỳ (thứ tự D6): armed → ArmingStatus ARMED rồi RawCommand; không armed → RawCommand 0 rồi
  // ArmingStatus DISARMED; NodeStatus 1 Hz; rồi đọc ≤ can_rx_max_per_cycle khung đang chờ vào EscMonitor.
  void write(const SafeCommand& cmd) override;
  EscSummary status() override;
  EscDetails detail() const override;

  // esc_shutdown_s giây gửi lệnh 0 + DISARMED ở esc_shutdown_hz (qua write(SafetyGate::all_off())). Chặn.
  void shutdown() override;  // idempotent

 private:
  bool send_arming(uint8_t status);
  void send_raw(const std::array<int16_t, 4>& cmd);
  void send_node_status(double t);

  std::unique_ptr<CanBus> bus_;
  const Params& p_;
  Clock& clock_;
  EscMonitor monitor_;
  dronecan::Reassembler reasm_{dronecan::known_signature};
  uint8_t node_;
  uint8_t tid_arming_ = 0, tid_raw_ = 0, tid_node_ = 0;
  double t_node_ = -1e18, t_start_;
  bool shut_down_ = false;
  int send_failures_ = 0;
};

// Chỉ cho test: bus tiêm vào (FakeEscBus).
std::unique_ptr<CanMotorSink> make_can_motor_sink_for_test(std::unique_ptr<CanBus> bus, const Params& p, Clock& clock);

}  // namespace drone

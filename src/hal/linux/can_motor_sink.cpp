#include "hal/linux/can_motor_sink.hpp"

#include <algorithm>
#include <chrono>
#include <thread>

#include "core/motor_rpm.hpp"
#include "core/safety_gate.hpp"
#include "hal_can/can_motor_sink_impl.hpp"
#include "hal_can/socketcan.hpp"

namespace drone {

CanMotorSink::CanMotorSink(std::unique_ptr<CanBus> bus, const Params& p, Clock& clock)
    : bus_(std::move(bus)),
      p_(p),
      clock_(clock),
      monitor_(p),
      node_(static_cast<uint8_t>(p.local_node)),
      t_start_(clock.now()) {}

CanMotorSink::~CanMotorSink() { shutdown(); }

bool CanMotorSink::send_arming(uint8_t status) {
  const bool ok = bus_->send(dronecan::arming_status_frame(status, node_, tid_arming_++ & 31));
  if (!ok) ++send_failures_;
  return ok;
}

void CanMotorSink::send_raw(const std::array<int16_t, 4>& cmd) {
  if (!bus_->send(dronecan::raw_command_frame(cmd, node_, tid_raw_++ & 31))) ++send_failures_;
}

void CanMotorSink::send_node_status(double t) {
  dronecan::NodeStatus ns;
  ns.uptime_s = static_cast<uint32_t>(std::max(0.0, t - t_start_));
  dronecan::Transfer tr;
  tr.dtid = dronecan::kNodeStatus.dtid;
  tr.src = node_;
  tr.transfer_id = tid_node_++ & 31;
  tr.payload = dronecan::encode_node_status(ns);
  for (const auto& f : dronecan::encode(tr, dronecan::kNodeStatus.signature))
    if (!bus_->send(f)) ++send_failures_;
}

void CanMotorSink::write(const SafeCommand& c) {
  const double t = clock_.now();
  std::array<int16_t, 4> cmd{};
  if (c.armed())
    for (std::size_t i = 0; i < cmd.size(); ++i) cmd[i] = static_cast<int16_t>(dronecan::rpm_to_raw_cmd(c.rpm()[i]));

  bool armed = c.armed();
  if (armed && send_arming(dronecan::kArmingFullyArmed)) {
    send_raw(cmd);
  } else if (armed) {  // ARMED không gửi được: chu kỳ này ga 0 (D6, F5)
    armed = false;
    cmd = {};
    send_raw(cmd);
  } else {
    send_raw(cmd);
    send_arming(dronecan::kArmingDisarmed);
  }
  monitor_.on_command({cmd[0], cmd[1], cmd[2], cmd[3]}, armed, t);

  if (t - t_node_ >= 1.0) {
    t_node_ = t;
    send_node_status(t);
  }
  for (int k = 0; k < p_.can_rx_max_per_cycle; ++k) {
    const auto f = bus_->recv_nonblocking();
    if (!f) break;
    if (const auto tr = reasm_.push(*f)) monitor_.on_transfer(*tr, t);
  }
}

EscSummary CanMotorSink::status() { return monitor_.summary(clock_.now()); }

EscDetails CanMotorSink::detail() const { return monitor_.details(clock_.now()); }

void CanMotorSink::shutdown() {
  if (shut_down_) return;
  shut_down_ = true;
  const int n = std::max(1, static_cast<int>(std::lround(p_.esc_shutdown_s * p_.esc_shutdown_hz)));
  const auto period = std::chrono::duration<double>(1.0 / p_.esc_shutdown_hz);
  auto next = std::chrono::steady_clock::now();
  for (int i = 0; i < n; ++i) {
    write(SafetyGate::all_off());
    next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
    if (i + 1 < n) std::this_thread::sleep_until(next);
  }
}

std::unique_ptr<CanMotorSink> make_can_motor_sink_for_test(std::unique_ptr<CanBus> bus, const Params& p, Clock& clock) {
  return std::make_unique<CanMotorSink>(std::move(bus), p, clock);
}

std::unique_ptr<MotorSink> make_can_motor_sink(const std::string& iface, const Params& p, Clock& clock) {
  return std::make_unique<CanMotorSink>(std::make_unique<SocketCan>(iface), p, clock);
}

}  // namespace drone

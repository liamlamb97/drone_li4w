#pragma once
// Gom NodeStatus, esc.Status và lệnh đã gửi của 4 ESC thành EscSummary cho FSM. Thuần: không I/O,
// thời gian do người gọi đưa vào.
//
// esc_index i (0..3) = motor M(i+1) của mixer; node mong đợi là p.esc_nodes[i] (69/66/67/68).
//   ready    : cả 4 có esc.Status trong esc_status_timeout_s, NodeStatus trong esc_nodestatus_timeout_s,
//              node khớp bảng, không esc_index trùng, không node 65, mã lỗi 0 (sau esc_err_grace_s kể từ lệnh đầu).
//   spinning : mọi motor được lệnh quay; sau esc_spin_settle_s, rpm trong ±esc_spin_band của rpm lệnh và
//              |ga % − dự kiến| ≤ esc_pct_tol liên tục esc_spin_stable_s.
//   stalled  : motor đã quay (rpm > 0 từ lúc được lệnh quay) mà nay rpm = 0 quá esc_stall_s.
//   battery_v: phần nguyên (sàn) của điện áp thấp nhất các ESC có mặt.

#include <array>
#include <cstdint>

#include "core/params.hpp"
#include "core/types.hpp"
#include "hal_can/dronecan_protocol.hpp"

namespace drone {

class EscMonitor {
 public:
  explicit EscMonitor(const Params& p) : p_(p) {}

  void on_transfer(const dronecan::Transfer& tr, double t);  // NodeStatus, esc.Status; kiểu khác bỏ qua
  // cmd: lệnh RawCommand (cmd thô) đã gửi cho esc_index 0..3; armed=false thì mọi cmd coi là 0.
  void on_command(const std::array<int, 4>& cmd, bool armed, double t);
  EscSummary summary(double t) const;
  EscDetails details(double t) const;

 private:
  static constexpr double kNever = -1e18;
  struct Slot {  // một esc_index, từ node mong đợi
    double t_status = kNever;
    dronecan::EscStatus st;
    int cmd = 0;
    double spin_since = kNever;      // lệnh quay liên tục từ lúc này
    double stable_since = kNever;    // trong dải liên tục từ lúc này
    double zero_rpm_since = kNever;  // rpm = 0 liên tục từ lúc này, sau khi đã quay
    bool had_rpm = false;
    bool rpm_ok = false, pct_ok = false;
    double t_any = kNever;           // esc.Status bất kỳ node nào mang esc_index này
    uint8_t any_src = 0;
  };
  struct Mismatch {  // gần nhất
    double t = kNever;
    uint8_t node = 0, index = 0;
  };

  void on_esc_status(const dronecan::Transfer& tr, double t);
  bool present(int i, double t) const;

  const Params& p_;
  std::array<Slot, 4> slot_{};
  Mismatch wrong_, dup_;
  double t_node65_ = kNever;
  double t_first_cmd_ = kNever;
  std::array<double, 128> t_nodestatus_ = [] {
    std::array<double, 128> a{};
    a.fill(kNever);
    return a;
  }();
};

}  // namespace drone

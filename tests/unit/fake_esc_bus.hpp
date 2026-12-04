#pragma once
// 4 ESC giả theo hành vi đã đo (Drone/architecture-flight.md F11), dùng thay bus thật trong test.
// Thuần: không I/O, thời gian lấy từ StepClock do test đặt tay.
//   - ESC mất RawCommand 0.1 s hoặc ArmingStatus 0.5 s: dừng (lệnh hiệu lực = 0).
//   - Nhận ga > 0 khi chưa FULLY_ARMED: dừng cứng 0.8 s.
//   - rpm hội tụ vòng kín (hằng số thời gian 0.25 s); ga % = expected_power_pct(lệnh hiệu lực).
//   - esc.Status mỗi 10 ms, NodeStatus mỗi 1 s; mã lỗi 7 từ lúc bật tới 0.2 s sau RawCommand đầu tiên.
#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <vector>

#include "hal/interfaces.hpp"
#include "hal_can/can_bus.hpp"
#include "hal_can/dronecan_protocol.hpp"

namespace drone::testing {

struct StepClock : Clock {
  double t = 0;
  double now() override { return t; }
};

// Số half-precision (IEEE 754) cho điện áp / dòng / nhiệt: chỉ cần số dương hữu hạn.
inline uint16_t float_to_half(float v) {
  if (v == 0) return 0;
  int e = 0;
  const float m = std::frexp(std::fabs(v), &e);  // m trong [0.5, 1)
  const int he = e - 1 + 15;
  const int man = static_cast<int>(std::lround((m * 2 - 1) * 1024));
  return static_cast<uint16_t>(((v < 0) ? 0x8000 : 0) | (he << 10) | man);
}

inline std::vector<uint8_t> esc_status_payload(const dronecan::EscStatus& s) {
  dronecan::BitWriter w;
  w.put(s.error_count, 32);
  w.put(float_to_half(s.voltage), 16);
  w.put(float_to_half(s.current), 16);
  w.put(float_to_half(s.temperature), 16);
  w.put(static_cast<uint64_t>(static_cast<int64_t>(s.rpm)) & 0x3FFFF, 18);
  w.put(s.power_rating_pct, 7);
  w.put(s.esc_index, 5);
  return w.bytes();
}

inline dronecan::Transfer esc_status_transfer(uint8_t src, const dronecan::EscStatus& s) {
  dronecan::Transfer t;
  t.dtid = dronecan::kEscStatus.dtid;
  t.src = src;
  t.payload = esc_status_payload(s);
  return t;
}

inline dronecan::Transfer node_status_transfer(uint8_t src) {
  dronecan::Transfer t;
  t.dtid = dronecan::kNodeStatus.dtid;
  t.src = src;
  t.payload = dronecan::encode_node_status({});
  return t;
}

class FakeEscBus : public CanBus {
 public:
  struct Sent {
    double t;
    dronecan::CanFrame frame;
  };
  struct Esc {  // một ESC vật lý
    uint8_t node = 0;
    uint8_t index = 0;
    bool present = true;       // false = rút khỏi bus
    bool stalled = false;      // kẹt: rpm luôn 0
    double volts = 12.4;
    int pct_offset = 0;        // hiểu sai lệnh: ga % báo lệch
    uint32_t forced_error = 0; // mã lỗi cố định (0 = theo mô hình)
    // trạng thái
    int cmd = 0;               // RawCommand gần nhất cho esc_index này
    int effective_cmd = 0;     // lệnh ESC đang thực thi
    double rpm = 0;
    double t_cmd = -1e9, t_arm = -1e9, stop_until = -1e9, t_first_cmd = -1e9;
    uint8_t arming = 0;
    double next_status = 0, next_node = 0;
    uint8_t tid_status = 0, tid_node = 0;
  };

  explicit FakeEscBus(StepClock& clk) : clk_(clk), log_(std::make_shared<std::vector<Sent>>()) {
    const uint8_t nodes[4] = {69, 66, 67, 68};
    for (int i = 0; i < 4; ++i) {
      esc_[i].node = nodes[i];
      esc_[i].index = static_cast<uint8_t>(i);
    }
  }

  bool send(const dronecan::CanFrame& f) override {
    sync();
    const bool message = !(f.id & 0x80);
    const uint16_t dtid = static_cast<uint16_t>((f.id >> 8) & 0xFFFF);
    if (fail_armed_send_ && message && dtid == dronecan::kArmingStatusDtid && f.len >= 2 &&
        f.data[0] == dronecan::kArmingFullyArmed)
      return false;
    log_->push_back({clk_.t, f});
    if (!message || f.len < 2) return true;
    const std::vector<uint8_t> payload(f.data.begin(), f.data.begin() + (f.len - 1));
    if (dtid == dronecan::kArmingStatusDtid) {
      for (Esc& e : esc_) {
        e.arming = payload[0];
        e.t_arm = clk_.t;
      }
    } else if (dtid == dronecan::kEscRawCommandDtid) {
      dronecan::BitReader r(payload);
      int raw[4];
      for (int& v : raw) v = static_cast<int>(r.get_signed(14));
      for (Esc& e : esc_) {
        if (!e.present) continue;
        const int c = std::max(0, raw[e.index & 3]);
        const bool armed = e.arming == dronecan::kArmingFullyArmed && clk_.t - e.t_arm <= 0.5;
        if (c > 0 && !armed) e.stop_until = clk_.t + 0.8;  // dừng cứng
        e.cmd = c;
        e.t_cmd = clk_.t;
        if (e.t_first_cmd < -1e8) e.t_first_cmd = clk_.t;
      }
    }
    return true;
  }

  std::optional<dronecan::CanFrame> recv_nonblocking() override {
    sync();
    if (rx_.empty()) return std::nullopt;
    const auto f = rx_.front();
    rx_.pop_front();
    return f;
  }

  // Đưa mô hình ESC tới thời điểm hiện tại của đồng hồ (bước 1 ms).
  void sync() {
    while (t_ + 0.001 <= clk_.t + 1e-9) {
      t_ += 0.001;
      for (Esc& e : esc_) step(e);
    }
  }

  Esc& esc(int i) { return esc_[static_cast<std::size_t>(i)]; }
  const std::vector<Sent>& sent() const { return *log_; }
  std::shared_ptr<std::vector<Sent>> sent_log() const { return log_; }
  void fail_armed_send(bool on) { fail_armed_send_ = on; }

 private:
  void step(Esc& e) {
    const bool fresh_cmd = t_ - e.t_cmd <= 0.1;
    const bool armed = e.arming == dronecan::kArmingFullyArmed && t_ - e.t_arm <= 0.5;
    e.effective_cmd = (e.present && fresh_cmd && armed && t_ >= e.stop_until) ? e.cmd : 0;
    const double target = dronecan::raw_cmd_to_rpm(e.effective_cmd);
    e.rpm += (target - e.rpm) * 0.001 / (target > e.rpm ? 0.25 : 0.1);
    if (target == 0 && e.rpm < 30) e.rpm = 0;
    if (e.stalled) e.rpm = 0;
    if (!e.present) return;
    if (t_ + 1e-9 >= e.next_status) {
      e.next_status += 0.01;
      dronecan::EscStatus s;
      const bool boot_err = e.t_first_cmd < -1e8 || t_ < e.t_first_cmd + 0.2;
      s.error_count = e.forced_error ? e.forced_error : (boot_err ? 7 : 0);
      s.voltage = static_cast<float>(e.volts);
      s.current = 0.5f;
      s.temperature = 300.0f;
      s.rpm = static_cast<int32_t>(std::lround(e.rpm));
      s.power_rating_pct = static_cast<uint8_t>(std::clamp(dronecan::expected_power_pct(e.effective_cmd) + e.pct_offset, 0, 100));
      s.esc_index = e.index;
      emit(esc_status_transfer(e.node, s), dronecan::kEscStatus.signature, e.tid_status);
    }
    if (t_ + 1e-9 >= e.next_node) {
      e.next_node += 1.0;
      emit(node_status_transfer(e.node), dronecan::kNodeStatus.signature, e.tid_node);
    }
  }

  void emit(dronecan::Transfer tr, uint64_t signature, uint8_t& tid) {
    tr.transfer_id = tid++ & 31;
    for (const auto& f : dronecan::encode(tr, signature)) rx_.push_back(f);
    while (rx_.size() > 4096) rx_.pop_front();
  }

  StepClock& clk_;
  double t_ = 0;
  Esc esc_[4];
  std::deque<dronecan::CanFrame> rx_;
  std::shared_ptr<std::vector<Sent>> log_;
  bool fail_armed_send_ = false;
};

}  // namespace drone::testing

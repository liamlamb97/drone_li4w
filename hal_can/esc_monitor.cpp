#include "hal_can/esc_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace drone {

namespace {
constexpr uint8_t kUnconfiguredNode = 65;  // ESC chưa đặt node ID

template <typename... A>
void put_why(EscSummary& s, const char* fmt, A... a) {
  // NOLINTNEXTLINE: định dạng là hằng ở mọi chỗ gọi
  std::snprintf(s.why.data(), s.why.size(), fmt, a...);
}
}  // namespace

bool EscMonitor::present(int i, double t) const {
  return t - slot_[static_cast<std::size_t>(i)].t_status <= p_.esc_status_timeout_s;
}

void EscMonitor::on_transfer(const dronecan::Transfer& tr, double t) {
  if (tr.kind != dronecan::Kind::Message) return;
  if (tr.src == kUnconfiguredNode) t_node65_ = t;
  if (tr.dtid == dronecan::kNodeStatus.dtid) {
    if (tr.src < t_nodestatus_.size()) t_nodestatus_[tr.src] = t;
  } else if (tr.dtid == dronecan::kEscStatus.dtid) {
    on_esc_status(tr, t);
  }
}

void EscMonitor::on_esc_status(const dronecan::Transfer& tr, double t) {
  const auto st = dronecan::decode_esc_status(tr.payload);
  if (!st) return;
  if (st->esc_index > 3 || tr.src != p_.esc_nodes[st->esc_index]) {
    wrong_ = {t, tr.src, st->esc_index};
    if (st->esc_index > 3) return;
  }
  Slot& s = slot_[st->esc_index];
  if (s.any_src != tr.src && t - s.t_any <= p_.esc_status_timeout_s) dup_ = {t, tr.src, st->esc_index};
  s.t_any = t;
  s.any_src = tr.src;
  if (tr.src != p_.esc_nodes[st->esc_index]) return;

  s.t_status = t;
  s.st = *st;
  if (s.cmd <= 0 || s.spin_since == kNever) return;
  const double target = dronecan::raw_cmd_to_rpm(s.cmd);
  s.rpm_ok = std::abs(st->rpm - target) <= p_.esc_spin_band * target;
  s.pct_ok = std::abs(st->power_rating_pct - dronecan::expected_power_pct(s.cmd)) <= p_.esc_pct_tol;
  if (t - s.spin_since >= p_.esc_spin_settle_s && s.rpm_ok && s.pct_ok) {
    if (s.stable_since == kNever) s.stable_since = t;
  } else {
    s.stable_since = kNever;
  }
  if (st->rpm > 0) {
    s.had_rpm = true;
    s.zero_rpm_since = kNever;
  } else if (s.had_rpm && s.zero_rpm_since == kNever) {
    s.zero_rpm_since = t;
  }
}

void EscMonitor::on_command(const std::array<int, 4>& cmd, bool armed, double t) {
  if (t_first_cmd_ == kNever) t_first_cmd_ = t;
  for (std::size_t i = 0; i < 4; ++i) {
    Slot& s = slot_[i];
    s.cmd = armed ? std::max(cmd[i], 0) : 0;
    if (s.cmd > 0) {
      if (s.spin_since == kNever) s.spin_since = t;
    } else {
      s.spin_since = s.stable_since = s.zero_rpm_since = kNever;
      s.had_rpm = false;
    }
  }
}

EscSummary EscMonitor::summary(double t) const {
  const auto node_of = [this](int i) { return p_.esc_nodes[static_cast<std::size_t>(i)]; };
  EscSummary out;
  out.why.fill('\0');
  const bool grace_over = t_first_cmd_ != kNever && t - t_first_cmd_ >= p_.esc_err_grace_s;
  const bool node65 = t - t_node65_ <= p_.esc_nodestatus_timeout_s;
  const bool dup = t - dup_.t <= p_.esc_status_timeout_s;
  const bool wrong = t - wrong_.t <= p_.esc_status_timeout_s;

  bool all_present = true, all_node = true, no_error = true;
  bool all_spin_cmd = true, all_stable = true, any_stall = false;
  double vmin = 1e9;
  int first_missing = -1, first_node_missing = -1, first_err = -1, first_stall = -1;
  for (int i = 0; i < 4; ++i) {
    const Slot& s = slot_[static_cast<std::size_t>(i)];
    const bool here = present(i, t);
    if (!here && first_missing < 0) first_missing = i;
    all_present = all_present && here;
    const uint8_t node = static_cast<uint8_t>(p_.esc_nodes[static_cast<std::size_t>(i)]);
    const bool node_ok = node < t_nodestatus_.size() && t - t_nodestatus_[node] <= p_.esc_nodestatus_timeout_s;
    if (!node_ok && first_node_missing < 0) first_node_missing = i;
    all_node = all_node && node_ok;
    if (here) {
      vmin = std::min(vmin, static_cast<double>(s.st.voltage));
      if (grace_over && s.st.error_count != 0) {
        no_error = false;
        if (first_err < 0) first_err = i;
      }
    }
    all_spin_cmd = all_spin_cmd && s.cmd > 0;
    all_stable = all_stable && here && s.stable_since != kNever && t - s.stable_since >= p_.esc_spin_stable_s;
    if (s.cmd > 0 && s.had_rpm && s.zero_rpm_since != kNever && t - s.zero_rpm_since >= p_.esc_stall_s) {
      any_stall = true;
      if (first_stall < 0) first_stall = i;
    }
  }

  out.ready = all_present && all_node && no_error && !node65 && !dup && !wrong;
  out.spinning = all_spin_cmd && all_stable;
  out.stalled = any_stall;
  if (vmin < 1e8) out.battery_v = std::floor(vmin);

  if (node65) {
    put_why(out, "%s", "node 65 có mặt (ESC chưa đặt node)");
  } else if (dup) {
    put_why(out, "esc_index %d trùng (node %d)", dup_.index, dup_.node);
  } else if (wrong) {
    put_why(out, "node %d báo esc_index %d", wrong_.node, wrong_.index);
  } else if (first_missing >= 0) {
    put_why(out, "M%d (node %d) mất esc.Status", first_missing + 1, node_of(first_missing));
  } else if (first_node_missing >= 0) {
    put_why(out, "M%d (node %d) mất NodeStatus", first_node_missing + 1, node_of(first_node_missing));
  } else if (first_err >= 0) {
    put_why(out, "M%d (node %d) mã lỗi %u", first_err + 1, node_of(first_err), static_cast<unsigned>(slot_[static_cast<std::size_t>(first_err)].st.error_count));
  } else if (first_stall >= 0) {
    put_why(out, "M%d (node %d) kẹt (rpm 0)", first_stall + 1, node_of(first_stall));
  } else if (all_spin_cmd && !out.spinning) {
    for (int i = 0; i < 4; ++i) {
      const Slot& s = slot_[static_cast<std::size_t>(i)];
      if (s.spin_since == kNever || t - s.spin_since < p_.esc_spin_settle_s) continue;
      if (!s.pct_ok) { put_why(out, "M%d (node %d) ga %% lệch lệnh", i + 1, node_of(i)); break; }
      if (!s.rpm_ok) { put_why(out, "M%d (node %d) rpm lệch lệnh", i + 1, node_of(i)); break; }
    }
    // Mẫu cuối trong dải nhưng chưa giữ được esc_spin_stable_s (dao động ra/vào dải): vẫn nêu tên.
    for (int i = 0; i < 4 && out.why[0] == '\0'; ++i) {
      const Slot& s = slot_[static_cast<std::size_t>(i)];
      if (s.spin_since == kNever || t - s.spin_since < p_.esc_spin_settle_s) continue;
      if (s.stable_since == kNever || t - s.stable_since < p_.esc_spin_stable_s)
        put_why(out, "M%d (node %d) rpm/ga dao động", i + 1, node_of(i));
    }
  }
  return out;
}

EscDetails EscMonitor::details(double t) const {
  EscDetails d{};
  for (std::size_t i = 0; i < 4; ++i) {
    const Slot& s = slot_[i];
    d[i].cmd = s.cmd;
    if (s.t_status == kNever) continue;
    d[i].rpm = s.st.rpm;
    d[i].pct = s.st.power_rating_pct;
    d[i].v = s.st.voltage;
    d[i].err = s.st.error_count;
    d[i].age_s = t - s.t_status;
  }
  return d;
}

}  // namespace drone

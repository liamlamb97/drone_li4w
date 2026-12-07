#include <gtest/gtest.h>

#include <cstring>
#include <set>
#include <string>

#include "fake_esc_bus.hpp"
#include "core/flight_state_machine.hpp"
#include "hal_can/esc_monitor.hpp"

using namespace drone;
using namespace drone::testing;

namespace {

bool contains(const EscSummary& s, const char* what) { return std::strstr(s.why.data(), what) != nullptr; }

// Bốn ESC giả gửi esc.Status mỗi 10 ms và NodeStatus mỗi 1 s tới EscMonitor, lệnh gửi cùng nhịp.
class MonitorBase : public ::testing::Test {
 protected:
  Params p;
  EscMonitor mon{p};
  double t = 0;
  int step = 0;
  std::array<int, 4> cmd{0, 0, 0, 0};
  bool armed = false;
  // chỉnh được từng ESC
  struct Unit {
    bool send_status = true, send_node = true;
    uint8_t node, index;
    double rpm_ratio = 1;  // rpm báo / rpm lệnh
    int pct_offset = 0;
    uint32_t err = 0;
    double rpm_override = -1;
    double volts = 12.4;
  } u[4];
  std::set<uint8_t> extra_nodes;                    // node lạ gửi NodeStatus
  std::vector<std::pair<uint8_t, uint8_t>> extra_status;  // (node, esc_index) lạ gửi esc.Status

  void SetUp() override {
    for (int i = 0; i < 4; ++i) {
      u[i].node = static_cast<uint8_t>(p.esc_nodes[static_cast<std::size_t>(i)]);
      u[i].index = static_cast<uint8_t>(i);
    }
  }

  void spin_all(int c) {
    cmd.fill(c);
    armed = true;
  }

  void run(double seconds) {
    const double end = t + seconds;
    while (t < end - 1e-9) {
      t += 0.01;
      ++step;
      const bool node_tick = step % 100 == 1;  // NodeStatus 1 Hz
      mon.on_command(cmd, armed, t);
      for (int i = 0; i < 4; ++i) {
        const std::size_t k = static_cast<std::size_t>(i);
        if (u[k].send_status) {
          dronecan::EscStatus s;
          s.error_count = u[k].err;
          s.voltage = static_cast<float>(u[k].volts);
          const double target = dronecan::raw_cmd_to_rpm(cmd[k]);
          s.rpm = static_cast<int32_t>(u[k].rpm_override >= 0 ? u[k].rpm_override : target * u[k].rpm_ratio);
          s.power_rating_pct = static_cast<uint8_t>(dronecan::expected_power_pct(cmd[k]) + u[k].pct_offset);
          s.esc_index = u[k].index;
          mon.on_transfer(esc_status_transfer(u[k].node, s), t);
        }
        if (u[k].send_node && node_tick) mon.on_transfer(node_status_transfer(u[k].node), t);
      }
      for (const auto& [node, idx] : extra_status) {
        dronecan::EscStatus s;
        s.esc_index = idx;
        s.voltage = 12.4f;
        mon.on_transfer(esc_status_transfer(node, s), t);
      }
      if (node_tick)
        for (uint8_t n : extra_nodes) mon.on_transfer(node_status_transfer(n), t);
    }
  }
};

// Tên suite theo ID goal (verify-flight.sh chọn bằng ctest -R '^<ID>_').
class TC3_Monitor : public MonitorBase {};
class AT5_Monitor : public MonitorBase {};
class RB4_Battery : public MonitorBase {};

}  // namespace

TEST_F(TC3_Monitor, SpinningWithinBandStable0p3s) {
  spin_all(757);  // idle 1856 rpm
  run(1.0);
  EXPECT_TRUE(mon.summary(t).ready);
  EXPECT_FALSE(mon.summary(t).spinning) << "chưa hết esc_spin_settle_s";
  run(0.6);  // 1.6 s: hết settle 1.5 s nhưng chưa ổn định 0.3 s
  EXPECT_FALSE(mon.summary(t).spinning);
  run(0.4);  // 2.0 s > 1.5 + 0.3
  EXPECT_TRUE(mon.summary(t).spinning);
  u[2].rpm_ratio = 0.7;  // ra khỏi dải ±20 %
  run(0.01);
  EXPECT_FALSE(mon.summary(t).spinning);
  u[2].rpm_ratio = 0.85;  // trong dải trở lại: phải ổn định lại 0.3 s
  run(0.1);
  EXPECT_FALSE(mon.summary(t).spinning);
  run(0.3);
  EXPECT_TRUE(mon.summary(t).spinning);
}

TEST_F(TC3_Monitor, PctMismatchNotSpinning) {
  spin_all(757);
  u[1].pct_offset = 3;  // esc_pct_tol = 2
  run(3.0);
  const EscSummary s = mon.summary(t);
  EXPECT_TRUE(s.ready) << "lệnh bị hiểu sai không phải lỗi liên lạc";
  EXPECT_FALSE(s.spinning);
  EXPECT_TRUE(contains(s, "M2 (node 66)")) << s.why.data();
  u[1].pct_offset = 2;  // đúng ngưỡng
  run(0.5);
  EXPECT_TRUE(mon.summary(t).spinning);
}

TEST_F(TC3_Monitor, WhyNamesWhichEsc) {
  spin_all(757);
  run(2.0);
  EXPECT_EQ(mon.summary(t).why[0], '\0') << "khỏe thì không có lý do";
  u[2].err = 7;
  run(0.1);
  const EscSummary e = mon.summary(t);
  EXPECT_FALSE(e.ready);
  EXPECT_TRUE(contains(e, "M3 (node 67)")) << e.why.data();
  u[2].err = 0;
  u[3].send_status = false;
  run(0.3);
  const EscSummary m = mon.summary(t);
  EXPECT_FALSE(m.ready);
  EXPECT_TRUE(contains(m, "M4 (node 68)")) << m.why.data();
  EXPECT_LT(std::strlen(m.why.data()), m.why.size() - 1) << "lý do bị cắt";
}

// M3 dao động ra/vào dải ±esc_spin_band mỗi 0.1 s: không bao giờ ổn định esc_spin_stable_s.
// Lý do phải luôn nêu M3, kể cả khi mẫu cuối đang nằm trong dải.
TEST_F(TC3_Monitor, OscillatingEscNamedEveryTick) {
  spin_all(757);
  for (int k = 0; k < 35; ++k) {
    u[2].rpm_ratio = k % 2 ? 1.3 : 1.0;
    for (int j = 0; j < 10; ++j) {
      run(0.01);
      if (t < p.esc_spin_settle_s + p.esc_spin_stable_s) continue;
      const EscSummary s = mon.summary(t);
      EXPECT_FALSE(s.spinning);
      EXPECT_TRUE(contains(s, "M3 (node 67)")) << "t=" << t << " lý do: '" << s.why.data() << "'";
    }
  }
}

// TC3 qua FSM: STARTING quá hạn vì M3 dao động → FAULT có tên ESC, ở mọi pha dao động.
TEST(TC3_StartTimeout, FaultNamesOscillatingEsc) {
  for (int off = 0; off < 80; off += 5) {
    Params p;
    EscMonitor mon(p);
    FlightStateMachine fsm(p, {false, false});
    FsmInput in;
    in.pilot.link_ok = true;
    in.alt = {0, 0, true};
    in.f_bias_age_s = 0;
    in.vib_sigma = 0.1;
    double t = 0;
    int step = 0;
    std::array<int, 4> cmd{0, 0, 0, 0};
    auto tick = [&] {
      t += 0.005;
      ++step;
      in.t = t;
      in.esc = mon.summary(t);
      const bool armed = motors_on(fsm.update(in));
      cmd.fill(armed ? 757 : 0);
      mon.on_command(cmd, armed, t);
      if (step % 2 == 0) {
        for (int i = 0; i < 4; ++i) {
          dronecan::EscStatus st;
          st.voltage = 12.4f;
          st.esc_index = static_cast<uint8_t>(i);
          const double ratio = i == 2 && armed && ((step + off) / 40) % 2 ? 1.3 : 1.0;  // chu kỳ 0.4 s
          st.rpm = static_cast<int32_t>(dronecan::raw_cmd_to_rpm(cmd[static_cast<std::size_t>(i)]) * ratio);
          st.power_rating_pct = static_cast<uint8_t>(dronecan::expected_power_pct(cmd[static_cast<std::size_t>(i)]));
          mon.on_transfer(esc_status_transfer(static_cast<uint8_t>(p.esc_nodes[static_cast<std::size_t>(i)]), st), t);
        }
      }
      if (step % 200 == 1)
        for (int i = 0; i < 4; ++i)
          mon.on_transfer(node_status_transfer(static_cast<uint8_t>(p.esc_nodes[static_cast<std::size_t>(i)])), t);
    };
    for (int k = 0; k < 600; ++k) tick();  // 3 s có điện, hết esc_err_grace_s
    in.pilot.arm_combo = true;
    for (int k = 0; k < 220; ++k) tick();
    in.pilot.arm_combo = false;
    ASSERT_EQ(fsm.state(), FlightState::Starting) << "off=" << off << " " << fsm.reason();
    for (int n = 0; n < 1000 && fsm.state() == FlightState::Starting; ++n) tick();
    EXPECT_EQ(fsm.state(), FlightState::Fault) << "off=" << off;
    EXPECT_NE(fsm.reason().find("M3 (node 67)"), std::string::npos) << "off=" << off << " lý do: " << fsm.reason();
  }
}

TEST_F(AT5_Monitor, StatusMissing0p2s) {
  run(0.5);
  ASSERT_TRUE(mon.summary(t).ready);
  u[1].send_status = false;
  run(0.18);
  EXPECT_TRUE(mon.summary(t).ready) << "còn trong esc_status_timeout_s";
  run(0.05);
  const EscSummary s = mon.summary(t);
  EXPECT_FALSE(s.ready);
  EXPECT_TRUE(contains(s, "M2 (node 66)")) << s.why.data();
}

TEST_F(AT5_Monitor, NodeStatusMissing3s) {
  run(1.0);
  ASSERT_TRUE(mon.summary(t).ready);
  u[0].send_node = false;  // NodeStatus cuối lúc t = 0.01
  run(1.9);  // t = 2.9: tuổi 2.89 s
  EXPECT_TRUE(mon.summary(t).ready) << "còn trong esc_nodestatus_timeout_s";
  run(0.2);  // t = 3.1
  const EscSummary s = mon.summary(t);
  EXPECT_FALSE(s.ready);
  EXPECT_TRUE(contains(s, "M1 (node 69)")) << s.why.data();
}

TEST_F(AT5_Monitor, ErrorCodeAfterGrace) {
  spin_all(0);  // đã gửi lệnh (0) từ giờ
  armed = false;
  run(0.5);
  u[0].err = 7;  // mã 7 sau khi bật: được tha trong esc_err_grace_s = 1.5 s kể từ lệnh đầu
  run(0.5);
  EXPECT_TRUE(mon.summary(t).ready) << "t = 1.0 s < 1.5 s";
  run(0.8);  // t = 1.8 s
  const EscSummary s = mon.summary(t);
  EXPECT_FALSE(s.ready);
  EXPECT_TRUE(contains(s, "M1 (node 69)")) << s.why.data();
  EXPECT_TRUE(contains(s, "7")) << s.why.data();
  u[0].err = 0;
  run(0.05);
  EXPECT_TRUE(mon.summary(t).ready);
}

TEST_F(AT5_Monitor, DuplicateEscIndex) {
  run(0.5);
  ASSERT_TRUE(mon.summary(t).ready);
  extra_status.push_back({70, 1});  // node lạ cũng báo esc_index 1
  run(0.1);
  const EscSummary s = mon.summary(t);
  EXPECT_FALSE(s.ready);
  EXPECT_TRUE(contains(s, "trùng")) << s.why.data();
}

TEST_F(AT5_Monitor, Node65) {
  run(0.5);
  ASSERT_TRUE(mon.summary(t).ready);
  extra_nodes.insert(65);  // ESC chưa đặt node ID (mặc định 65)
  run(1.2);
  const EscSummary s = mon.summary(t);
  EXPECT_FALSE(s.ready);
  EXPECT_TRUE(contains(s, "node 65")) << s.why.data();
}

TEST_F(AT5_Monitor, IndexFromWrongNode) {
  run(0.5);
  ASSERT_TRUE(mon.summary(t).ready);
  u[1].index = 3;  // node 66 báo esc_index 3 (bảng: node 66 ↔ esc_index 1); node 68 im lặng
  u[3].send_status = false;
  run(0.3);
  const EscSummary s = mon.summary(t);
  EXPECT_FALSE(s.ready);
  EXPECT_TRUE(contains(s, "node 66")) << s.why.data();
  EXPECT_TRUE(contains(s, "esc_index 3")) << s.why.data();
}

TEST_F(AT5_Monitor, Stalled0p3s) {
  spin_all(757);
  run(2.0);
  ASSERT_TRUE(mon.summary(t).spinning);
  EXPECT_FALSE(mon.summary(t).stalled);
  u[3].rpm_override = 0;  // motor 3 kẹt: lệnh quay mà rpm = 0
  run(0.29);
  EXPECT_FALSE(mon.summary(t).stalled);
  run(0.04);
  const EscSummary s = mon.summary(t);
  EXPECT_TRUE(s.stalled);
  EXPECT_FALSE(s.spinning);
  u[3].rpm_override = -1;  // quay lại
  run(0.02);
  EXPECT_FALSE(mon.summary(t).stalled);
}

TEST_F(RB4_Battery, IntegerVoltFloorUsed) {
  run(0.5);
  EXPECT_DOUBLE_EQ(mon.summary(t).battery_v, 12.0) << "ESC thấp nhất 12.4 V";
  struct Case { double v; double expect; } cases[] = {{11.0, 11}, {10.9, 10}, {10.0, 10}, {9.9, 9}};
  for (const auto& c : cases) {
    u[2].volts = c.v;
    run(0.05);
    EXPECT_DOUBLE_EQ(mon.summary(t).battery_v, c.expect) << c.v;
  }
}

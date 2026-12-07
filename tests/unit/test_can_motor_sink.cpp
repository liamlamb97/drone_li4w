#include <gtest/gtest.h>

#include <chrono>
#include <cstring>

#include "core/mixer.hpp"
#include "core/motor_rpm.hpp"
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>

#include "app/logger.hpp"
#include "app/run_session.hpp"
#include "fake_esc_bus.hpp"
#include "fake_flight_rig.hpp"
#include "hal_can/can_motor_sink_impl.hpp"

using namespace drone;
using namespace drone::testing;
using dronecan::kArmingFullyArmed;

namespace {

struct Frame {
  double t;
  uint16_t dtid;
  std::array<int, 4> raw{};  // RawCommand
  uint8_t arming = 0;        // ArmingStatus
};

std::vector<Frame> parse(const std::vector<FakeEscBus::Sent>& log, std::size_t from = 0) {
  std::vector<Frame> out;
  for (std::size_t k = from; k < log.size(); ++k) {
    const auto& f = log[k].frame;
    Frame fr{log[k].t, static_cast<uint16_t>((f.id >> 8) & 0xFFFF), {}, 0};
    const std::vector<uint8_t> payload(f.data.begin(), f.data.begin() + (f.len - 1));
    if (fr.dtid == dronecan::kEscRawCommandDtid) {
      dronecan::BitReader r(payload);
      for (int& v : fr.raw) v = static_cast<int>(r.get_signed(14));
    } else if (fr.dtid == dronecan::kArmingStatusDtid) {
      fr.arming = payload[0];
    }
    out.push_back(fr);
  }
  return out;
}

int count(const std::vector<Frame>& fs, uint16_t dtid) {
  int n = 0;
  for (const auto& f : fs) n += f.dtid == dtid;
  return n;
}

class SinkBase : public ::testing::Test {
 protected:
  Params p;
  StepClock clk;
  FakeEscBus* bus = nullptr;  // sở hữu bởi sink
  std::unique_ptr<CanMotorSink> sink;
  SafetyGate gate{p};

  void SetUp() override {
    auto b = std::make_unique<FakeEscBus>(clk);
    bus = b.get();
    sink = make_can_motor_sink_for_test(std::move(b), p, clk);
  }
  void cycle(FlightState s, double thrust = 0.0) {
    clk.t += 0.005;
    sink->write(gate.apply(s, MotorThrust{thrust, thrust, thrust, thrust}));
  }
  void cycles(int n, FlightState s, double thrust = 0.0) {
    for (int i = 0; i < n; ++i) cycle(s, thrust);
  }
  std::vector<Frame> frames(std::size_t from = 0) const { return parse(bus->sent(), from); }
};
class TC1_PowerOn : public SinkBase {};
class TC3_Sink : public SinkBase {};
class AT2_Sink : public SinkBase {};
class AT7_Sink : public SinkBase {};
class AT7_FakeEsc : public SinkBase {};
class RB2_Can : public SinkBase {};
class AT1_Sink : public SinkBase {};
class RB5_Map : public SinkBase {};

double elapsed_s(std::chrono::steady_clock::time_point a) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - a).count();
}

}  // namespace

TEST_F(TC1_PowerOn, ZeroAndDisarmedEveryCycleFromFirstCycle) {
  cycles(10, FlightState::Disarmed);
  const auto fs = frames();
  EXPECT_EQ(count(fs, dronecan::kEscRawCommandDtid), 10);
  EXPECT_EQ(count(fs, dronecan::kArmingStatusDtid), 10);
  // chu kỳ đầu: RawCommand 0 trước, rồi DISARMED
  ASSERT_GE(fs.size(), 2u);
  EXPECT_EQ(fs[0].dtid, dronecan::kEscRawCommandDtid);
  EXPECT_EQ(fs[0].raw, (std::array<int, 4>{0, 0, 0, 0}));
  EXPECT_EQ(fs[1].dtid, dronecan::kArmingStatusDtid);
  EXPECT_EQ(fs[1].arming, 0);
  for (const auto& f : fs) {
    if (f.dtid == dronecan::kEscRawCommandDtid) { EXPECT_EQ(f.raw, (std::array<int, 4>{0, 0, 0, 0})); }
    if (f.dtid == dronecan::kArmingStatusDtid) { EXPECT_EQ(f.arming, 0); }
  }
}

TEST_F(TC3_Sink, ArmingStatusArmedBeforeRawCommand) {
  cycles(2, FlightState::Disarmed);
  const std::size_t from = bus->sent().size();
  cycle(FlightState::Starting);
  const auto fs = frames(from);
  ASSERT_GE(fs.size(), 2u);
  EXPECT_EQ(fs[0].dtid, dronecan::kArmingStatusDtid);
  EXPECT_EQ(fs[0].arming, kArmingFullyArmed);
  EXPECT_EQ(fs[1].dtid, dronecan::kEscRawCommandDtid);
  const int idle = dronecan::rpm_to_raw_cmd(thrust_to_rpm(p.idle_thrust, p));
  EXPECT_EQ(idle, 757);
  EXPECT_EQ(fs[1].raw, (std::array<int, 4>{idle, idle, idle, idle}));
}

TEST_F(TC3_Sink, ArmedSendFailureSendsZeroThatCycle) {  // D6 / F5
  cycles(2, FlightState::Disarmed);
  bus->fail_armed_send(true);
  const std::size_t from = bus->sent().size();
  cycle(FlightState::Starting);
  auto fs = frames(from);
  ASSERT_EQ(fs.size(), 1u) << "ARMED không gửi được: chỉ còn RawCommand";
  EXPECT_EQ(fs[0].raw, (std::array<int, 4>{0, 0, 0, 0}));
  bus->fail_armed_send(false);
  const std::size_t from2 = bus->sent().size();
  cycle(FlightState::Starting);
  fs = frames(from2);
  ASSERT_EQ(fs.size(), 2u) << "chu kỳ sau thử lại";
  EXPECT_EQ(fs[0].arming, kArmingFullyArmed);
  EXPECT_EQ(fs[1].raw[0], 757);
}

TEST_F(AT2_Sink, KillSendsZeroThenDisarmedSameCycle) {
  cycles(20, FlightState::Starting);
  cycles(20, FlightState::Flying, 0.5);
  bus->sync();
  ASSERT_GT(bus->esc(0).effective_cmd, 0);
  const std::size_t from = bus->sent().size();
  cycle(FlightState::Disarmed, 0.5);  // KILL: FSM → DISARMED trong chu kỳ này
  const auto fs = frames(from);
  ASSERT_EQ(fs.size(), 2u);
  EXPECT_EQ(fs[0].dtid, dronecan::kEscRawCommandDtid);
  EXPECT_EQ(fs[0].raw, (std::array<int, 4>{0, 0, 0, 0}));
  EXPECT_EQ(fs[1].dtid, dronecan::kArmingStatusDtid);
  EXPECT_EQ(fs[1].arming, 0);
  clk.t += 0.001;  // ESC thực thi lệnh ở bước 1 ms kế tiếp
  bus->sync();
  for (int i = 0; i < 4; ++i) EXPECT_EQ(bus->esc(i).effective_cmd, 0) << i;
  EXPECT_FALSE(bus->esc(0).stop_until > clk.t) << "lệnh 0 đến trước DISARMED: không bị dừng cứng";
}

TEST_F(AT7_Sink, ShutdownSendsZeroDisarmed500msAt50Hz) {
  cycles(20, FlightState::Flying, 0.4);
  const std::size_t from = bus->sent().size();
  const auto t0 = std::chrono::steady_clock::now();
  sink->shutdown();
  const double dt = elapsed_s(t0);
  const auto fs = frames(from);
  EXPECT_EQ(count(fs, dronecan::kEscRawCommandDtid), 25);  // 0.5 s × 50 Hz
  EXPECT_EQ(count(fs, dronecan::kArmingStatusDtid), 25);
  for (const auto& f : fs) {
    if (f.dtid == dronecan::kEscRawCommandDtid) { EXPECT_EQ(f.raw, (std::array<int, 4>{0, 0, 0, 0})); }
    if (f.dtid == dronecan::kArmingStatusDtid) { EXPECT_EQ(f.arming, 0); }
  }
  EXPECT_GT(dt, 0.45);
  EXPECT_LT(dt, 0.75);
}

TEST_F(AT7_Sink, ShutdownIdempotent) {
  cycles(5, FlightState::Starting);
  sink->shutdown();
  const std::size_t n = bus->sent().size();
  const auto t0 = std::chrono::steady_clock::now();
  sink->shutdown();
  EXPECT_EQ(bus->sent().size(), n);
  EXPECT_LT(elapsed_s(t0), 0.05);
}

TEST_F(AT7_Sink, DestructorCallsShutdown) {
  cycles(5, FlightState::Starting);
  const auto log = bus->sent_log();
  const std::size_t n = log->size();
  sink.reset();  // chưa gọi shutdown tay
  const auto fs = parse(*log, n);
  EXPECT_EQ(count(fs, dronecan::kEscRawCommandDtid), 25);
  EXPECT_EQ(fs.back().dtid, dronecan::kArmingStatusDtid);
  EXPECT_EQ(fs.back().arming, 0);
}

TEST_F(AT7_FakeEsc, SilenceStopsMotorsWithin0p1s) {
  cycles(20, FlightState::Starting);
  cycles(400, FlightState::Flying, 0.3);
  bus->sync();
  ASSERT_GT(bus->esc(0).effective_cmd, 0);
  ASSERT_GT(bus->esc(0).rpm, 1000);
  const double t_silent = clk.t;  // Pi im lặng từ đây
  clk.t = t_silent + 0.09;
  bus->sync();
  EXPECT_GT(bus->esc(0).effective_cmd, 0) << "0.09 s chưa hết hạn";
  clk.t = t_silent + 0.105;
  bus->sync();
  for (int i = 0; i < 4; ++i) EXPECT_EQ(bus->esc(i).effective_cmd, 0) << i;
  clk.t = t_silent + 1.0;
  bus->sync();
  for (int i = 0; i < 4; ++i) EXPECT_EQ(bus->esc(i).rpm, 0) << i;
}

TEST_F(AT7_FakeEsc, ArmingStatusExpiryStopsWithin0p5s) {
  // RawCommand vẫn đến mỗi 5 ms nhưng ArmingStatus chỉ gửi một lần.
  clk.t = 1.0;
  bus->send(dronecan::arming_status_frame(kArmingFullyArmed, 126, 0));
  const double t0 = clk.t;
  uint8_t tid = 0;
  auto send_cmd = [&] {
    clk.t += 0.005;
    bus->send(dronecan::raw_command_frame({757, 757, 757, 757}, 126, tid++ & 31));
  };
  while (clk.t < t0 + 0.49) send_cmd();
  bus->sync();
  EXPECT_GT(bus->esc(2).effective_cmd, 0);
  while (clk.t < t0 + 0.51) send_cmd();
  bus->sync();
  for (int i = 0; i < 4; ++i) EXPECT_EQ(bus->esc(i).effective_cmd, 0) << i;
}

TEST_F(RB2_Can, NodeIdsMapToEscIndex69_66_67_68) {
  cycles(500, FlightState::Starting);  // 2.5 s
  EscSummary s = sink->status();
  EXPECT_TRUE(s.ready) << s.why.data();
  EXPECT_TRUE(s.spinning) << s.why.data();
  const EscDetails d = sink->detail();
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(d[static_cast<std::size_t>(i)].cmd, 757) << i;
    EXPECT_NEAR(d[static_cast<std::size_t>(i)].rpm, 1856, 1856 * 0.2) << i;
    EXPECT_NEAR(d[static_cast<std::size_t>(i)].v, 12.4, 0.05) << i;
    EXPECT_GE(d[static_cast<std::size_t>(i)].age_s, 0) << i;
  }
  EXPECT_EQ(bus->esc(0).node, 69);
  EXPECT_EQ(bus->esc(1).node, 66);
  EXPECT_EQ(bus->esc(2).node, 67);
  EXPECT_EQ(bus->esc(3).node, 68);
  // đảo dây: node 69 báo esc_index 1 và node 66 báo esc_index 0 → sai bảng
  std::swap(bus->esc(0).index, bus->esc(1).index);
  cycles(100, FlightState::Starting);
  s = sink->status();
  EXPECT_FALSE(s.ready);
  EXPECT_NE(std::strstr(s.why.data(), "node"), nullptr) << s.why.data();
}

TEST_F(RB2_Can, ArmingStatusAndRawCommandEveryCycle) {
  cycles(20, FlightState::Flying, 0.5);
  const auto fs = frames();
  EXPECT_EQ(count(fs, dronecan::kEscRawCommandDtid), 20);
  EXPECT_EQ(count(fs, dronecan::kArmingStatusDtid), 20);
  const int expect = dronecan::rpm_to_raw_cmd(thrust_to_rpm(0.5, p));
  for (const auto& f : fs) {
    if (f.dtid == dronecan::kEscRawCommandDtid) { EXPECT_EQ(f.raw, (std::array<int, 4>{expect, expect, expect, expect})); }
    if (f.dtid == dronecan::kArmingStatusDtid) { EXPECT_EQ(f.arming, kArmingFullyArmed); }
  }
}

// RB5: esc_index i = motor M(i+1) của mixer = ô i của RawCommand. M1 trước-phải CCW, M2 sau-trái CCW,
// M3 trước-trái CW, M4 sau-phải CW: yaw+ tăng M1/M2, roll+ tăng bên trái M2/M3, pitch+ tăng phía trước M1/M3.
TEST_F(RB5_Map, EscIndexEqualsMixerMotorAndSpinDirection) {
  const Mixer mixer;
  struct Case { const char* name; Vec3 u; std::array<bool, 4> high; } cases[] = {
      {"yaw+ (motor CCW)", {0, 0, 0.1}, {true, true, false, false}},
      {"roll+ (bên trái)", {0.1, 0, 0}, {false, true, true, false}},
      {"pitch+ (phía trước)", {0, 0.1, 0}, {true, false, true, false}},
  };
  for (const auto& c : cases) {
    const std::size_t from = bus->sent().size();
    clk.t += 0.005;
    sink->write(gate.apply(FlightState::Flying, mixer.mix(0.5, c.u, p.idle_thrust)));
    std::array<int, 4> raw{};
    for (const auto& f : frames(from))
      if (f.dtid == dronecan::kEscRawCommandDtid) raw = f.raw;
    const EscDetails d = sink->detail();
    for (std::size_t i = 0; i < 4; ++i) {
      EXPECT_EQ(d[i].cmd, raw[i]) << c.name << ": esc_index " << i << " nhận ô " << i << " của RawCommand";
      for (std::size_t j = 0; j < 4; ++j)
        if (c.high[i] && !c.high[j]) {
          EXPECT_GT(raw[i], raw[j]) << c.name << ": M" << i + 1 << " > M" << j + 1;
        }
    }
  }
  for (std::size_t i = 0; i < 4; ++i) EXPECT_EQ(bus->esc(static_cast<int>(i)).node, p.esc_nodes[i]) << "M" << i + 1;
}

TEST_F(AT1_Sink, OnlySafeCommandReachesBus) {
  const FlightState all[] = {FlightState::Disarmed, FlightState::Armed,        FlightState::Flying,
                             FlightState::Landing,  FlightState::Fault,        FlightState::Starting,
                             FlightState::AltManual, FlightState::BlindLanding};
  for (FlightState s : all) {
    const std::size_t from = bus->sent().size();
    clk.t += 0.005;
    const SafeCommand c = gate.apply(s, MotorThrust{1.0, 1.0, 1.0, 1.0});  // yêu cầu ga tối đa
    sink->write(c);
    for (const auto& f : frames(from)) {
      if (f.dtid == dronecan::kEscRawCommandDtid) {
        for (int i = 0; i < 4; ++i)
          EXPECT_EQ(f.raw[static_cast<std::size_t>(i)], c.armed() ? dronecan::rpm_to_raw_cmd(c.rpm()[static_cast<std::size_t>(i)]) : 0)
              << static_cast<int>(s);
      }
      if (f.dtid == dronecan::kArmingStatusDtid) { EXPECT_EQ(f.arming, c.armed() ? kArmingFullyArmed : 0) << static_cast<int>(s); }
    }
  }
  // giá trị không hữu hạn: cổng cho 0 + DISARMED, bus không thấy ga nào
  const std::size_t from = bus->sent().size();
  clk.t += 0.005;
  sink->write(gate.apply(FlightState::Flying, MotorThrust{0.5, std::nan(""), 0.5, 0.5}));
  for (const auto& f : frames(from)) {
    if (f.dtid == dronecan::kEscRawCommandDtid) { EXPECT_EQ(f.raw, (std::array<int, 4>{0, 0, 0, 0})); }
    if (f.dtid == dronecan::kArmingStatusDtid) { EXPECT_EQ(f.arming, 0); }
  }
  // mọi khung ra bus là RawCommand, ArmingStatus hoặc NodeStatus
  for (const auto& f : frames()) {
    EXPECT_TRUE(f.dtid == dronecan::kEscRawCommandDtid || f.dtid == dronecan::kArmingStatusDtid ||
                f.dtid == dronecan::kNodeStatus.dtid)
        << f.dtid;
  }
}

// Bật nguồn → DISARMED → ARM → STARTING → ARMED → FLYING → KILL → thoát bình thường, trên FakeEscBus,
// ghi log thật. Log mẫu: nếu có DRONE_SAMPLE_LOG thì ghi vào đó (TC8_plot_log_smoke dùng lại).
TEST_F(TC1_PowerOn, FullCycleOnFakeBus) {
  StepImu imu{clk};
  StepRange range{clk, p};
  RowPilot pilot{p};
  FlightLoop loop(p, imu, range, pilot, *sink, clk, FlightLoop::Options{/*bench=*/false, /*hover_known_required=*/false});

  const char* env = std::getenv("DRONE_SAMPLE_LOG");
  const std::string log_path =
      env ? env : (std::filesystem::temp_directory_path() / "drone_full_cycle.csv").string();
  struct Marks {
    double armed = -1, flying = -1, disarmed_after_kill = -1;
  } m;
  RunStats st;
  {
    Logger logger(log_path);
    volatile std::sig_atomic_t stop = 0;
    FlightState prev = FlightState::Disarmed;
    // Kịch bản theo thời gian: 11 s đứng yên → giữ L2+R2 1.1 s → cần trái lên 3 s → KILL → thêm 0.5 s.
    imu.hook = [&](double t) {
      pilot.row.arm = t >= 11.0 && t < 12.2;
      pilot.row.ly = (t >= 13.5 && t < 16.5) ? 1.0 : 0.0;
      pilot.row.kill = t >= 16.5;
      if (t >= 17.0) stop = 1;
      const FlightState s = loop.fsm().state();
      if (s != prev) {
        if (s == FlightState::Armed && m.armed < 0) m.armed = t;
        if (s == FlightState::Flying && m.flying < 0) m.flying = t;
        if (s == FlightState::Disarmed && m.flying > 0 && m.disarmed_after_kill < 0) m.disarmed_after_kill = t;
        prev = s;
      }
    };
    RunOptions o;
    o.stop = &stop;
    st = run_session(loop, *sink, clk, &logger, p, o);
  }
  EXPECT_GT(st.cycles, 3000);
  EXPECT_EQ(st.overruns, 0);
  EXPECT_EQ(st.log_dropped, 0u);
  ASSERT_GT(m.armed, 0) << "không tới ARMED";
  ASSERT_GT(m.flying, 0) << "không tới FLYING";
  ASSERT_GT(m.disarmed_after_kill, 0) << "KILL không về DISARMED";
  EXPECT_LE(m.armed - 12.2, 3.0) << "ARMED ≤ 3 s sau khi nhả cử chỉ (thẻ 1)";

  const auto fr = parse_sent(bus->sent());
  // Từ chu kỳ đầu: lệnh 0 + ArmingStatus DISARMED, và chỉ vậy cho tới khi ARM.
  ASSERT_GT(fr.size(), 10u);
  bool seen_raw = false;
  for (const auto& f : fr) {
    if (f.t >= 11.0) break;
    if (f.dtid == dronecan::kEscRawCommandDtid) {
      seen_raw = true;
      EXPECT_TRUE(all_raw_zero(f)) << "t=" << f.t;
    }
    if (f.dtid == dronecan::kArmingStatusDtid) {
      EXPECT_EQ(f.arming, dronecan::kArmingDisarmed) << "t=" << f.t;
    }
  }
  EXPECT_TRUE(seen_raw);
  const SentFrame& first = fr.front();
  EXPECT_LT(first.t, 0.02) << "khung đầu tiên trong chu kỳ đầu";
  // Có lệnh quay thật khi bay; sau KILL: lệnh 0 trong cùng chu kỳ.
  bool spun = false;
  for (const auto& f : fr) {
    if (f.dtid == dronecan::kEscRawCommandDtid && f.t > m.flying && f.t < 16.4 && f.raw[0] > 0) spun = true;
  }
  EXPECT_TRUE(spun);
  for (const auto& f : fr) {
    if (f.dtid == dronecan::kEscRawCommandDtid && f.t > m.disarmed_after_kill + 1e-9) {
      EXPECT_TRUE(all_raw_zero(f));
    }
  }

  // Log: có tiêu đề + dòng, trạng thái đi đủ DISARMED → STARTING → ARMED → FLYING → DISARMED.
  std::ifstream f(log_path);
  std::string header, line;
  ASSERT_TRUE(std::getline(f, header));
  EXPECT_NE(header.find("esc_rpm1"), std::string::npos);
  EXPECT_NE(header.find("reason"), std::string::npos);
  long rows = 0;
  while (std::getline(f, line)) ++rows;
  EXPECT_EQ(rows, st.cycles);
  if (!env) std::filesystem::remove(log_path);
}


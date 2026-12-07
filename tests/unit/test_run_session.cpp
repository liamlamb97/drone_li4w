#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "app/logger.hpp"
#include "app/run_session.hpp"
#include "fake_esc_bus.hpp"
#include "fake_flight_rig.hpp"
#include "hal_can/can_motor_sink_impl.hpp"

using namespace drone;
using namespace drone::testing;

namespace {

double since(std::chrono::steady_clock::time_point a) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - a).count();
}

class Rig : public ::testing::Test {
 protected:
  Params p;
  StepClock clk;
  StepImu imu{clk};
  StepRange range{clk, p};
  RowPilot pilot{p};
  FakeEscBus* bus = nullptr;  // sở hữu bởi sink
  std::unique_ptr<CanMotorSink> sink;
  std::unique_ptr<FlightLoop> loop;

  void SetUp() override {
    auto b = std::make_unique<FakeEscBus>(clk);
    bus = b.get();
    sink = make_can_motor_sink_for_test(std::move(b), p, clk);
    loop = std::make_unique<FlightLoop>(p, imu, range, pilot, *sink, clk, FlightLoop::Options{/*bench=*/false, /*hover_known_required=*/false});
  }
};
class AT7_Run : public Rig {};

}  // namespace

// AT7 nửa sau: thoát bình thường (tín hiệu dừng) → 0 + DISARMED suốt esc_shutdown_s, kể cả khi đang bay.
TEST_F(AT7_Run, NormalExitSendsZeroAndDisarmedForShutdownWindow) {
  volatile std::sig_atomic_t stop = 0;
  // Đo riêng đoạn shutdown: từ lần gọi IMU cuối (vòng lặp mô phỏng chạy nhanh hơn thời gian thật,
  // tốn CPU thay đổi theo tải / ASan) tới khi run_session trả về.
  auto t_last_cycle = std::chrono::steady_clock::now();
  imu.hook = [&](double t) {
    t_last_cycle = std::chrono::steady_clock::now();
    pilot.row.arm = t >= 11.0 && t < 12.2;
    pilot.row.ly = t >= 13.5 ? 1.0 : 0.0;
    if (t >= 15.0) stop = 1;  // như SIGTERM giữa lúc FLYING
  };
  RunOptions o;
  o.stop = &stop;
  run_session(*loop, *sink, clk, nullptr, p, o);
  const double wall = since(t_last_cycle);
  ASSERT_EQ(loop->fsm().state(), FlightState::Flying) << "điều kiện thử: đang bay lúc dừng";

  const auto fr = parse_sent(bus->sent());
  // Khung của phần shutdown = các khung sau chu kỳ cuối của vòng lặp (t = clk.t không đổi).
  std::size_t n_raw_zero = 0, n_dis = 0;
  std::size_t first_shut = fr.size();
  for (std::size_t i = fr.size(); i-- > 0;) {
    if (fr[i].dtid == dronecan::kEscRawCommandDtid && !all_raw_zero(fr[i])) {
      first_shut = i + 1;
      break;
    }
  }
  ASSERT_LT(first_shut, fr.size());
  for (std::size_t i = first_shut; i < fr.size(); ++i) {
    if (fr[i].dtid == dronecan::kEscRawCommandDtid) { EXPECT_TRUE(all_raw_zero(fr[i])); ++n_raw_zero; }
    if (fr[i].dtid == dronecan::kArmingStatusDtid) { EXPECT_EQ(fr[i].arming, dronecan::kArmingDisarmed); ++n_dis; }
  }
  const int expect_n = static_cast<int>(std::lround(p.esc_shutdown_s * p.esc_shutdown_hz));
  EXPECT_GE(static_cast<int>(n_raw_zero), expect_n);
  EXPECT_GE(static_cast<int>(n_dis), expect_n);
  EXPECT_GE(wall, p.esc_shutdown_s * 0.9) << "shutdown chạy đủ ~0.5 s thật";
  EXPECT_LE(wall, p.esc_shutdown_s + 0.5);
}

TEST_F(AT7_Run, ExceptionInLoopStillShutsDown) {
  struct Boom : ImuSource {
    std::optional<ImuSample> wait_sample(double) override { throw std::runtime_error("hỏng IMU"); }
  } boom;
  FlightLoop bad(p, boom, range, pilot, *sink, clk, FlightLoop::Options{});
  RunOptions o;
  EXPECT_THROW(run_session(bad, *sink, clk, nullptr, p, o), std::runtime_error);
  const auto fr = parse_sent(bus->sent());
  int dis = 0;
  for (const auto& f : fr) dis += f.dtid == dronecan::kArmingStatusDtid && f.arming == dronecan::kArmingDisarmed;
  EXPECT_GE(dis, 1) << "shutdown đã chạy dù vòng lặp ném lỗi";
}

TEST(AT9_Fly, OnlyTypedBayConfirms) {
  std::ostringstream out;
  { std::istringstream in("bay\n"); EXPECT_TRUE(confirm_fly(in, out)); }
  { std::istringstream in("bay\r\n"); EXPECT_TRUE(confirm_fly(in, out)); }
  { std::istringstream in("Bay\n"); EXPECT_FALSE(confirm_fly(in, out)); }
  { std::istringstream in("y\n"); EXPECT_FALSE(confirm_fly(in, out)); }
  { std::istringstream in(""); EXPECT_FALSE(confirm_fly(in, out)); }
  EXPECT_NE(out.str().find("ĐÃ LẮP CÁNH"), std::string::npos);
  EXPECT_NE(out.str().find("dây buộc"), std::string::npos);
}

// ---- RB1: phần thêm của chu trình bay thật < 0.3 ms mỗi chu kỳ (Pi 4) ----
// Đo trên PC: một chu kỳ FLYING đầy đủ = FlightLoop::step() (FSM + ESC + độ cao + học hover) +
// CanMotorSink (write/status/detail, đọc khung ESC) + Logger::push. Tính TOÀN BỘ chu kỳ, không chỉ phần mới,
// nên là cận trên của phần thêm. PC nhanh hơn Pi 4 (Cortex-A72 1.5 GHz) chừng 4–6 lần; cận kiểm trên PC =
// ngân sách Pi / kPiSlowdown. Bằng chứng thật trên Pi: `drone_pi run --bench --stats` (thẻ 1).
namespace {

// Bus phát lại: khung ESC thu sẵn từ FakeEscBus, mỗi chu kỳ nhả đủ phần của chu kỳ; send chỉ đếm.
class ReplayBus : public CanBus {
 public:
  explicit ReplayBus(std::vector<dronecan::CanFrame> frames, std::size_t per_cycle)
      : frames_(std::move(frames)), per_cycle_(per_cycle) {}
  bool send(const dronecan::CanFrame&) override { ++sent_; return true; }
  std::optional<dronecan::CanFrame> recv_nonblocking() override {
    if (avail_ == 0) return std::nullopt;
    --avail_;
    const auto f = frames_[pos_];
    pos_ = (pos_ + 1) % frames_.size();
    return f;
  }
  void tick() { avail_ = per_cycle_; }
  std::size_t sent() const { return sent_; }

 private:
  std::vector<dronecan::CanFrame> frames_;
  std::size_t per_cycle_, avail_ = 0, pos_ = 0, sent_ = 0;
};

struct Frames {
  std::vector<dronecan::CanFrame> rx;
  std::size_t per_cycle;
};

// 2 s ESC đang quay (ga 0.38) ghi lại, kèm số khung trung bình mỗi chu kỳ 200 Hz.
Frames record_esc_traffic(Params& p) {
  StepClock clk;
  FakeEscBus bus(clk);
  Frames out;
  SafetyGate gate{p};
  const int cycles = 400;
  for (int i = 0; i < cycles; ++i) {
    clk.t += 0.005;
    bus.send(dronecan::arming_status_frame(dronecan::kArmingFullyArmed, 100, static_cast<uint8_t>(i & 31)));
    bus.send(dronecan::raw_command_frame({3000, 3000, 3000, 3000}, 100, static_cast<uint8_t>(i & 31)));
    while (auto f = bus.recv_nonblocking()) out.rx.push_back(*f);
  }
  out.per_cycle = (out.rx.size() + cycles - 1) / cycles;
  return out;
}

double mean_us(std::vector<double>& v) {
  double s = 0;
  for (double x : v) s += x;
  return s / static_cast<double>(v.size()) * 1e6;
}

}  // namespace

TEST(RB1_Budget, FlyingCycleCostWithinBudget) {
  constexpr double kBudgetPiMs = 0.3;
  constexpr double kPiSlowdown = 4.0;
  constexpr int kCycles = 40000;

  Params p;
  const Frames traffic = record_esc_traffic(p);
  ASSERT_GT(traffic.rx.size(), 100u);

  struct HealthyMotors : MotorSink {
    void write(const SafeCommand&) override {}
    EscSummary status() override { return EscSummary::healthy(); }
  };

  auto run_once = [&](double& step_us, double& sink_us, double& log_us) {
    // FlightLoop đo riêng (sink giả rỗng), CanMotorSink đo riêng trên bus phát lại.
    StepClock clk;
    StepImu imu(clk);
    StepRange range(clk, p);
    RowPilot pilot(p);
    HealthyMotors null_motors;
    FlightLoop loop(p, imu, range, pilot, null_motors, clk, FlightLoop::Options{/*bench=*/false, /*hover_known_required=*/false});
    imu.hook = [&](double t) {
      pilot.row.arm = t >= 11.0 && t < 12.2;
      pilot.row.ly = (t >= 13.5) ? 1.0 : 0.0;
    };
    while (clk.t < 15.0) loop.step();
    ASSERT_EQ(loop.fsm().state(), FlightState::Flying);

    StepClock sink_clk;
    auto rb = std::make_unique<ReplayBus>(traffic.rx, traffic.per_cycle);
    ReplayBus* bus = rb.get();
    auto sink = make_can_motor_sink_for_test(std::move(rb), p, sink_clk);
    const auto path = (std::filesystem::temp_directory_path() / "drone_rb1.csv").string();
    Logger logger(path);
    SafetyGate gate(p);
    const SafeCommand cmd = gate.apply(FlightState::Flying, MotorThrust{0.38, 0.38, 0.38, 0.38});

    std::vector<double> st, sk, lg;
    st.reserve(kCycles);
    sk.reserve(kCycles);
    lg.reserve(kCycles);
    for (int i = 0; i < kCycles; ++i) {
      const auto a = std::chrono::steady_clock::now();
      const CycleRecord r = loop.step();
      const auto b = std::chrono::steady_clock::now();
      sink_clk.t += 0.005;
      bus->tick();
      sink->write(cmd);
      (void)sink->status();
      (void)sink->detail();
      const auto c = std::chrono::steady_clock::now();
      logger.push({r, Truth{}});
      const auto d = std::chrono::steady_clock::now();
      st.push_back(std::chrono::duration<double>(b - a).count());
      sk.push_back(std::chrono::duration<double>(c - b).count());
      lg.push_back(std::chrono::duration<double>(d - c).count());
    }
    EXPECT_EQ(loop.fsm().state(), FlightState::Flying) << "phải đo trong FLYING suốt";
    step_us = mean_us(st);
    sink_us = mean_us(sk);
    log_us = mean_us(lg);
    std::filesystem::remove(path);
  };

  // Lấy lần chạy tốt nhất trong 3 (loại nhiễu do ctest chạy song song).
  double best = 1e18, bs = 0, bk = 0, bl = 0;
  for (int rep = 0; rep < 3; ++rep) {
    double s = 0, k = 0, l = 0;
    run_once(s, k, l);
    if (::testing::Test::HasFatalFailure()) return;
    if (s + k + l < best) { best = s + k + l; bs = s; bk = k; bl = l; }
  }
  const double bound_us = kBudgetPiMs * 1000.0 / kPiSlowdown;
  std::printf("RB1 trung bình mỗi chu kỳ FLYING (PC): step %.2f µs + sink %.2f µs + log %.2f µs = %.2f µs; "
              "cận PC %.0f µs (= %.1f ms Pi 4 / %.0f); ước Pi 4 ≈ %.3f ms\n",
              bs, bk, bl, best, bound_us, kBudgetPiMs, kPiSlowdown, best * kPiSlowdown / 1000.0);
  EXPECT_LT(best, bound_us);
  EXPECT_GT(best, 0.0);
}

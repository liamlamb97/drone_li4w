#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <deque>
#include <string>

#include "core/flight_loop.hpp"
#include "hal/fake/scripted_pilot.hpp"

using namespace drone;

namespace {

// Đồng hồ = thời gian của mẫu IMU cuối cùng (giống chế độ bước Gazebo).
struct FakeClock : Clock {
  double t = 0;
  double now() override { return t; }
};

// IMU đứng yên, thăng bằng, 200 Hz. `drop` = giả lập mất IMU.
struct FakeImu : ImuSource {
  FakeClock& clock;
  bool drop = false;
  Vec3 gyro_bias;
  double stall_s = 0;  // một lần: chu kỳ kế tiếp chậm thêm chừng này
  explicit FakeImu(FakeClock& c) : clock(c) {}
  std::optional<ImuSample> wait_sample(double timeout_s) override {
    if (drop) {
      clock.t += timeout_s;  // chờ hết timeout
      return std::nullopt;
    }
    clock.t += 0.005 + stall_s;
    stall_s = 0;
    return ImuSample{clock.t, gyro_bias, {0, 0, -kGravity}};
  }
};

// ToF 50 Hz nhìn xuống, drone đứng trên sàn (IMU giả cũng đứng yên).
struct FakeRange : RangeSource {
  FakeClock& clock;
  Params& p;
  bool drop = false;
  double next = 0;
  FakeRange(FakeClock& c, Params& params) : clock(c), p(params) {}
  std::optional<RangeSample> poll() override {
    if (clock.t + 1e-9 < next) return std::nullopt;
    next = clock.t + 0.02;
    if (drop) return std::nullopt;
    return RangeSample{clock.t, p.range_offset_m};
  }
};

struct FakePilot : PilotInput {
  Params& p;
  ScenarioRow row;
  explicit FakePilot(Params& params) : p(params) {}
  RawPilot poll() override { return ScriptedPilot::to_raw(row, p); }
};

struct FakeMotors : MotorSink {
  MotorThrust last{};
  bool armed_sent = false;
  EscSummary esc = EscSummary::healthy();
  EscDetails details{};
  void write(const SafeCommand& cmd) override {
    last = cmd.thrust();
    armed_sent = cmd.armed();
  }
  EscSummary status() override { return esc; }
  EscDetails detail() const override { return details; }
};

class Loop : public ::testing::Test {
 protected:
  Params p;
  FakeClock clock;
  FakeImu imu{clock};
  FakeRange range{clock, p};
  FakePilot pilot{p};
  FakeMotors motors;
  FlightLoop loop{p, imu, range, pilot, motors, clock, FlightLoop::Options{/*bench=*/false}};

  void arm_gesture_and_wait_armed() {
    run(2.1);  // gyro chuẩn
    pilot.row.arm = true;
    run(1.1);
    pilot.row.arm = false;
    run(0.05);
  }
  CycleRecord run(double seconds) {
    CycleRecord r;
    const double end = clock.t + seconds;
    while (clock.t < end - 1e-9) r = loop.step();
    return r;
  }
};

std::string reason_of(const CycleRecord& r) { return std::string(r.reason.data()); }

class TC1_Loop : public Loop {};
class TC3_Loop : public Loop {};
class TC8_Loop : public Loop {};
class AT2_Loop : public Loop {};
class AT5_Loop : public Loop {};
class AT6_Loop : public Loop {};

bool all_zero(const MotorThrust& t) {
  for (double v : t) if (v != 0.0) return false;
  return true;
}

}  // namespace

TEST_F(Loop, DisarmedMotorsStayOff) {
  pilot.row.ly = 1.0;  // gạt cần trái mà chưa arm
  run(2.0);
  EXPECT_EQ(loop.fsm().state(), FlightState::Disarmed);
  EXPECT_TRUE(all_zero(motors.last));
}

TEST_F(Loop, ArmRefusedUntilGyroCalibrated) {
  pilot.row.arm = true;
  run(1.1);  // mới đứng yên 1.1 s < gyro_cal_s
  EXPECT_EQ(loop.fsm().state(), FlightState::Disarmed);
  EXPECT_NE(loop.fsm().reason().find("陀螺儀"), std::string::npos);
}

TEST_F(Loop, CalibrationRemovesGyroBias) {
  imu.gyro_bias = {0.02, -0.015, 0.01};
  const CycleRecord r = run(5.0);
  EXPECT_TRUE(r.gyro_calibrated);
  // Sau hiệu chuẩn, tư thế ước lượng không trôi dù gyro có bias.
  const Euler before = r.att;
  const Euler after = run(5.0).att;
  EXPECT_NEAR(after.yaw, before.yaw, deg2rad(0.2));
}

TEST_F(Loop, ArmTakeOffAndKill) {
  run(2.1);
  pilot.row.arm = true;
  run(1.1);
  pilot.row.arm = false;
  run(0.05);
  ASSERT_EQ(loop.fsm().state(), FlightState::Armed) << loop.fsm().reason();
  for (double v : motors.last) EXPECT_EQ(v, p.idle_thrust);

  pilot.row.ly = 1.0;  // cần trái lên: cất cánh, lệnh đi lên
  const CycleRecord r = run(1.0);
  EXPECT_EQ(r.state, FlightState::Flying);
  EXPECT_NEAR(r.vz_sp, p.climb_max_m_s, 1e-9);
  // IMU giả không bay lên được, nên bộ điều khiển đẩy ga cao hơn mức hover.
  for (double v : motors.last) EXPECT_GT(v, p.hover_thrust_guess);

  pilot.row.kill = true;
  EXPECT_EQ(run(0.005).state, FlightState::Disarmed);
  EXPECT_TRUE(all_zero(motors.last));
}

TEST_F(Loop, ImuLossCutsMotors) {
  run(2.1);
  pilot.row.arm = true;
  run(1.1);
  pilot.row.arm = false;
  pilot.row.ly = 1.0;
  run(1.0);
  ASSERT_EQ(loop.fsm().state(), FlightState::Flying);

  imu.drop = true;
  const CycleRecord r = run(0.025);  // > 20 ms
  EXPECT_EQ(r.state, FlightState::Fault);
  EXPECT_TRUE(all_zero(motors.last));
}

TEST_F(Loop, RangeLossInFlightLandsBlind) {
  run(2.1);
  pilot.row.arm = true;
  run(1.1);
  pilot.row.arm = false;
  pilot.row.ly = 1.0;
  run(0.5);
  pilot.row.ly = 0.0;
  ASSERT_EQ(loop.fsm().state(), FlightState::Flying);

  range.drop = true;
  // Mẫu tốt cuối cùng có thể cũ tới 20 ms, nên mất độ cao sau 0.28..0.3 s.
  CycleRecord r = run(0.27);
  EXPECT_EQ(r.state, FlightState::Flying);
  r = run(0.04);
  EXPECT_EQ(r.state, FlightState::Landing);
  EXPECT_TRUE(loop.fsm().landing_blind());
  EXPECT_FALSE(all_zero(motors.last));  // vẫn giữ thăng bằng, hạ hở vòng
}

// ---- M4: ESC, STARTING, bench, loop_stall, NaN, ghi nhận cho log ----

TEST_F(TC1_Loop, LoopRunsBeforeTofReady) {
  range.drop = true;  // ToF chưa nạp xong
  run(11.0);          // gyro đã chuẩn
  pilot.row.arm = true;
  const CycleRecord r = run(1.5);
  EXPECT_EQ(r.state, FlightState::Disarmed);
  EXPECT_TRUE(all_zero(motors.last));
  EXPECT_FALSE(motors.armed_sent);
  EXPECT_TRUE(r.gyro_calibrated) << "vòng vẫn chạy và chuẩn gyro khi chưa có ToF";
  EXPECT_NE(reason_of(r).find("高度"), std::string::npos) << reason_of(r);
  range.drop = false;
  pilot.row.arm = false;
  run(0.05);
  pilot.row.arm = true;
  run(1.1);
  EXPECT_NE(loop.fsm().state(), FlightState::Disarmed) << loop.fsm().reason();
}

TEST_F(TC1_Loop, GyroCalibratedWithin10s) {
  imu.gyro_bias = {0.01, 0.02, -0.01};
  EXPECT_TRUE(run(10.0).gyro_calibrated);
}

TEST_F(TC3_Loop, StartingIdlesThenArmedWhenEscSpinning) {
  motors.esc.spinning = false;
  run(2.1);
  pilot.row.arm = true;
  run(1.1);
  pilot.row.arm = false;
  CycleRecord r = run(1.0);
  EXPECT_EQ(r.state, FlightState::Starting);
  EXPECT_TRUE(motors.armed_sent);
  for (double v : motors.last) EXPECT_EQ(v, p.idle_thrust);
  motors.esc.spinning = true;
  r = run(0.02);
  EXPECT_EQ(r.state, FlightState::Armed);
}

TEST_F(TC8_Loop, RecordCarriesEscDetailReasonAndArmedFlag) {
  motors.details[2] = {757, 1860, 9, 11.9, 0, 0.01};
  motors.esc.battery_v = 11;
  arm_gesture_and_wait_armed();
  const CycleRecord r = run(0.005);
  EXPECT_EQ(r.esc.battery_v, 11);
  EXPECT_EQ(r.esc_detail[2].rpm, 1860);
  EXPECT_EQ(r.esc_detail[2].cmd, 757);
  EXPECT_TRUE(r.armed_sent);
  EXPECT_FALSE(reason_of(r).empty());
  EXPECT_TRUE(std::isnan(r.range_m) || r.range_m >= 0) << "range_m là NaN khi chu kỳ này không có mẫu ToF";
}

TEST_F(AT2_Loop, KillZeroThrustSameCycle) {
  arm_gesture_and_wait_armed();
  pilot.row.ly = 1.0;
  run(0.5);
  ASSERT_EQ(loop.fsm().state(), FlightState::Flying);
  pilot.row.kill = true;
  const CycleRecord r = run(0.005);
  EXPECT_EQ(r.state, FlightState::Disarmed);
  EXPECT_TRUE(all_zero(motors.last));
  EXPECT_FALSE(motors.armed_sent);
  EXPECT_FALSE(r.armed_sent);
}

TEST_F(AT5_Loop, EscFailureOnGroundFaults) {
  arm_gesture_and_wait_armed();
  motors.esc.ready = false;
  std::strncpy(motors.esc.why.data(), "M3 (node 67) mất esc.Status", motors.esc.why.size() - 1);
  CycleRecord r = run(0.01);
  EXPECT_EQ(r.state, FlightState::Fault);
  EXPECT_TRUE(all_zero(motors.last));
  EXPECT_NE(reason_of(r).find("M3 (node 67)"), std::string::npos) << reason_of(r);
}

TEST_F(AT5_Loop, EscStallInFlightLandsKeepingBalance) {
  arm_gesture_and_wait_armed();
  pilot.row.ly = 1.0;
  run(0.5);
  pilot.row.ly = 0.0;
  ASSERT_EQ(loop.fsm().state(), FlightState::Flying);
  motors.esc.stalled = true;
  const CycleRecord r = run(0.05);
  EXPECT_EQ(r.state, FlightState::Landing);
  EXPECT_EQ(loop.fsm().landing_cause(), LandingCause::Esc);
  EXPECT_FALSE(all_zero(motors.last)) << "hạ cánh, không tắt motor trên không";
}

TEST_F(AT6_Loop, LoopStallFaults) {
  arm_gesture_and_wait_armed();
  imu.stall_s = 0.1;  // một chu kỳ dài 0.1 s >= loop_stall_s
  const CycleRecord r = run(0.02);
  EXPECT_EQ(r.state, FlightState::Fault);
  EXPECT_TRUE(all_zero(motors.last));
}

TEST_F(AT6_Loop, NonFiniteCommandFaultsNextCycle) {
  arm_gesture_and_wait_armed();
  pilot.row.ly = 1.0;
  run(0.5);
  ASSERT_EQ(loop.fsm().state(), FlightState::Flying);
  p.hover_thrust_guess = NAN;  // bộ điều khiển độ cao ra NaN
  CycleRecord r = run(0.005);
  EXPECT_TRUE(all_zero(motors.last)) << "SafetyGate cắt cả 4 motor ngay chu kỳ có NaN";
  r = run(0.01);
  EXPECT_EQ(r.state, FlightState::Fault);
}

TEST(AT9_Loop, DefaultOptionsForbidFlying) {
  Params p;
  FakeClock clock;
  FakeImu imu(clock);
  FakeRange range(clock, p);
  FakePilot pilot(p);
  FakeMotors motors;
  FlightLoop loop(p, imu, range, pilot, motors, clock);  // Options mặc định = bench
  for (double t = 0; t < 2.1; t += 0.005) loop.step();
  pilot.row.arm = true;
  for (double t = 0; t < 1.1; t += 0.005) loop.step();
  pilot.row.arm = false;
  pilot.row.ly = 1.0;
  for (double t = 0; t < 1.0; t += 0.005) loop.step();
  EXPECT_EQ(loop.fsm().state(), FlightState::Armed) << loop.fsm().reason();
}

// ---- M6: học ga hover và feedforward hover_ref chỉ ở FLYING ----

class TC5_Loop : public Loop {};

TEST_F(TC5_Loop, HoverLearnedAfterStillTimeAndResetOnGround) {
  arm_gesture_and_wait_armed();
  pilot.row.ly = 1.0;
  run(0.5);
  pilot.row.ly = 0.0;
  ASSERT_EQ(loop.fsm().state(), FlightState::Flying) << loop.fsm().reason();
  EXPECT_FALSE(loop.altitude().hover_learned()) << "vừa cất cánh: chưa học";
  run(p.hover_learn_s - 1.0);
  EXPECT_FALSE(loop.altitude().hover_learned()) << "chưa đủ hover_learn_s đứng yên";
  run(1.6);
  EXPECT_TRUE(loop.altitude().hover_learned()) << "đứng yên đủ hover_learn_s: đã học";

  pilot.row.kill = true;  // xuống đất → lần bay sau học lại
  ASSERT_EQ(run(0.005).state, FlightState::Disarmed);
  EXPECT_FALSE(loop.altitude().hover_learned());
}

TEST_F(TC5_Loop, MovingResetsHoverLearningTimer) {
  arm_gesture_and_wait_armed();
  pilot.row.ly = 1.0;
  run(0.5);
  pilot.row.ly = 0.0;
  run(p.hover_learn_s - 0.5);
  ASSERT_FALSE(loop.altitude().hover_learned());
  p.hover_learn_vz_tol = 0.0;  // mọi vz đều "đang chuyển động": bộ đếm về 0
  run(1.0);
  p.hover_learn_vz_tol = 0.2;
  run(p.hover_learn_s - 0.5);
  EXPECT_FALSE(loop.altitude().hover_learned()) << "bộ đếm phải bắt đầu lại từ 0";
  run(1.0);
  EXPECT_TRUE(loop.altitude().hover_learned());
}

TEST_F(TC5_Loop, HoverRefFedOnlyWhileFlying) {
  arm_gesture_and_wait_armed();
  ASSERT_EQ(loop.fsm().state(), FlightState::Armed) << loop.fsm().reason();
  run(0.5);
  EXPECT_EQ(loop.altitude().hover_ref(), 0.0) << "ARMED: không nạp hover_ref";

  pilot.row.ly = 1.0;
  run(0.5);
  pilot.row.ly = 0.0;
  run(0.5);
  ASSERT_EQ(loop.fsm().state(), FlightState::Flying);
  const double in_flight = loop.altitude().hover_ref();
  EXPECT_GT(in_flight, 0.0) << "FLYING: nạp hover_ref";

  range.drop = true;  // mất ToF → LANDING mù
  run(0.4);
  ASSERT_EQ(loop.fsm().state(), FlightState::Landing);
  const double entering = loop.altitude().hover_ref();
  run(0.5);
  EXPECT_EQ(loop.altitude().hover_ref(), entering) << "LANDING: hover_ref đứng yên";
}

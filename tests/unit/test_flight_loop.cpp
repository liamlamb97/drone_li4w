#include <gtest/gtest.h>

#include <deque>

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
  explicit FakeImu(FakeClock& c) : clock(c) {}
  std::optional<ImuSample> wait_sample(double timeout_s) override {
    if (drop) {
      clock.t += timeout_s;  // chờ hết timeout
      return std::nullopt;
    }
    clock.t += 0.005;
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
  void write(const SafeCommand& cmd) override { last = cmd.thrust(); }
  EscSummary status() override { return EscSummary::healthy(); }
};

class Loop : public ::testing::Test {
 protected:
  Params p;
  FakeClock clock;
  FakeImu imu{clock};
  FakeRange range{clock, p};
  FakePilot pilot{p};
  FakeMotors motors;
  FlightLoop loop{p, imu, range, pilot, motors, clock};

  CycleRecord run(double seconds) {
    CycleRecord r;
    const double end = clock.t + seconds;
    while (clock.t < end - 1e-9) r = loop.step();
    return r;
  }
};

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

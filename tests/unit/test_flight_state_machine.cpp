#include <gtest/gtest.h>

#include "core/flight_state_machine.hpp"

using namespace drone;

namespace {

// Chạy FSM theo nhịp 5 ms, giữ nguyên đầu vào trong `seconds`.
class Fsm : public ::testing::Test {
 protected:
  Params p;
  FlightStateMachine fsm{p};
  FsmInput in;
  Fsm() {
    in.pilot.link_ok = true;
    in.alt = {0.0, 0.0, true};  // trên sàn, có ToF
  }
  void stick(double climb) {
    in.pilot.climb = climb;
    in.pilot.climb_active = climb != 0.0;
  }

  FlightState run(double seconds) {
    const int n = static_cast<int>(seconds / 0.005 + 0.5);
    for (int i = 0; i < n; ++i) {
      in.t += 0.005;
      fsm.update(in);
    }
    return fsm.state();
  }
  void arm() {
    in.pilot.arm_combo = true;
    run(1.1);
    in.pilot.arm_combo = false;
    run(0.01);
    ASSERT_EQ(fsm.state(), FlightState::Armed) << fsm.reason();
  }
  void take_off() {
    arm();
    stick(0.8);
    ASSERT_EQ(run(0.01), FlightState::Flying);
    in.alt = {1.0, 0.0, true};  // đã lên tới 1 m
    stick(0.0);
  }
};

}  // namespace

TEST_F(Fsm, StartsDisarmed) { EXPECT_EQ(fsm.state(), FlightState::Disarmed); }

TEST_F(Fsm, ArmNeedsFullHold) {
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(0.9), FlightState::Disarmed);
  EXPECT_EQ(run(0.2), FlightState::Armed);
}

TEST_F(Fsm, HoldingComboAfterArmDoesNotDisarm) {
  in.pilot.arm_combo = true;
  run(1.1);
  EXPECT_EQ(run(3.0), FlightState::Armed);  // phải thả ra rồi giữ lại mới disarm
}

TEST_F(Fsm, ArmDeniedWithLeftStickOffCenter) {
  stick(0.3);
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
  EXPECT_NE(fsm.reason().find("cần trái"), std::string::npos);
}

TEST_F(Fsm, ArmDeniedWithoutAltitude) {
  in.alt.valid = false;
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
  EXPECT_NE(fsm.reason().find("độ cao"), std::string::npos);
}

TEST_F(Fsm, ArmDeniedWhenTilted) {
  in.attitude.roll = deg2rad(20);
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
}

TEST_F(Fsm, ArmDeniedWithImuFault) {
  in.imu_fault = true;
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
}

TEST_F(Fsm, ArmDeniedBeforeGyroCalibration) {
  in.gyro_calibrated = false;
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
}

TEST_F(Fsm, StickUpTakesOff) { take_off(); }

TEST_F(Fsm, SmallStickDoesNotTakeOff) {
  arm();
  stick(0.3);
  EXPECT_EQ(run(1.0), FlightState::Armed);
}

TEST_F(Fsm, KillBeatsEverything) {
  take_off();
  in.pilot.kill = true;
  in.imu_fault = true;  // kể cả khi có lỗi cùng lúc
  EXPECT_EQ(run(0.005), FlightState::Disarmed);
  EXPECT_EQ(fsm.reason(), "KILL");
}

TEST_F(Fsm, LinkLossLandsUntilTouchdown) {
  take_off();
  in.pilot.link_ok = false;
  EXPECT_EQ(run(0.45), FlightState::Flying);
  EXPECT_EQ(run(0.1), FlightState::Landing);
  EXPECT_FALSE(fsm.landing_blind());
  in.alt = {0.5, -0.5, true};
  EXPECT_EQ(run(1.0), FlightState::Landing);
  in.alt = {0.05, 0.0, true};  // chạm đất
  EXPECT_EQ(run(0.9), FlightState::Landing);
  EXPECT_EQ(run(0.2), FlightState::Disarmed);
  EXPECT_EQ(fsm.reason(), "hạ cánh xong");
}

TEST_F(Fsm, LandingHasDeadline) {
  take_off();  // ở 1 m: hạn = 1 / 0.5 + 3 = 5 s
  in.pilot.link_ok = false;
  run(0.52);
  ASSERT_EQ(fsm.state(), FlightState::Landing);
  EXPECT_EQ(run(4.9), FlightState::Landing);  // độ cao "kẹt" ở 1 m
  EXPECT_EQ(run(0.2), FlightState::Disarmed);
  EXPECT_EQ(fsm.reason(), "hết thời gian hạ cánh");
}

TEST_F(Fsm, AltitudeLossLandsBlind) {
  take_off();
  in.alt.valid = false;
  EXPECT_EQ(run(0.005), FlightState::Landing);
  EXPECT_EQ(fsm.reason(), "mất độ cao");
  EXPECT_TRUE(fsm.landing_blind());
  EXPECT_EQ(run(4.9), FlightState::Landing);
  EXPECT_EQ(run(0.2), FlightState::Disarmed);
}

TEST_F(Fsm, StickDownOnGroundLandsThenAutoDisarms) {
  take_off();
  stick(-0.5);
  in.alt = {0.05, 0.0, true};
  EXPECT_EQ(run(0.9), FlightState::Flying);
  EXPECT_EQ(run(0.2), FlightState::Armed);
  EXPECT_EQ(fsm.reason(), "đã đáp");
  stick(0.0);
  EXPECT_EQ(run(4.8), FlightState::Armed);
  EXPECT_EQ(run(0.3), FlightState::Disarmed);
}

TEST_F(Fsm, HoveringLowWithStickCenteredIsNotLanded) {
  take_off();
  in.alt = {0.05, 0.0, true};  // lơ lửng sát sàn, phi công không lệnh xuống
  EXPECT_EQ(run(3.0), FlightState::Flying);
}

TEST_F(Fsm, PilotCanTakeBackDuringLanding) {
  take_off();
  in.pilot.link_ok = false;
  run(0.6);
  ASSERT_EQ(fsm.state(), FlightState::Landing);
  in.pilot.link_ok = true;
  EXPECT_EQ(run(0.1), FlightState::Landing);  // có sóng lại nhưng chưa gạt cần
  stick(0.3);
  EXPECT_EQ(run(0.01), FlightState::Flying);
}

TEST_F(Fsm, ImuFaultWhileFlying) {
  take_off();
  in.imu_fault = true;
  EXPECT_EQ(run(0.005), FlightState::Fault);
}

TEST_F(Fsm, TiltFaultNeedsDuration) {
  take_off();
  in.attitude.roll = deg2rad(65);
  EXPECT_EQ(run(0.05), FlightState::Flying);
  EXPECT_EQ(run(0.1), FlightState::Fault);
}

TEST_F(Fsm, FaultExitNeedsHealthyLowThrottleAndGesture) {
  take_off();
  in.imu_fault = true;
  run(0.01);
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Fault);  // còn lỗi
  in.pilot.arm_combo = false;
  in.imu_fault = false;
  run(0.01);
  stick(0.0);
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.1), FlightState::Disarmed);
}

TEST_F(Fsm, AutoDisarmCountsFromArmNotFromBoot) {
  // Lỗi đã gặp khi bay tay: đứng DISARMED lâu, arm xong bị tự disarm sau 5 ms.
  run(10.0);
  arm();
  EXPECT_EQ(run(4.5), FlightState::Armed);
  EXPECT_EQ(run(1.0), FlightState::Disarmed);
  EXPECT_EQ(fsm.reason(), "tự disarm");
}

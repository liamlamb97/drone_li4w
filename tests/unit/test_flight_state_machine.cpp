#include <gtest/gtest.h>

#include <cstring>
#include <set>
#include <string>

#include "core/flight_state_machine.hpp"

using namespace drone;

namespace {

// Chạy FSM theo nhịp 5 ms, giữ nguyên đầu vào trong `seconds`.
struct Rig {
  Params p;
  FlightStateMachine fsm;
  FsmInput in;
  explicit Rig(bool bench = false, bool hover_known_required = false)
      : fsm(p, FlightStateMachine::Options{bench, hover_known_required}) {
    in.pilot.link_ok = true;
    in.alt = {0.0, 0.0, true};  // trên sàn, có ToF
    in.esc = EscSummary::healthy();
    in.f_bias_age_s = 0;  // vừa hiệu chuẩn gia tốc kế
    in.vib_sigma = 0.1;   // rung nhỏ
  }
  void stick(double climb) {
    in.pilot.climb = climb;
    in.pilot.climb_active = climb != 0.0;
  }
  static void set_why(EscSummary& e, const char* text) {
    e.why.fill('\0');
    std::strncpy(e.why.data(), text, e.why.size() - 1);
  }

  FlightState run(double seconds) {
    const int n = static_cast<int>(seconds / 0.005 + 0.5);
    for (int i = 0; i < n; ++i) {
      in.t += 0.005;
      fsm.update(in);
    }
    return fsm.state();
  }
  // Giữ cử chỉ, thả, và (ESC khỏe) chờ STARTING → ARMED.
  void arm() {
    in.pilot.arm_combo = true;
    run(1.1);
    in.pilot.arm_combo = false;
    run(0.01);
    ASSERT_EQ(fsm.state(), FlightState::Armed) << fsm.reason();
  }
  void take_off() {
    arm();
    if (::testing::Test::HasFatalFailure()) return;
    run(p.vib_measure_s);  // đo rung ở ARMED đủ lâu (§19.7)
    stick(0.8);
    ASSERT_EQ(run(0.01), FlightState::Flying);
    in.alt = {1.0, 0.0, true};  // đã lên tới 1 m
    stick(0.0);
  }
  // ESC chưa quay: ARM dừng ở STARTING.
  void start() {
    in.esc.spinning = false;
    in.pilot.arm_combo = true;
    run(1.1);
    in.pilot.arm_combo = false;
    run(0.01);
    ASSERT_EQ(fsm.state(), FlightState::Starting) << fsm.reason();
  }
};

class Fsm : public ::testing::Test, public Rig {};
class TC2_Arm : public Fsm {};
class TC3_Starting : public Fsm {};
class TC6_Landing : public Fsm {};
class AT2_Kill : public Fsm {};
class AT3_Link : public Fsm {};
class AT5_Esc : public Fsm {};
class AT6_Fault : public Fsm {};
class AT8_Battery : public Fsm {};
class AT9_Bench : public Fsm {};
class TC4_Armed : public Fsm {};
class AT4_Fsm : public Fsm {};  // TẠM (§21.2)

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
  EXPECT_NE(fsm.reason().find("左搖桿"), std::string::npos);
}

TEST_F(Fsm, ArmDeniedWithoutAltitude) {
  in.alt.valid = false;
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
  EXPECT_NE(fsm.reason().find("高度"), std::string::npos);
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
  in.alt = {0.5, -0.5, true};
  EXPECT_EQ(run(1.0), FlightState::Landing);
  in.alt = {0.05, 0.0, true};  // chạm đất
  EXPECT_EQ(run(0.4), FlightState::Landing);  // land_time_s 0.5 (F3b)
  EXPECT_EQ(run(0.2), FlightState::Disarmed);
  EXPECT_EQ(fsm.reason(), "降落完成");
}

TEST_F(Fsm, LandingDeadlineIsTrackedButDoesNotDisarm) {
  take_off();  // ở 1 m: hạn = 1 / 0.4 + 3 = 5.5 s (landing_descent 0.4, F3a)
  in.pilot.link_ok = false;
  run(0.52);
  ASSERT_EQ(fsm.state(), FlightState::Landing);
  EXPECT_EQ(run(5.4), FlightState::Landing);  // độ cao "kẹt" ở 1 m
  EXPECT_FALSE(fsm.landing_expired());
  EXPECT_EQ(run(0.2), FlightState::Landing);  // §16.3: hết hạn không DISARM
  EXPECT_TRUE(fsm.landing_expired());
}

TEST_F(Fsm, StickDownOnGroundLandsThenAutoDisarms) {
  take_off();
  stick(-0.5);
  in.alt = {0.05, 0.0, true};
  EXPECT_EQ(run(0.4), FlightState::Flying);  // land_time_s 0.5 (F3b)
  EXPECT_EQ(run(0.2), FlightState::Armed);
  EXPECT_EQ(fsm.reason(), "已降落");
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
  EXPECT_EQ(run(0.01), FlightState::Landing);  // F1: tay cầm phải có lại liên tục link_regain_s
  EXPECT_EQ(run(p.link_regain_s), FlightState::Flying);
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
  EXPECT_EQ(fsm.reason(), "自動上鎖");
}

// ---- TC2: điều kiện ARM, mỗi lần thiếu đúng một điều kiện ----

TEST_F(TC2_Arm, RefusedWhenLinkLost) {
  in.pilot.link_ok = false;
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
}

TEST_F(TC2_Arm, RefusedWhenLoopFault) {
  in.loop_fault = true;
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
}

TEST_F(TC2_Arm, RefusedWhenEscNotReady) {
  in.esc.ready = false;
  set_why(in.esc, "M2 (node 66) mất esc.Status");
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
  EXPECT_NE(fsm.reason().find("M2 (node 66) mất esc.Status"), std::string::npos) << fsm.reason();
}

TEST_F(TC2_Arm, RefusedWhenBatteryBelow11V) {
  in.esc.battery_v = p.arm_battery_min_v - 1.0;
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
  EXPECT_NE(fsm.reason().find("pin"), std::string::npos) << fsm.reason();
}

TEST_F(TC2_Arm, GoesToStartingNextCycleAfterGesture) {
  in.esc.spinning = false;
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(0.9), FlightState::Disarmed);
  EXPECT_EQ(run(0.11), FlightState::Starting) << fsm.reason();
}

// Thiếu đúng một điều kiện → vẫn DISARMED, lý do khác nhau cho từng điều kiện.
TEST_F(TC2_Arm, ReasonNamesEachMissingCondition) {
  struct Case { const char* name; void (*break_it)(Rig&); };
  const Case cases[] = {
      {"link", [](Rig& r) { r.in.pilot.link_ok = false; }},
      {"stick", [](Rig& r) { r.stick(0.3); }},
      {"tilt", [](Rig& r) { r.in.attitude.roll = deg2rad(20); }},
      {"imu", [](Rig& r) { r.in.imu_fault = true; }},
      {"loop", [](Rig& r) { r.in.loop_fault = true; }},
      {"gyro", [](Rig& r) { r.in.gyro_calibrated = false; }},
      {"alt", [](Rig& r) { r.in.alt.valid = false; }},
      {"esc", [](Rig& r) { r.in.esc.ready = false; }},
      {"battery", [](Rig& r) { r.in.esc.battery_v = 10; }},
  };
  std::set<std::string> reasons;
  for (const Case& c : cases) {
    Rig r;
    c.break_it(r);
    r.in.pilot.arm_combo = true;
    EXPECT_EQ(r.run(1.5), FlightState::Disarmed) << c.name;
    EXPECT_FALSE(r.fsm.reason().empty()) << c.name;
    EXPECT_TRUE(reasons.insert(r.fsm.reason()).second) << c.name << " trùng lý do: " << r.fsm.reason();
    // Bỏ lỗi, thả rồi giữ lại cử chỉ: ARM được (không có điều kiện thứ hai bị kẹt).
    r.in = Rig().in;
    r.in.t = 10;
    r.run(0.01);  // thả cử chỉ cũ
    r.in.pilot.arm_combo = true;
    r.run(1.1);
    EXPECT_NE(r.fsm.state(), FlightState::Disarmed) << c.name << ": " << r.fsm.reason();
  }
}

// ---- TC3: STARTING ----

TEST_F(TC3_Starting, ArmedWhenSpinning) {
  start();
  EXPECT_EQ(run(1.0), FlightState::Starting);
  in.esc.spinning = true;
  EXPECT_EQ(run(0.01), FlightState::Armed) << fsm.reason();
}

TEST_F(TC3_Starting, FaultAfter3sNamesEsc) {
  in.esc.spinning = false;
  set_why(in.esc, "M1 (node 69) ga 0% lệch lệnh");
  in.pilot.arm_combo = true;
  run(1.1);
  in.pilot.arm_combo = false;
  ASSERT_EQ(fsm.state(), FlightState::Starting);  // vào STARTING ~0.1 s trước đây
  EXPECT_EQ(run(p.esc_start_timeout_s - 0.2), FlightState::Starting);
  EXPECT_EQ(run(0.2), FlightState::Fault);
  EXPECT_NE(fsm.reason().find("M1 (node 69)"), std::string::npos) << fsm.reason();
}

TEST_F(TC3_Starting, FaultWhenEscNotReady) {
  start();
  in.esc.ready = false;
  EXPECT_EQ(run(0.01), FlightState::Fault);
}

TEST_F(TC3_Starting, FaultOnImuLoopOrTilt) {
  for (int k = 0; k < 3; ++k) {
    Rig r;
    r.in.esc.spinning = false;
    r.in.pilot.arm_combo = true;
    r.run(1.1);
    r.in.pilot.arm_combo = false;
    ASSERT_EQ(r.fsm.state(), FlightState::Starting);
    if (k == 0) r.in.imu_fault = true;
    if (k == 1) r.in.loop_fault = true;
    if (k == 2) r.in.attitude.roll = deg2rad(65);
    EXPECT_EQ(r.run(0.2), FlightState::Fault) << k;
  }
}

TEST_F(TC3_Starting, DisarmedOnKillGestureOrLinkLoss) {
  start();
  in.pilot.kill = true;
  EXPECT_EQ(run(0.01), FlightState::Disarmed);
  in.pilot.kill = false;
  run(0.1);

  start();
  in.pilot.arm_combo = true;  // cử chỉ lần hai
  EXPECT_EQ(run(1.1), FlightState::Disarmed);
  in.pilot.arm_combo = false;
  run(0.1);

  start();
  in.pilot.link_ok = false;
  EXPECT_EQ(run(p.pilot_timeout_s - 0.1), FlightState::Starting);
  EXPECT_EQ(run(0.2), FlightState::Disarmed);
}

TEST_F(TC3_Starting, ImuFaultOrStallDuringStartingFaults) {
  start();
  in.cycle_s = p.loop_stall_s;
  EXPECT_EQ(run(0.01), FlightState::Fault);
}

// ---- TC4: ARMED ----

TEST_F(TC3_Starting, EscProblemOrStallWhileArmedFaults) {
  arm();
  in.esc.stalled = true;
  EXPECT_EQ(run(0.01), FlightState::Fault);
}

// ---- TC6: hạ cánh (FSM) ----

TEST_F(TC6_Landing, LandedGoesArmedThenAutoDisarm5s) {
  take_off();
  stick(-0.5);
  in.alt = {0.05, 0.0, true};
  EXPECT_EQ(run(p.land_time_s - 0.1), FlightState::Flying);
  EXPECT_EQ(run(0.2), FlightState::Armed);
  stick(0.0);
  EXPECT_EQ(run(p.auto_disarm_s - 0.2), FlightState::Armed);
  EXPECT_EQ(run(0.4), FlightState::Disarmed);
}

TEST_F(TC6_Landing, GestureDisarmsWhenArmed) {
  arm();
  in.pilot.arm_combo = true;
  run(0.1);
  in.pilot.arm_combo = false;
  run(0.1);
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.1), FlightState::Disarmed);
}

TEST_F(TC6_Landing, DeadlineDoesNotCutMotorsInAir) {
  take_off();
  in.pilot.link_ok = false;
  run(0.6);
  ASSERT_EQ(fsm.state(), FlightState::Landing);
  EXPECT_EQ(run(30.0), FlightState::Landing);  // gấp nhiều lần hạn (5 s), vẫn ở trên không
  EXPECT_TRUE(fsm.landing_expired());
  in.alt = {0.05, 0.0, true};  // chạm đất: DISARM theo nhận chạm
  EXPECT_EQ(run(p.land_time_s + 0.1), FlightState::Disarmed);
}

TEST_F(TC6_Landing, CauseEscBatteryCannotBeOverridden) {
  for (int k = 0; k < 2; ++k) {
    Rig r;
    r.take_off();
    if (k == 0) r.in.esc.ready = false;
    if (k == 1) r.in.esc.battery_v = r.p.battery_land_v;
    r.run(r.p.battery_land_s + 0.1);
    ASSERT_EQ(r.fsm.state(), FlightState::Landing) << k;
    EXPECT_EQ(r.fsm.landing_cause(), k == 0 ? LandingCause::Esc : LandingCause::Battery);
    r.in.esc = EscSummary::healthy();  // nguyên nhân hết
    r.stick(0.8);
    EXPECT_EQ(r.run(2.0), FlightState::Landing) << "cause " << k << " không cho lấy lại";
  }
}

TEST_F(TC6_Landing, DeadlineNotExtended) {
  take_off();  // 1 m: hạn = 1 / 0.4 + 3 = 5.5 s
  in.pilot.link_ok = false;
  run(0.6);
  ASSERT_EQ(fsm.state(), FlightState::Landing);
  in.alt = {3.0, 0.0, true};  // độ cao ước lượng nhảy lên: hạn không dài thêm
  in.esc.ready = false;       // đổi nguyên nhân cũng không đẩy lùi hạn
  run(5.5);
  EXPECT_TRUE(fsm.landing_expired());
}

TEST_F(TC6_Landing, LinkBackAllowsRetake) {
  take_off();
  in.pilot.link_ok = false;
  run(0.6);
  ASSERT_EQ(fsm.state(), FlightState::Landing);
  ASSERT_EQ(fsm.landing_cause(), LandingCause::LinkLost);
  in.pilot.link_ok = true;
  stick(0.3);
  EXPECT_EQ(run(p.link_regain_s - 0.1), FlightState::Landing);
  EXPECT_EQ(run(0.2), FlightState::Flying);
}

// ---- AT2: KILL ở mọi trạng thái (cả ALT_MANUAL, BLIND_LANDING) ----

TEST_F(AT2_Kill, FromEveryState) {
  const FlightState all[] = {FlightState::Disarmed, FlightState::Starting,  FlightState::Armed,
                             FlightState::Flying,   FlightState::Landing,   FlightState::Fault,
                             FlightState::AltManual, FlightState::BlindLanding};
  for (FlightState target : all) {
    Rig r;
    switch (target) {
      case FlightState::Starting: r.start(); break;
      case FlightState::Armed: r.arm(); break;
      case FlightState::Flying: r.take_off(); break;
      case FlightState::Landing: r.take_off(); r.in.pilot.link_ok = false; r.run(0.6); r.in.pilot.link_ok = true; break;
      case FlightState::Fault: r.take_off(); r.in.imu_fault = true; r.run(0.01); break;
      case FlightState::AltManual: r.take_off(); r.in.alt.valid = false; r.run(0.01); break;
      case FlightState::BlindLanding:
        // Mất cả ToF lẫn tay cầm; KILL đến cùng chu kỳ tay cầm vừa có lại (trước khi về ALT_MANUAL).
        r.take_off(); r.in.alt.valid = false; r.in.pilot.link_ok = false; r.run(0.6); r.in.pilot.link_ok = true; break;
      case FlightState::Disarmed: break;
    }
    ASSERT_EQ(r.fsm.state(), target) << to_string(target);
    r.in.pilot.kill = true;
    EXPECT_EQ(r.run(0.005), FlightState::Disarmed) << to_string(target);
    EXPECT_EQ(r.fsm.reason(), "KILL") << to_string(target);
  }
}

// ---- AT3: mất tay cầm ----

TEST_F(AT3_Link, LinkLostOnGroundDisarms) {
  arm();
  in.pilot.link_ok = false;
  EXPECT_EQ(run(p.pilot_timeout_s - 0.1), FlightState::Armed);
  EXPECT_EQ(run(0.2), FlightState::Disarmed);
}

TEST_F(AT3_Link, LinkLostInFlightLands) {
  take_off();
  in.pilot.link_ok = false;
  EXPECT_EQ(run(p.pilot_timeout_s - 0.1), FlightState::Flying);
  EXPECT_EQ(run(0.2), FlightState::Landing);
  EXPECT_EQ(fsm.landing_cause(), LandingCause::LinkLost);
}

TEST_F(AT3_Link, LinkBackAllowsRetake) {
  take_off();
  in.pilot.link_ok = false;
  run(0.6);
  in.pilot.link_ok = true;
  stick(0.5);
  EXPECT_EQ(run(p.link_regain_s + 0.1), FlightState::Flying);
}

// ---- AT5: ESC ----

TEST_F(AT5_Esc, EscProblemOnGroundFaults) {
  arm();
  in.esc.ready = false;
  set_why(in.esc, "M3 (node 67) mất esc.Status");
  EXPECT_EQ(run(0.01), FlightState::Fault);
  EXPECT_NE(fsm.reason().find("M3 (node 67)"), std::string::npos) << fsm.reason();
}

TEST_F(AT5_Esc, StalledMotorOnGroundFaults) {
  arm();
  in.esc.stalled = true;
  EXPECT_EQ(run(0.01), FlightState::Fault);
}

TEST_F(AT5_Esc, EscProblemInFlightLandsAndNamesEsc) {
  take_off();
  in.esc.ready = false;
  set_why(in.esc, "M3 (node 67) mất esc.Status");
  EXPECT_EQ(run(0.01), FlightState::Landing);
  EXPECT_NE(fsm.reason().find("M3 (node 67)"), std::string::npos) << fsm.reason();
  EXPECT_EQ(fsm.landing_cause(), LandingCause::Esc);
}

TEST_F(AT5_Esc, StalledMotorInFlightLands) {
  take_off();
  in.esc.stalled = true;
  EXPECT_EQ(run(0.01), FlightState::Landing);
  EXPECT_EQ(fsm.landing_cause(), LandingCause::Esc);
}

TEST_F(AT5_Esc, EscFailureDuringLinkLossLandingUpgradesCause) {
  take_off();
  in.pilot.link_ok = false;
  run(0.6);
  ASSERT_EQ(fsm.landing_cause(), LandingCause::LinkLost);
  in.esc.stalled = true;
  run(0.01);
  EXPECT_EQ(fsm.state(), FlightState::Landing);
  EXPECT_EQ(fsm.landing_cause(), LandingCause::Esc);
}

TEST_F(AT5_Esc, DefaultEscSummaryIsNotHealthy) {
  FsmInput blank;  // không ai điền esc: không được coi là khỏe
  EXPECT_FALSE(blank.esc.ready);
}

// ---- AT6: lỗi IMU / vòng / NaN ----

TEST_F(AT6_Fault, ImuFaultWhileFlying) {
  take_off();
  in.imu_fault = true;
  EXPECT_EQ(run(0.005), FlightState::Fault);
}

TEST_F(AT6_Fault, LoopFaultWhileArmed) {
  arm();
  in.loop_fault = true;
  EXPECT_EQ(run(0.005), FlightState::Fault);
}

TEST_F(AT6_Fault, LoopStallFaultsWhenMotorsRunning) {
  take_off();
  in.cycle_s = p.loop_stall_s - 0.001;
  EXPECT_EQ(run(0.01), FlightState::Flying);
  in.cycle_s = p.loop_stall_s;
  EXPECT_EQ(run(0.005), FlightState::Fault);
}

TEST_F(AT6_Fault, LoopStallIgnoredWhenMotorsOff) {
  in.cycle_s = 1.0;
  EXPECT_EQ(run(0.1), FlightState::Disarmed);
}

TEST_F(AT6_Fault, NonFiniteCommandFaultsFromEveryMotorsOnState) {
  take_off();
  in.cmd_fault = true;
  EXPECT_EQ(run(0.005), FlightState::Fault);
  Rig r;
  r.arm();
  r.in.cmd_fault = true;
  EXPECT_EQ(r.run(0.005), FlightState::Fault);
  Rig q;
  q.take_off();
  q.in.pilot.link_ok = false;
  q.run(0.6);
  ASSERT_EQ(q.fsm.state(), FlightState::Landing);
  q.in.cmd_fault = true;
  EXPECT_EQ(q.run(0.005), FlightState::Fault);
}

TEST_F(AT6_Fault, TiltFaultNeedsDuration) {
  take_off();
  in.attitude.roll = deg2rad(65);
  EXPECT_EQ(run(0.05), FlightState::Flying);
  EXPECT_EQ(run(0.1), FlightState::Fault);
}

// ---- AT8: pin (ESC báo phần nguyên: floor(V thật)) ----

TEST_F(AT8_Battery, ArmRefusedBelow11V) {
  in.esc.battery_v = 10;  // V thật ∈ [10, 11)
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
  in.pilot.arm_combo = false;
  run(0.01);
  in.esc.battery_v = 11;  // V thật ≥ 11.0
  in.pilot.arm_combo = true;
  EXPECT_NE(run(1.2), FlightState::Disarmed) << fsm.reason();
}

TEST_F(AT8_Battery, BatteryLowLandsAfter2s) {
  take_off();
  in.esc.battery_v = 9;  // V thật < 10.0
  EXPECT_EQ(run(p.battery_land_s - 0.1), FlightState::Flying);
  EXPECT_TRUE(fsm.battery_low());
  EXPECT_EQ(run(0.2), FlightState::Landing);
  EXPECT_EQ(fsm.landing_cause(), LandingCause::Battery);
  EXPECT_NE(fsm.reason().find("pin"), std::string::npos) << fsm.reason();
}

TEST_F(AT8_Battery, BoundaryNine_Ten_Eleven) {
  for (double v : {9.0, 10.0, 11.0}) {
    Rig r;
    r.take_off();
    r.in.esc.battery_v = v;
    const FlightState expect = v <= r.p.battery_land_v ? FlightState::Landing : FlightState::Flying;
    EXPECT_EQ(r.run(r.p.battery_land_s + 0.2), expect) << "V = " << v;
  }
}

TEST_F(AT8_Battery, DipShorterThan2sResets) {
  take_off();
  in.esc.battery_v = 9;
  run(1.5);
  in.esc.battery_v = 10;
  run(0.1);
  EXPECT_FALSE(fsm.battery_low());
  in.esc.battery_v = 9;
  EXPECT_EQ(run(1.5), FlightState::Flying);
}

// ---- AT9: bench_mode ----

TEST_F(AT9_Bench, BenchModeForbidsFlying) {
  Rig r(/*bench=*/true);
  r.arm();
  r.stick(0.9);
  EXPECT_EQ(r.run(2.0), FlightState::Armed);
}

TEST_F(AT9_Bench, BenchModeStillWalksStartingToArmedToDisarmed) {
  Rig r(true);
  r.start();
  r.in.esc.spinning = true;
  EXPECT_EQ(r.run(0.01), FlightState::Armed);
  EXPECT_EQ(r.run(r.p.auto_disarm_s + 0.1), FlightState::Disarmed);
}

TEST_F(AT9_Bench, DefaultOptionsAreBench) {
  EXPECT_TRUE(FlightStateMachine::Options{}.bench);
}

// ---- TC2 (thêm ở M7): f_bias quá cũ, chưa đo hover (§18.2, §21.2) ----

TEST_F(TC2_Arm, FBiasStale) {
  in.f_bias_age_s = p.f_bias_max_age_s + 1;
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
  EXPECT_NE(fsm.reason().find("f_bias"), std::string::npos) << fsm.reason();
  in.f_bias_age_s = INFINITY;  // chưa từng đo
  in.pilot.arm_combo = false;
  run(0.01);
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
}

TEST_F(TC2_Arm, HoverNotMeasured) {
  // Drone thật (main_pi): chưa có hover_tether, không tether_mode, không bench → từ chối.
  Rig r(/*bench=*/false, /*hover_known_required=*/true);
  r.in.pilot.arm_combo = true;
  EXPECT_EQ(r.run(1.5), FlightState::Disarmed);
  EXPECT_NE(r.fsm.reason().find("chưa đo hover"), std::string::npos) << r.fsm.reason();
  // Mỗi lối mở: tether_mode = 1, hover_tether > 0, bench.
  for (int k = 0; k < 3; ++k) {
    Rig q(/*bench=*/k == 2, true);
    if (k == 0) q.p.tether_mode = 1;
    if (k == 1) q.p.hover_tether = 0.36;
    q.in.pilot.arm_combo = true;
    q.run(1.1);
    q.in.pilot.arm_combo = false;
    EXPECT_EQ(q.run(0.01), FlightState::Armed) << k << ": " << q.fsm.reason();
  }
  // Sim (hover_known_required = false) không bị chặn.
  Rig sim;
  sim.arm();
}

// ---- TC4: cổng rung ARMED → FLYING (§18.3, §19.7) ----

TEST_F(TC4_Armed, TakeoffNeedsStickAndAlt) {
  arm();
  run(p.vib_measure_s);
  stick(p.takeoff_stick);  // đúng 0.5: chưa đủ (cần > 0.5)
  EXPECT_EQ(run(0.2), FlightState::Armed);
  in.alt.valid = false;  // cần đủ nhưng không có độ cao
  stick(0.8);
  EXPECT_EQ(run(0.2), FlightState::Armed);
  in.alt.valid = true;
  EXPECT_EQ(run(0.01), FlightState::Flying);
}

TEST_F(TC4_Armed, RefusesFlyBeforeVibMeasured) {
  arm();
  stick(0.8);
  EXPECT_EQ(run(p.vib_measure_s - 0.1), FlightState::Armed);
  EXPECT_NE(fsm.reason().find("chưa đo rung"), std::string::npos) << fsm.reason();
  EXPECT_EQ(run(0.2), FlightState::Flying);  // giữ cần: đủ thời gian đo thì cất cánh
}

TEST_F(TC4_Armed, RefusesFlyWhenVibHigh) {
  arm();
  run(p.vib_measure_s);
  in.vib_sigma = p.vib_max + 0.1;
  stick(0.8);
  EXPECT_EQ(run(0.5), FlightState::Armed);
  EXPECT_NE(fsm.reason().find("rung lớn"), std::string::npos) << fsm.reason();
  in.vib_sigma = NAN;  // không đo được = không cho bay
  EXPECT_EQ(run(0.1), FlightState::Armed);
  EXPECT_EQ(run(p.auto_disarm_s), FlightState::Disarmed) << "đồng hồ tự DISARM vẫn chạy";
}

// ---- AT4 (TẠM, §15.1, §16.6, §17.7, §18.7, §19.3): ALT_MANUAL, BLIND_LANDING ----

TEST_F(AT4_Fsm, AltLostInFlightGoesAltManual) {
  take_off();
  in.alt.valid = false;  // AltEstimate.valid = false đã là "mất > 0.3 s" (range_timeout_s)
  EXPECT_EQ(run(0.005), FlightState::AltManual);
  EXPECT_EQ(run(30.0), FlightState::AltManual) << "không hạn thời gian, không tự tắt motor";
}

TEST_F(AT4_Fsm, NoAltNoArm) {
  in.alt.valid = false;
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(1.5), FlightState::Disarmed);
}

TEST_F(AT4_Fsm, AltManualBackToFlyingAfter0p3sTof) {
  take_off();
  in.alt.valid = false;
  run(0.01);
  ASSERT_EQ(fsm.state(), FlightState::AltManual);
  in.alt = {0.5, -0.2, true};
  in.tof_frames = 1;
  EXPECT_EQ(run(p.tof_regain_s - 0.05), FlightState::AltManual);
  EXPECT_EQ(run(0.1), FlightState::Flying);
}

TEST_F(AT4_Fsm, AltManualRegainLowUses3Frames) {
  take_off();
  in.alt.valid = false;
  run(0.01);
  in.alt = {0.15, -0.6, true};  // dưới slow_zone_m
  in.tof_frames = p.tof_regain_frames_low - 1;
  EXPECT_EQ(run(0.01), FlightState::AltManual);
  in.tof_frames = p.tof_regain_frames_low;
  EXPECT_EQ(run(0.005), FlightState::Flying);
}

TEST_F(AT4_Fsm, AltManualLinkLostToBlind) {
  take_off();
  in.alt.valid = false;
  run(0.01);
  in.pilot.link_ok = false;
  EXPECT_EQ(run(p.pilot_timeout_s - 0.05), FlightState::AltManual);
  EXPECT_EQ(run(0.1), FlightState::BlindLanding);
}

TEST_F(AT4_Fsm, FlyingLostBothGoesBlind) {
  take_off();
  in.pilot.link_ok = false;
  run(p.pilot_timeout_s + 0.01);  // LANDING vì mất tay cầm
  ASSERT_EQ(fsm.state(), FlightState::Landing);
  in.alt.valid = false;
  EXPECT_EQ(run(0.005), FlightState::BlindLanding);
}

TEST_F(AT4_Fsm, BlindLinkBackToAltManual) {
  take_off();
  in.alt.valid = false;
  in.pilot.link_ok = false;
  run(0.6);
  ASSERT_EQ(fsm.state(), FlightState::BlindLanding);
  in.pilot.link_ok = true;
  EXPECT_EQ(run(p.link_regain_s - 0.05), FlightState::BlindLanding);
  EXPECT_EQ(run(0.1), FlightState::AltManual);
}

TEST_F(AT4_Fsm, BlindToLandingOnTof) {
  take_off();
  in.alt.valid = false;
  in.pilot.link_ok = false;
  run(0.6);
  ASSERT_EQ(fsm.state(), FlightState::BlindLanding);
  in.alt = {0.5, -0.5, true};
  in.tof_frames = 1;
  EXPECT_EQ(run(p.tof_regain_s - 0.05), FlightState::BlindLanding);
  EXPECT_EQ(run(0.1), FlightState::Landing);
  EXPECT_EQ(fsm.landing_cause(), LandingCause::LinkLost);
}

TEST_F(AT4_Fsm, LandingAltLostGoesAltManualOrBlind) {
  for (int link = 0; link < 2; ++link) {
    Rig r;
    r.take_off();
    r.in.esc.battery_v = r.p.battery_land_v;  // LANDING vì pin, còn tay cầm
    r.run(r.p.battery_land_s + 0.1);
    ASSERT_EQ(r.fsm.state(), FlightState::Landing);
    if (!link) r.in.pilot.link_ok = false;
    r.run(r.p.pilot_timeout_s + 0.01);
    r.in.alt.valid = false;
    EXPECT_EQ(r.run(0.005), link ? FlightState::AltManual : FlightState::BlindLanding);
    EXPECT_EQ(r.fsm.landing_cause(), LandingCause::Battery) << "nguyên nhân giữ nguyên";
    // ToF có lại: cause pin → LANDING, không FLYING.
    r.in.alt = {0.5, -0.3, true};
    r.in.tof_frames = 10;
    r.in.pilot.link_ok = true;
    EXPECT_EQ(r.run(r.p.tof_regain_s + 0.05), FlightState::Landing);
  }
}

TEST_F(AT4_Fsm, EscCauseInsideFallbackSetsCauseAndDisarmsOnTouch) {
  take_off();
  in.alt.valid = false;
  run(0.01);
  ASSERT_EQ(fsm.state(), FlightState::AltManual);
  in.esc.ready = false;
  EXPECT_EQ(run(0.1), FlightState::AltManual) << "đã chỉ hạ được: không đổi trạng thái";
  EXPECT_EQ(fsm.landing_cause(), LandingCause::Esc);
  in.touchdown = true;
  EXPECT_EQ(run(0.005), FlightState::Disarmed) << "cause ESC: chạm đất → DISARMED (§17.7)";
}

TEST_F(AT4_Fsm, AltManualTouchdownGoesArmedBlindDisarms) {
  take_off();
  in.alt.valid = false;
  run(0.01);
  in.touchdown = true;
  EXPECT_EQ(run(0.005), FlightState::Armed);
  EXPECT_EQ(run(p.auto_disarm_s + 0.1), FlightState::Disarmed);
  Rig r;
  r.take_off();
  r.in.alt.valid = false;
  r.in.pilot.link_ok = false;
  r.run(0.6);
  ASSERT_EQ(r.fsm.state(), FlightState::BlindLanding);
  r.in.touchdown = true;
  EXPECT_EQ(r.run(0.005), FlightState::Disarmed);
}

TEST_F(AT4_Fsm, GestureIgnored) {
  take_off();
  in.alt.valid = false;
  run(0.01);
  in.pilot.arm_combo = true;
  EXPECT_EQ(run(2.0), FlightState::AltManual) << "L2 + R2 bỏ qua trong ALT_MANUAL (§19.3)";
}

TEST_F(AT4_Fsm, FallbackFaultsOnImu) {
  take_off();
  in.alt.valid = false;
  run(0.01);
  in.imu_fault = true;
  EXPECT_EQ(run(0.005), FlightState::Fault);
}

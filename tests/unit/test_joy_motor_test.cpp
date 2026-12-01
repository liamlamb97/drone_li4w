#include <gtest/gtest.h>

#include "app/joy_motor_test.hpp"
#include "hal/linux/dronecan_protocol.hpp"

using namespace drone;

namespace {

class Joy : public ::testing::Test {
 protected:
  Params p;
  JoyMotorTest joy{p, 3000};
  RawPilot raw;
  double t = 0;
  JoyMotorOut last;
  Joy() { raw.connected = true; }
  void press(int b, bool on) {
    if (on) raw.buttons |= (1u << b);
    else raw.buttons &= ~(1u << b);
  }
  // stick: -1 (đáy) .. 1 (đỉnh); trục climb lên = âm.
  void stick(double s) { raw.axes[p.axis_climb] = static_cast<int16_t>(-s * 32767); }
  JoyMotorOut run(double seconds) {
    const int n = std::max(1, static_cast<int>(seconds / 0.02 + 0.5));
    for (int i = 0; i < n; ++i) {
      t += 0.02;
      last = joy.update(raw, t);
    }
    return last;
  }
  // Mũi tên: ↑ M1, ↓ M2, ← M3, → M4 (đã ghi trên Pi).
  void dpad(int m) {
    raw.axes[kJoyAxisDpadV] = m == 0 ? -32767 : m == 1 ? 32767 : 0;
    raw.axes[kJoyAxisDpadH] = m == 2 ? -32767 : m == 3 ? 32767 : 0;
  }
  void select(int m) {
    dpad(m);
    run(0.02);
    raw.axes[kJoyAxisDpadV] = raw.axes[kJoyAxisDpadH] = 0;
    run(0.02);
  }
  void combo(double seconds) {
    press(p.button_arm_a, true);
    press(p.button_arm_b, true);
    run(seconds);
    press(p.button_arm_a, false);
    press(p.button_arm_b, false);
    run(0.02);
  }
  void arm(int m) {
    select(m);
    stick(-1);
    combo(1.1);
    ASSERT_TRUE(last.armed) << last.status;
  }
  int nonzero(const JoyMotorOut& o) {
    int n = 0;
    for (auto c : o.cmd) n += c != 0;
    return n;
  }
};

}  // namespace

TEST_F(Joy, NothingSpinsBeforeArm) {
  select(1);
  stick(1.0);
  const auto o = run(0.5);
  EXPECT_EQ(nonzero(o), 0);
  EXPECT_FALSE(o.armed);
}

TEST_F(Joy, ArmNeedsFullOneSecondHold) {
  select(0);
  stick(-1);
  combo(0.9);
  EXPECT_FALSE(last.armed);
  combo(1.1);
  EXPECT_TRUE(last.armed);
}

TEST_F(Joy, ArmRefusedWithoutSelectionOrWithStickUp) {
  stick(-1);
  combo(1.1);
  EXPECT_FALSE(last.armed);
  select(2);
  stick(0.6);
  combo(1.1);
  EXPECT_FALSE(last.armed);
  EXPECT_NE(last.status.find("nửa dưới"), std::string::npos) << last.status;
}

TEST_F(Joy, AfterArmStickUpSpinsOnlySelected) {
  arm(2);
  EXPECT_EQ(nonzero(last), 0);  // cần ở đáy: ga 0
  stick(1.0);
  auto o = run(0.02);
  EXPECT_EQ(o.selected, 2);
  EXPECT_EQ(nonzero(o), 1);
  EXPECT_EQ(o.cmd[2], dronecan::rpm_to_raw_cmd(3000));
  stick(0.55);  // (0.55 − 0.1)/0.9 = 0.5 → 1000 + 0.5·2000
  EXPECT_EQ(run(0.02).cmd[2], dronecan::rpm_to_raw_cmd(2000));
}

TEST_F(Joy, SecondHoldDisarms) {
  arm(1);
  stick(1);
  ASSERT_EQ(nonzero(run(0.1)), 1);
  stick(-0.5);  // nửa dưới nhưng chưa tới đáy: chưa DISARM
  ASSERT_TRUE(run(0.1).armed);
  combo(1.1);
  EXPECT_FALSE(last.armed);
  EXPECT_EQ(nonzero(last), 0);
}

TEST_F(Joy, HoldingComboAfterArmDoesNotDisarm) {
  select(0);
  stick(-1);
  press(p.button_arm_a, true);
  press(p.button_arm_b, true);
  run(3.0);  // giữ lâu: chỉ ARM một lần
  EXPECT_TRUE(last.armed);
}

TEST_F(Joy, KillLatchesUntilAllReleased) {
  arm(3);
  stick(1);
  ASSERT_EQ(nonzero(run(0.1)), 1);
  press(p.button_kill, true);
  auto o = run(0.02);
  EXPECT_EQ(nonzero(o), 0);
  EXPECT_FALSE(o.armed);
  stick(-1);
  combo(1.1);  // L1 vẫn giữ: không ARM được
  EXPECT_FALSE(last.armed);
  press(p.button_kill, false);
  run(0.02);
  combo(1.1);
  EXPECT_TRUE(last.armed);
}

TEST_F(Joy, TripFromOutsideActsLikeKill) {
  arm(0);
  stick(1);
  ASSERT_EQ(nonzero(run(0.1)), 1);
  joy.trip("M1 ga % sai");
  auto o = run(0.02);
  EXPECT_EQ(nonzero(o), 0);
  EXPECT_FALSE(o.armed);
  EXPECT_NE(o.status.find("M1 ga % sai"), std::string::npos);
}

TEST_F(Joy, LostJoystickDisarms) {
  arm(0);
  stick(1);
  ASSERT_EQ(nonzero(run(0.1)), 1);
  raw.connected = false;
  auto o = run(0.02);
  EXPECT_EQ(nonzero(o), 0);
  EXPECT_FALSE(o.armed);
  raw.connected = true;
  EXPECT_FALSE(run(0.1).armed);  // có lại tay cầm: vẫn DISARMED
}

TEST_F(Joy, AutoDisarmAfterTenSecondsIdle) {
  arm(0);
  EXPECT_TRUE(run(kJoyAutoDisarmS - 0.5).armed);
  stick(0.3);
  run(0.1);
  stick(-0.5);  // ga 0 nhưng chưa tới đáy
  EXPECT_TRUE(run(kJoyAutoDisarmS - 0.5).armed);  // bộ đếm tính lại từ lúc ga về 0
  EXPECT_FALSE(run(1.0).armed);
}

TEST_F(Joy, PullingStickToBottomDisarmsOnlyAfterThrottleWasUsed) {
  arm(1);  // cần đang ở đáy lúc ARM: không được DISARM ngay
  EXPECT_TRUE(run(0.5).armed);
  stick(0.6);
  ASSERT_EQ(nonzero(run(0.1)), 1);
  stick(-1.0);
  const auto o = run(0.02);
  EXPECT_FALSE(o.armed);
  EXPECT_EQ(nonzero(o), 0);
  EXPECT_NE(o.status.find("cần trái xuống đáy"), std::string::npos) << o.status;
  // ARM lại phải làm cử chỉ L2 + R2 như bình thường.
  stick(0.6);
  EXPECT_FALSE(run(0.1).armed);
}

TEST_F(Joy, DpadSelectsMotorsInRecordedOrder) {
  for (int m = 0; m < 4; ++m) {
    select(m);
    EXPECT_EQ(last.selected, m);
  }
  press(0, true);  // nút tròn không còn chọn motor
  run(0.02);
  EXPECT_EQ(last.selected, 3);
}

TEST_F(Joy, CannotSwitchMotorWhileArmed) {
  arm(0);
  dpad(2);
  stick(1);
  const auto o = run(0.02);
  EXPECT_EQ(o.selected, 0);
  EXPECT_EQ(o.cmd[2], 0);
}

TEST_F(Joy, MaxRpmIsHardCapped) {
  JoyMotorTest wild(p, 99999);
  dpad(0);
  wild.update(raw, 0.0);
  dpad(-1);
  raw.buttons = (1u << p.button_arm_a) | (1u << p.button_arm_b);
  stick(-1);
  wild.update(raw, 0.1);
  wild.update(raw, 1.2);
  raw.buttons = 0;
  stick(1);
  EXPECT_EQ(wild.update(raw, 1.3).cmd[0], dronecan::rpm_to_raw_cmd(kJoyMaxRpmLimit));
}

TEST_F(Joy, ArmsWithStickCenteredAndIgnoresNoiseAroundCenter) {
  select(0);
  stick(0.0);  // cần trái tự về giữa (đọc trên Pi: axis 1 = 0 lúc để yên)
  combo(1.1);
  ASSERT_TRUE(last.armed) << last.status;
  stick(0.05);  // nhiễu / chạm nhẹ: trong vùng chết, không quay
  EXPECT_EQ(nonzero(run(0.1)), 0);
  stick(0.2);
  EXPECT_EQ(nonzero(run(0.02)), 1);
}

TEST_F(Joy, ArmRefusedReasonIsShown) {
  stick(0.0);
  combo(1.1);  // chưa chọn motor
  EXPECT_FALSE(last.armed);
  EXPECT_NE(last.status.find("chưa chọn motor"), std::string::npos) << last.status;
}

TEST_F(Joy, R1SelectsAllFourWithOneThrottle) {
  stick(0);
  press(kJoyButtonAll, true);
  run(0.02);
  press(kJoyButtonAll, false);
  run(0.02);
  EXPECT_EQ(last.selected, kJoyAll);
  combo(1.1);
  ASSERT_TRUE(last.armed) << last.status;
  EXPECT_EQ(nonzero(last), 0);  // cần ở giữa: chưa quay
  stick(1.0);
  const auto o = run(0.02);
  EXPECT_EQ(nonzero(o), 4);
  for (auto c : o.cmd) EXPECT_EQ(c, dronecan::rpm_to_raw_cmd(3000));
  stick(-1.0);
  EXPECT_FALSE(run(0.02).armed);  // kéo xuống đáy: DISARM cả 4
  EXPECT_EQ(nonzero(last), 0);
}

TEST_F(Joy, CannotSwitchToAllWhileArmed) {
  arm(1);
  press(kJoyButtonAll, true);
  stick(1.0);
  const auto o = run(0.02);
  EXPECT_EQ(o.selected, 1);
  EXPECT_EQ(nonzero(o), 1);
}

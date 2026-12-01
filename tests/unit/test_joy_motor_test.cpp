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
  Joy() { raw.connected = true; }
  void press(int b, bool on) {
    if (on) raw.buttons |= (1u << b);
    else raw.buttons &= ~(1u << b);
  }
  // stick: -1 (đáy) .. 1 (đỉnh); trục climb lên = âm.
  void stick(double s) { raw.axes[p.axis_climb] = static_cast<int16_t>(-s * 32767); }
  JoyMotorOut step() { return joy.update(raw); }
  void select(int m) {
    press(m, true);
    step();
    press(m, false);
    step();
  }
  int nonzero(const JoyMotorOut& o) {
    int n = 0;
    for (auto c : o.cmd) n += c != 0;
    return n;
  }
};

}  // namespace

TEST_F(Joy, NothingSpinsWithoutSelectionOrR2) {
  stick(1.0);
  EXPECT_EQ(nonzero(step()), 0);
  select(1);
  stick(1.0);
  const auto o = step();
  EXPECT_EQ(nonzero(o), 0);
  EXPECT_FALSE(o.armed);
}

TEST_F(Joy, HoldR2WithStickLowThenRaiseSpinsOnlySelected) {
  select(2);
  stick(-1.0);
  press(p.button_arm_b, true);
  auto o = step();
  EXPECT_TRUE(o.armed);
  EXPECT_EQ(nonzero(o), 0);  // cần ở đáy: ga 0
  stick(1.0);
  o = step();
  EXPECT_EQ(o.selected, 2);
  EXPECT_EQ(nonzero(o), 1);
  EXPECT_EQ(o.cmd[2], dronecan::rpm_to_raw_cmd(3000));
  stick(0.5);  // nửa đường nửa trên: 1000 + 0.5·2000
  EXPECT_EQ(step().cmd[2], dronecan::rpm_to_raw_cmd(2000));
}

TEST_F(Joy, R2PressedWithStickHighDoesNotStartUntilRepressedLow) {
  select(0);
  stick(0.8);
  press(p.button_arm_b, true);
  auto o = step();
  EXPECT_FALSE(o.armed);
  EXPECT_EQ(nonzero(o), 0);
  stick(-1.0);
  EXPECT_FALSE(step().armed);  // vẫn giữ R2 từ lúc cao: phải thả ra bấm lại
  press(p.button_arm_b, false);
  step();
  press(p.button_arm_b, true);
  EXPECT_TRUE(step().armed);
}

TEST_F(Joy, ReleasingR2StopsImmediately) {
  select(1);
  stick(-1);
  press(p.button_arm_b, true);
  step();
  stick(1);
  ASSERT_EQ(nonzero(step()), 1);
  press(p.button_arm_b, false);
  const auto o = step();
  EXPECT_EQ(nonzero(o), 0);
  EXPECT_FALSE(o.armed);
}

TEST_F(Joy, KillLatchesUntilAllReleased) {
  select(3);
  stick(-1);
  press(p.button_arm_b, true);
  step();
  stick(1);
  ASSERT_EQ(nonzero(step()), 1);
  press(p.button_kill, true);
  auto o = step();
  EXPECT_EQ(nonzero(o), 0);
  EXPECT_FALSE(o.armed);
  press(p.button_kill, false);
  stick(-1);
  EXPECT_FALSE(step().armed);  // R2 vẫn giữ: còn khóa
  press(p.button_arm_b, false);
  step();
  press(p.button_arm_b, true);
  EXPECT_TRUE(step().armed);
}

TEST_F(Joy, TripFromOutsideActsLikeKill) {
  select(0);
  stick(-1);
  press(p.button_arm_b, true);
  step();
  stick(1);
  ASSERT_EQ(nonzero(step()), 1);
  joy.trip("M1 ga % sai");
  auto o = step();
  EXPECT_EQ(nonzero(o), 0);
  EXPECT_FALSE(o.armed);
  EXPECT_NE(o.status.find("M1 ga % sai"), std::string::npos);
}

TEST_F(Joy, LostJoystickStops) {
  select(0);
  stick(-1);
  press(p.button_arm_b, true);
  step();
  stick(1);
  ASSERT_EQ(nonzero(step()), 1);
  raw.connected = false;
  const auto o = step();
  EXPECT_EQ(nonzero(o), 0);
  EXPECT_FALSE(o.armed);
}

TEST_F(Joy, CannotSwitchMotorWhileHoldingR2) {
  select(0);
  stick(-1);
  press(p.button_arm_b, true);
  step();
  press(2, true);
  stick(1);
  const auto o = step();
  EXPECT_EQ(o.selected, 0);
  EXPECT_EQ(o.cmd[2], 0);
}

TEST_F(Joy, MaxRpmIsHardCapped) {
  JoyMotorTest wild(p, 99999);
  raw.buttons = 1u << 0;
  wild.update(raw);
  raw.buttons = 0;
  wild.update(raw);
  stick(-1);
  raw.buttons = 1u << p.button_arm_b;
  wild.update(raw);
  stick(1);
  EXPECT_EQ(wild.update(raw).cmd[0], dronecan::rpm_to_raw_cmd(kJoyMaxRpmLimit));
}

#include <gtest/gtest.h>

#include "core/pilot_mapper.hpp"
#include "hal/fake/scripted_pilot.hpp"

using namespace drone;

namespace {
RawPilot raw_from(const ScenarioRow& row, const Params& p) { return ScriptedPilot::to_raw(row, p); }
}  // namespace

TEST(PilotMapper, DeadbandAndScale) {
  EXPECT_EQ(PilotMapper::normalize(1000, 0.05), 0.0);  // 3% < 5%
  EXPECT_NEAR(PilotMapper::normalize(32767, 0.05), 1.0, 1e-12);
  EXPECT_NEAR(PilotMapper::normalize(-32767, 0.05), -1.0, 1e-12);
}

TEST(PilotMapper, LeftStickIsClimbCommandAndCentersToZero) {
  Params p;
  PilotMapper m(p);
  ScenarioRow r;
  r.ly = 1.0;  // đẩy hết lên
  PilotCmd c = m.update(raw_from(r, p));
  EXPECT_NEAR(c.climb, 1.0, 1e-9);
  EXPECT_TRUE(c.climb_active);
  r.ly = -1.0;
  EXPECT_NEAR(m.update(raw_from(r, p)).climb, -1.0, 1e-9);
  // Thả cần: về 0 ngay, không giữ giá trị cũ (lỗi đã gặp: thả cần mà ga vẫn 66%).
  c = m.update(raw_from(ScenarioRow{}, p));
  EXPECT_EQ(c.climb, 0.0);
  EXPECT_FALSE(c.climb_active);
}

TEST(PilotMapper, StickDirectionsMatchFrd) {
  Params p;
  PilotMapper m(p);
  ScenarioRow r;
  r.rx = 1.0;   // cần phải sang phải → roll + (nghiêng phải)
  r.lx = 1.0;   // cần trái sang phải → yaw rate + (quay phải), nếu yaw_sign = +1
  PilotCmd c = m.update(raw_from(r, p));
  EXPECT_NEAR(c.roll_sp, deg2rad(p.max_tilt_sp_deg), 1e-9);
  EXPECT_NEAR(c.yaw_rate_sp, deg2rad(p.max_yaw_rate_deg), 1e-9);
  r = ScenarioRow{};
  r.ry = 1.0;   // cần phải đẩy lên → pitch − (chúi mũi, bay tới)
  c = m.update(raw_from(r, p));
  EXPECT_NEAR(c.pitch_sp, -deg2rad(p.max_tilt_sp_deg), 1e-9);
}

TEST(PilotMapper, DiagonalStickLimitsTotalTilt) {
  Params p;
  PilotMapper m(p);
  ScenarioRow r;
  r.rx = -1.0;
  r.ry = -1.0;  // gạt chéo hết cỡ
  const PilotCmd c = m.update(raw_from(r, p));
  EXPECT_LE(tilt_of(Euler{c.roll_sp, c.pitch_sp, 0}), deg2rad(p.max_tilt_sp_deg) + 1e-9);
  EXPECT_LT(tilt_of(Euler{c.roll_sp, c.pitch_sp, 0}), deg2rad(p.range_max_tilt_deg));
  EXPECT_NEAR(c.roll_sp, -c.pitch_sp, 1e-12);  // giữ hướng chéo: trái + ngóc mũi
}

TEST(PilotMapper, ButtonsAndDisconnect) {
  Params p;
  PilotMapper m(p);
  ScenarioRow r;
  r.arm = true;
  r.kill = true;
  PilotCmd c = m.update(raw_from(r, p));
  EXPECT_TRUE(c.link_ok);
  EXPECT_TRUE(c.arm_combo);
  EXPECT_TRUE(c.kill);
  r.connected = false;
  c = m.update(raw_from(r, p));
  EXPECT_FALSE(c.link_ok);
  EXPECT_FALSE(c.kill);
  EXPECT_FALSE(c.arm_combo);
}

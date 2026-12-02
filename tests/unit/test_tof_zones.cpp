#include <gtest/gtest.h>

#include "hal/linux/tof_zones.hpp"

using namespace drone::tof;

namespace {

std::vector<Zone> grid(std::initializer_list<int> mm, uint8_t status = 5) {
  std::vector<Zone> z;
  for (int v : mm) z.push_back({static_cast<int16_t>(v), status, v > 0});
  while (z.size() < 16) z.push_back({0, 255, false});
  return z;
}

}  // namespace

TEST(TofZones, MedianOfValidZones) {
  // 16 vùng hợp lệ quanh 500 mm, một vùng nhìn trúng chân càng (60 mm), một vùng xa (2000 mm).
  auto z = grid({500, 502, 498, 501, 499, 503, 497, 500, 60, 2000, 500, 501, 499, 502, 498, 500});
  const auto r = range_from_zones(z, ZoneRule{});
  ASSERT_TRUE(r);
  EXPECT_NEAR(*r, 0.500, 0.0015);
}

TEST(TofZones, StatusOtherThan5Or9IsIgnored) {
  auto z = grid({800, 800, 800, 800, 100, 100, 100, 100, 100});
  for (int i = 4; i < 9; ++i) z[i].status = 4;  // không hợp lệ
  const auto r = range_from_zones(z, ZoneRule{});
  ASSERT_TRUE(r);
  EXPECT_NEAR(*r, 0.800, 1e-9);
  z[0].status = 9;  // 9 cũng hợp lệ
  EXPECT_TRUE(range_from_zones(z, ZoneRule{}));
}

TEST(TofZones, TooFewValidZonesFarAwayGivesNothing) {
  // Chỉ 2 vùng hợp lệ, ở 1.5 m: không đủ tin.
  EXPECT_FALSE(range_from_zones(grid({1500, 1510}), ZoneRule{}));
}

TEST(TofZones, FewZonesButAllNearGroundMeansStandingOnFloor) {
  // Đo 2026-12-02: đứng trên bàn, ~1/4 vùng hợp lệ, 4–18 mm.
  const auto r = range_from_zones(grid({12, 13, 14}), ZoneRule{});
  ASSERT_TRUE(r);
  EXPECT_NEAR(*r, 0.013, 1e-9);
}

TEST(TofZones, FewZonesMixedNearAndFarGivesNothing) {
  EXPECT_FALSE(range_from_zones(grid({13, 14, 900}), ZoneRule{}));
}

TEST(TofZones, NoValidZoneGivesNothing) {
  EXPECT_FALSE(range_from_zones(grid({}), ZoneRule{}));
}

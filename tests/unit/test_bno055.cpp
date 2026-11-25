#include <gtest/gtest.h>

#include "hal/linux/bno055_protocol.hpp"

using namespace drone;
using namespace drone::bno055;

namespace {

void put16(std::array<uint8_t, kSampleBytes>& b, int i, int16_t v) {
  const auto u = static_cast<uint16_t>(v);
  b[i] = static_cast<uint8_t>(u & 0xFF);
  b[i + 1] = static_cast<uint8_t>(u >> 8);
}

const AxisMap kFluToFrd = {1, -2, -3};

}  // namespace

TEST(Bno055, RequestFramesFollowDatasheet) {
  EXPECT_EQ(read_request(kRegAccData, 18), (std::array<uint8_t, 4>{0xAA, 0x01, 0x08, 18}));
  EXPECT_EQ(write_request(kRegOprMode, kModeAmg), (std::array<uint8_t, 5>{0xAA, 0x00, 0x3D, 1, 0x07}));
}

TEST(Bno055, AxisMapMustBeSignedPermutation) {
  EXPECT_TRUE(valid_axis_map({1, -2, -3}));
  EXPECT_TRUE(valid_axis_map({-2, 1, 3}));
  EXPECT_FALSE(valid_axis_map({1, 1, 3}));
  EXPECT_FALSE(valid_axis_map({0, 2, 3}));
  EXPECT_FALSE(valid_axis_map({1, 2, 4}));
}

TEST(Bno055, FlatChipGivesFrdGravityAndRates) {
  std::array<uint8_t, kSampleBytes> raw{};
  raw.fill(0x7F);              // phần mag: rác, phải bị bỏ qua
  put16(raw, 0, 0);
  put16(raw, 2, 0);
  put16(raw, 4, 981);          // chip nằm ngửa: +9.81 m/s² theo z chip (lên trên)
  put16(raw, 12, 900);         // +1 rad/s quanh x chip
  put16(raw, 14, -450);        // -0.5 rad/s quanh y chip
  put16(raw, 16, 90);          // +0.1 rad/s quanh z chip

  const ImuSample s = to_sample(raw, kFluToFrd, 1.5);
  EXPECT_DOUBLE_EQ(s.t, 1.5);
  EXPECT_NEAR(s.accel.x, 0.0, 1e-12);
  EXPECT_NEAR(s.accel.y, 0.0, 1e-12);
  EXPECT_NEAR(s.accel.z, -9.81, 1e-12);  // FRD đứng yên: (0, 0, -g), như types.hpp
  EXPECT_NEAR(s.gyro.x, 1.0, 1e-12);
  EXPECT_NEAR(s.gyro.y, 0.5, 1e-12);
  EXPECT_NEAR(s.gyro.z, -0.1, 1e-12);
}

TEST(Bno055, AxisMapReordersAxes) {
  std::array<uint8_t, kSampleBytes> raw{};
  put16(raw, 0, 100);   // x chip = 1 m/s²
  put16(raw, 2, 200);   // y chip = 2
  put16(raw, 4, 300);   // z chip = 3
  const ImuSample s = to_sample(raw, {-2, 1, 3}, 0);
  EXPECT_NEAR(s.accel.x, -2.0, 1e-12);
  EXPECT_NEAR(s.accel.y, 1.0, 1e-12);
  EXPECT_NEAR(s.accel.z, 3.0, 1e-12);
}

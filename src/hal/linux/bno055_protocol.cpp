#include "hal/linux/bno055_protocol.hpp"

#include <cstdlib>

namespace drone::bno055 {

namespace {

double le16(const std::array<uint8_t, kSampleBytes>& b, int i) {
  return static_cast<int16_t>(static_cast<uint16_t>(b[i] | (b[i + 1] << 8)));
}

Vec3 remap(double x, double y, double z, const AxisMap& m) {
  const double in[3] = {x, y, z};
  auto pick = [&](int a) { return (a < 0 ? -1.0 : 1.0) * in[std::abs(a) - 1]; };
  return {pick(m[0]), pick(m[1]), pick(m[2])};
}

}  // namespace

std::array<uint8_t, 4> read_request(uint8_t reg, uint8_t len) { return {kStart, kOpRead, reg, len}; }

std::array<uint8_t, 5> write_request(uint8_t reg, uint8_t value) {
  return {kStart, kOpWrite, reg, 1, value};
}

bool valid_axis_map(const AxisMap& m) {
  bool seen[3] = {false, false, false};
  for (int a : m) {
    const int k = std::abs(a);
    if (k < 1 || k > 3 || seen[k - 1]) return false;
    seen[k - 1] = true;
  }
  return true;
}

ImuSample to_sample(const std::array<uint8_t, kSampleBytes>& raw, const AxisMap& map, double t) {
  ImuSample s;
  s.t = t;
  s.accel = remap(le16(raw, 0) / kAccLsbPerMs2, le16(raw, 2) / kAccLsbPerMs2,
                  le16(raw, 4) / kAccLsbPerMs2, map);
  s.gyro = remap(le16(raw, 12) / kGyrLsbPerRads, le16(raw, 14) / kGyrLsbPerRads,
                 le16(raw, 16) / kGyrLsbPerRads, map);
  return s;
}

}  // namespace drone::bno055

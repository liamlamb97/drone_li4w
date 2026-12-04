#pragma once
// Đồ giả cho test chu trình đầy đủ: IMU/ToF/tay cầm giả chạy trên StepClock, đọc khung CAN đã gửi.
#include <array>
#include <functional>
#include <optional>
#include <vector>

#include "fake_esc_bus.hpp"
#include "hal/fake/scripted_pilot.hpp"

namespace drone::testing {

// IMU đứng yên 200 Hz; đồng hồ = thời gian mẫu. Có thể đặt hook chạy mỗi mẫu.
struct StepImu : ImuSource {
  StepClock& clk;
  std::function<void(double)> hook;
  explicit StepImu(StepClock& c) : clk(c) {}
  std::optional<ImuSample> wait_sample(double) override {
    clk.t += 0.005;
    if (hook) hook(clk.t);
    return ImuSample{clk.t, {}, {0, 0, -kGravity}};
  }
};

struct StepRange : RangeSource {
  StepClock& clk;
  const Params& p;
  double next = 0;
  StepRange(StepClock& c, const Params& pp) : clk(c), p(pp) {}
  std::optional<RangeSample> poll() override {
    if (clk.t + 1e-9 < next) return std::nullopt;
    next = clk.t + 0.02;
    return RangeSample{clk.t, p.range_offset_m};
  }
};

struct RowPilot : PilotInput {
  const Params& p;
  ScenarioRow row;
  explicit RowPilot(const Params& pp) : p(pp) {}
  RawPilot poll() override { return ScriptedPilot::to_raw(row, p); }
};

struct SentFrame {
  double t;
  uint16_t dtid;
  std::array<int, 4> raw{};
  uint8_t arming = 0;
};

inline std::vector<SentFrame> parse_sent(const std::vector<FakeEscBus::Sent>& log) {
  std::vector<SentFrame> out;
  for (const auto& s : log) {
    const auto& f = s.frame;
    SentFrame fr{s.t, static_cast<uint16_t>((f.id >> 8) & 0xFFFF), {}, 0};
    const std::vector<uint8_t> payload(f.data.begin(), f.data.begin() + (f.len - 1));
    if (fr.dtid == dronecan::kEscRawCommandDtid) {
      dronecan::BitReader r(payload);
      for (int& v : fr.raw) v = static_cast<int>(r.get_signed(14));
    } else if (fr.dtid == dronecan::kArmingStatusDtid) {
      fr.arming = payload[0];
    }
    out.push_back(fr);
  }
  return out;
}

inline bool all_raw_zero(const SentFrame& f) { return f.raw[0] == 0 && f.raw[1] == 0 && f.raw[2] == 0 && f.raw[3] == 0; }

}  // namespace drone::testing

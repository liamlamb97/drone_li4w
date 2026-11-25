#include "hal/linux/bno055_imu.hpp"

#include <cmath>
#include <cstdio>
#include <ctime>
#include <stdexcept>
#include <thread>

#include "hal/linux/linux_clock.hpp"

namespace drone {

namespace {

constexpr double kTxTimeout_s = 0.005;  // 24 byte ở 115200 ≈ 2.1 ms
// Chip bị tràn bộ nhận khi các byte yêu cầu đến liền nhau. Đo trên Pi (2026-11-23), cách
// giữa các byte tính từ lúc gửi: 0 µs → EE 07 (BUS_OVER_RUN) ~9%, 150 µs → 1/600,
// 200 µs → 0/1500 (mỗi lần đọc 18 byte ~3.6 ms). Vẫn thử lại phòng nhiễu đường dây.
constexpr double kByteGap_s = 200e-6;
constexpr int kReadAttempts = 3;

void sleep_s(double s) { std::this_thread::sleep_for(std::chrono::duration<double>(s)); }

void sleep_until_mono(double t) {
  timespec ts{};
  ts.tv_sec = static_cast<time_t>(std::floor(t));
  ts.tv_nsec = static_cast<long>((t - std::floor(t)) * 1e9);
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {}
}

}  // namespace

Bno055Imu::Bno055Imu(const std::string& port, const bno055::AxisMap& map, double period_s)
    : port_(port, 115200), map_(map), period_s_(period_s) {
  if (!bno055::valid_axis_map(map)) {
    throw std::runtime_error("imu_axis_x/y/z phải là hoán vị có dấu của 1, 2, 3");
  }
  configure();
  next_tick_ = mono_now();
}

bool Bno055Imu::read_regs(uint8_t reg, uint8_t* out, uint8_t len) {
  const auto req = bno055::read_request(reg, len);
  for (int attempt = 0; attempt < kReadAttempts; ++attempt) {
    if (attempt > 0) ++retries_;
    port_.flush_input();
    if (!port_.write_paced(req.data(), req.size(), kByteGap_s)) continue;
    uint8_t h[2];
    if (!port_.read_exact(h, 2, kTxTimeout_s)) {
      ++timeouts_;
      continue;
    }
    if (h[0] == bno055::kReadOk && h[1] == len) {
      if (port_.read_exact(out, len, kTxTimeout_s)) return true;
      ++timeouts_;
    } else if (h[0] == bno055::kStatus) {
      last_error_ = h[1];
      ++error_counts_[h[1]];
    } else {
      ++error_counts_[0];  // byte đầu lạ: mất đồng bộ
    }
  }
  return false;
}

bool Bno055Imu::write_reg(uint8_t reg, uint8_t value) {
  const auto req = bno055::write_request(reg, value);
  for (int attempt = 0; attempt < 3; ++attempt) {
    port_.flush_input();
    if (!port_.write_paced(req.data(), req.size(), kByteGap_s)) continue;
    uint8_t h[2];
    if (!port_.read_exact(h, 2, 0.05)) continue;
    if (h[0] == bno055::kStatus && h[1] == bno055::kWriteSuccess) return true;
    last_error_ = h[1];
    sleep_s(0.01);
  }
  return false;
}

void Bno055Imu::configure() {
  using namespace bno055;
  // Sau khi cấp nguồn chip cần ~650 ms; lần giao dịch đầu hay hỏng.
  uint8_t id = 0;
  bool found = false;
  for (int i = 0; i < 10 && !found; ++i) {
    found = read_regs(kRegChipId, &id, 1) && id == kChipId;
    if (!found) sleep_s(0.1);
  }
  if (!found) {
    throw std::runtime_error("không thấy BNO055 (CHIP_ID) trên UART. Kiểm tra dây TX/RX, nguồn, PS1 = 1");
  }
  auto must = [&](uint8_t reg, uint8_t v, const char* what) {
    if (!write_reg(reg, v)) {
      char code[16];
      std::snprintf(code, sizeof code, " (EE %02X)", last_error_);
      throw std::runtime_error(std::string("BNO055: ghi lỗi ") + what + code);
    }
  };
  must(kRegPageId, 0, "PAGE_ID");
  must(kRegOprMode, kModeConfig, "OPR_MODE=CONFIG");
  sleep_s(0.025);
  must(kRegPageId, 1, "PAGE_ID=1");
  must(kRegAccConfig, kAccConfig, "ACC_Config");
  must(kRegGyrConfig0, kGyrConfig0, "GYR_Config_0");
  must(kRegGyrConfig1, 0x00, "GYR_Config_1");
  must(kRegPageId, 0, "PAGE_ID=0");
  must(kRegUnitSel, kUnitsSi, "UNIT_SEL");
  must(kRegPwrMode, 0x00, "PWR_MODE");
  must(kRegOprMode, kModeAmg, "OPR_MODE=AMG");
  sleep_s(0.02);
  uint8_t mode = 0;
  if (!read_regs(kRegOprMode, &mode, 1) || (mode & 0x0F) != kModeAmg) {
    throw std::runtime_error("BNO055 không vào chế độ AMG");
  }
}

std::optional<ImuSample> Bno055Imu::wait_sample(double /*timeout_s*/) {
  // Mốc kế tiếp; nếu đã trễ hơn 1 chu kỳ (bị treo lâu) thì đặt lại mốc, không chạy bù.
  next_tick_ += period_s_;
  const double now = mono_now();
  if (next_tick_ < now - period_s_) next_tick_ = now;
  sleep_until_mono(next_tick_);

  const double start = mono_now();
  wake_late_s_ = start - next_tick_;
  std::array<uint8_t, bno055::kSampleBytes> raw{};
  const bool ok = read_regs(bno055::kRegAccData, raw.data(), bno055::kSampleBytes);
  const double end = mono_now();
  read_s_ = end - start;
  if (!ok) {
    ++failures_;
    return std::nullopt;
  }
  return bno055::to_sample(raw, map_, end);
}

}  // namespace drone

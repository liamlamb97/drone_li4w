#include "hal/linux/vl53l8cx_range.hpp"

#include <fcntl.h>
#include <linux/gpio.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <vector>

extern "C" {
#include "vl53l8cx_api.h"
}

namespace drone {

namespace {

constexpr uint16_t kAddr7 = 0x29;  // VL53L8CX_DEFAULT_I2C_ADDRESS 0x52 >> 1
constexpr uint32_t kChunk = 2048;  // chia nhỏ khung I2C; chip tự tăng địa chỉ thanh ghi
constexpr int kMaxConsecutiveErrors = 5;
constexpr double kSilenceS = 1.0;  // đang đo mà quá chừng này không có khung → khởi tạo lại

uint8_t i2c_write(void* h, uint16_t reg, uint8_t* data, uint32_t size) {
  const int fd = *static_cast<int*>(h);
  std::vector<uint8_t> buf;
  uint32_t off = 0;
  do {
    const uint32_t n = std::min(kChunk, size - off);
    const auto r = static_cast<uint16_t>(reg + off);
    buf.assign({static_cast<uint8_t>(r >> 8), static_cast<uint8_t>(r & 0xFF)});
    buf.insert(buf.end(), data + off, data + off + n);
    i2c_msg msg{kAddr7, 0, static_cast<uint16_t>(buf.size()), buf.data()};
    i2c_rdwr_ioctl_data x{&msg, 1};
    if (ioctl(fd, I2C_RDWR, &x) < 0) return 1;
    off += n;
  } while (off < size);
  return 0;
}

uint8_t i2c_read(void* h, uint16_t reg, uint8_t* data, uint32_t size) {
  const int fd = *static_cast<int*>(h);
  for (uint32_t off = 0; off < size; off += kChunk) {
    const uint32_t n = std::min(kChunk, size - off);
    const auto r = static_cast<uint16_t>(reg + off);
    uint8_t a[2] = {static_cast<uint8_t>(r >> 8), static_cast<uint8_t>(r & 0xFF)};
    i2c_msg msgs[2] = {{kAddr7, 0, 2, a}, {kAddr7, I2C_M_RD, static_cast<uint16_t>(n), data + off}};
    i2c_rdwr_ioctl_data x{msgs, 2};
    if (ioctl(fd, I2C_RDWR, &x) < 0) return 1;
  }
  return 0;
}

uint8_t wait_ms(void*, uint32_t ms) {
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
  return 0;
}

}  // namespace

struct Vl53l8cxRange::Impl {
  int i2c_fd = -1;
  int gpio_fd = -1;  // line request: [0] PWR_EN, [1] LPn
  VL53L8CX_Configuration dev{};
  VL53L8CX_ResultsData results{};

  ~Impl() {
    if (i2c_fd >= 0) close(i2c_fd);
    if (gpio_fd >= 0) close(gpio_fd);
  }

  bool set_lines(bool pwr_en, bool lpn) {
    gpio_v2_line_values v{};
    v.mask = 0b11;
    v.bits = (pwr_en ? 1u : 0u) | (lpn ? 2u : 0u);
    return ioctl(gpio_fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &v) == 0;
  }
};

Vl53l8cxRange::Vl53l8cxRange(const Options& opt, Clock& clock) : opt_(opt), clock_(clock), impl_(new Impl) {
  thread_ = std::thread([this] { loop(); });
}

Vl53l8cxRange::~Vl53l8cxRange() {
  stop_ = true;
  if (thread_.joinable()) thread_.join();
}

std::optional<RangeSample> Vl53l8cxRange::poll() {
  // Thread ToF ưu tiên thấp đang giữ khóa: không chờ (G7), chu kỳ này coi như chưa có mẫu.
  std::unique_lock<std::mutex> lk(mu_, std::try_to_lock);
  if (!lk.owns_lock()) return std::nullopt;
  auto s = latest_;
  latest_.reset();
  return s;
}

Vl53l8cxRange::Stats Vl53l8cxRange::stats() const {
  std::lock_guard<std::mutex> lk(mu_);
  return stats_;
}

std::string Vl53l8cxRange::last_error() const {
  std::lock_guard<std::mutex> lk(mu_);
  return last_error_;
}

void Vl53l8cxRange::loop() {
  Impl& im = *impl_;
  auto fail = [&](const std::string& why) {
    std::lock_guard<std::mutex> lk(mu_);
    last_error_ = why;
    ++stats_.i2c_errors;
  };
  auto sleep_s = [&](double s) {
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(s);
    while (!stop_ && std::chrono::steady_clock::now() < until) std::this_thread::sleep_for(std::chrono::milliseconds(20));
  };

  while (!stop_) {
    // --- Mở thiết bị (một lần) ---
    if (im.gpio_fd < 0) {
      const int chip = open(opt_.gpiochip.c_str(), O_RDWR | O_CLOEXEC);
      if (chip < 0) { fail("không mở được " + opt_.gpiochip); sleep_s(1); continue; }
      gpio_v2_line_request req{};
      req.offsets[0] = opt_.gpio_pwr_en;
      req.offsets[1] = opt_.gpio_lpn;
      req.num_lines = 2;
      req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
      std::strncpy(req.consumer, "drone_tof", sizeof req.consumer - 1);
      const int r = ioctl(chip, GPIO_V2_GET_LINE_IOCTL, &req);
      close(chip);
      if (r < 0) { fail("không xin được GPIO PWR_EN / LPn"); sleep_s(1); continue; }
      im.gpio_fd = req.fd;
    }
    if (im.i2c_fd < 0) {
      im.i2c_fd = open(opt_.i2c_dev.c_str(), O_RDWR | O_CLOEXEC);
      if (im.i2c_fd < 0) { fail("không mở được " + opt_.i2c_dev); sleep_s(1); continue; }
    }

    // --- Bật nguồn, reset I2C của chip (LPn thấp rồi cao), nạp firmware ---
    running_ = false;
    im.set_lines(true, false);
    sleep_s(0.05);
    im.set_lines(true, true);
    sleep_s(0.05);
    std::memset(&im.dev, 0, sizeof im.dev);
    im.dev.platform.address = VL53L8CX_DEFAULT_I2C_ADDRESS;
    im.dev.platform.Write = i2c_write;
    im.dev.platform.Read = i2c_read;
    im.dev.platform.Wait = wait_ms;
    im.dev.platform.handle = &im.i2c_fd;
    uint8_t alive = 0;
    if (vl53l8cx_is_alive(&im.dev, &alive) || !alive) { fail("VL53L8CX không trả lời ở 0x29"); sleep_s(1); continue; }
    const double t_init = clock_.now();
    if (vl53l8cx_init(&im.dev)) { fail("nạp firmware VL53L8CX lỗi"); sleep_s(1); continue; }
    if (vl53l8cx_set_resolution(&im.dev, VL53L8CX_RESOLUTION_4X4) ||
        vl53l8cx_set_ranging_frequency_hz(&im.dev, static_cast<uint8_t>(opt_.hz)) || vl53l8cx_start_ranging(&im.dev)) {
      fail("cấu hình / start VL53L8CX lỗi");
      sleep_s(1);
      continue;
    }
    {
      std::lock_guard<std::mutex> lk(mu_);
      ++stats_.inits;
      stats_.init_s = clock_.now() - t_init;
    }
    running_ = true;

    // --- Đo ---
    int consecutive = 0;
    double last_frame = clock_.now();
    while (!stop_) {
      uint8_t ready = 0;
      if (vl53l8cx_check_data_ready(&im.dev, &ready)) {
        fail("đọc trạng thái lỗi");
        if (++consecutive >= kMaxConsecutiveErrors) break;
        continue;
      }
      if (!ready) {
        if (clock_.now() - last_frame > kSilenceS) { fail("cảm biến im lặng"); break; }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }
      const double t = clock_.now();
      if (vl53l8cx_get_ranging_data(&im.dev, &im.results)) {
        fail("đọc dữ liệu lỗi");
        if (++consecutive >= kMaxConsecutiveErrors) break;
        continue;
      }
      consecutive = 0;
      last_frame = t;
      std::vector<tof::Zone> zones(16);
      for (int z = 0; z < 16; ++z) {
        const int idx = z * VL53L8CX_NB_TARGET_PER_ZONE;
        zones[z] = {im.results.distance_mm[idx], im.results.target_status[idx], im.results.nb_target_detected[z] > 0};
      }
      const auto r = tof::range_from_zones(zones, opt_.rule);
      std::lock_guard<std::mutex> lk(mu_);
      ++stats_.frames;
      if (r) {
        ++stats_.samples;
        latest_ = RangeSample{t, *r};
      } else {
        ++stats_.no_range;
      }
    }
    running_ = false;
    if (!stop_) {
      vl53l8cx_stop_ranging(&im.dev);
      sleep_s(1);  // rồi khởi tạo lại
    }
  }
  if (running_) vl53l8cx_stop_ranging(&im.dev);
  running_ = false;
  if (im.gpio_fd >= 0) im.set_lines(false, false);  // tắt nguồn cảm biến khi thoát
}

}  // namespace drone

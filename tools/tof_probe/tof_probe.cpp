// tof_probe: đọc thử VL53L8CX (X-NUCLEO-53L8A1) trên Raspberry Pi qua I2C-1. CHỈ ĐỌC khoảng cách.
//
// Nối dây (xem Drone/test-log-6e.md): D14→GPIO2 SDA, D15→GPIO3 SCL, D11 PWR_EN→GPIO17, A3 LPn→GPIO27, 5V, GND.
// Driver ULD của ST (BSD-3) KHÔNG nằm trong repo: build với -I $ULD/src và các file .c của nó.
//
//   g++ -O2 -std=c++17 -I $ULD tof_probe.cpp $ULD/vl53l8cx_api.c $ULD/vl53l8cx_platform.c -o tof_probe
//   ./tof_probe [--seconds 10] [--hz 15]
//
// In: thời gian nạp firmware, lưới 8×8 khoảng cách (mm, "." = vùng không hợp lệ), trung vị các vùng hợp lệ.

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

extern "C" {
#include "vl53l8cx_api.h"
}

namespace {

constexpr uint16_t kAddr7 = 0x29;   // VL53L8CX_DEFAULT_I2C_ADDRESS 0x52 >> 1
constexpr uint32_t kChunk = 2048;   // chia nhỏ khung I2C; VL53L8CX tự tăng địa chỉ thanh ghi

struct Bus { int fd = -1; };

uint8_t i2c_write(void* h, uint16_t reg, uint8_t* data, uint32_t size) {
  Bus* b = static_cast<Bus*>(h);
  std::vector<uint8_t> buf;
  for (uint32_t off = 0; off < size || (size == 0 && off == 0); off += kChunk) {
    const uint32_t n = std::min(kChunk, size - off);
    const uint16_t r = static_cast<uint16_t>(reg + off);
    buf.assign({static_cast<uint8_t>(r >> 8), static_cast<uint8_t>(r & 0xFF)});
    buf.insert(buf.end(), data + off, data + off + n);
    i2c_msg msg{kAddr7, 0, static_cast<uint16_t>(buf.size()), buf.data()};
    i2c_rdwr_ioctl_data x{&msg, 1};
    if (ioctl(b->fd, I2C_RDWR, &x) < 0) return 1;
    if (size == 0) break;
  }
  return 0;
}

uint8_t i2c_read(void* h, uint16_t reg, uint8_t* data, uint32_t size) {
  Bus* b = static_cast<Bus*>(h);
  for (uint32_t off = 0; off < size; off += kChunk) {
    const uint32_t n = std::min(kChunk, size - off);
    const uint16_t r = static_cast<uint16_t>(reg + off);
    uint8_t a[2] = {static_cast<uint8_t>(r >> 8), static_cast<uint8_t>(r & 0xFF)};
    i2c_msg msgs[2] = {{kAddr7, 0, 2, a}, {kAddr7, I2C_M_RD, static_cast<uint16_t>(n), data + off}};
    i2c_rdwr_ioctl_data x{msgs, 2};
    if (ioctl(b->fd, I2C_RDWR, &x) < 0) return 1;
  }
  return 0;
}

uint8_t wait_ms(void*, uint32_t ms) {
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
  return 0;
}

double now_s() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

// Bật nguồn cảm biến: PWR_EN (GPIO17) và LPn (GPIO27) lên cao. LPn thấp → tắt rồi bật để reset I2C của chip.
bool power_on() {
  return std::system("pinctrl set 17 op dh && pinctrl set 27 op dl && sleep 0.05 && pinctrl set 27 op dh && sleep 0.05") == 0;
}

}  // namespace

int main(int argc, char** argv) {
  double seconds = 10;
  int hz = 15;
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string k = argv[i];
    if (k == "--seconds") seconds = std::atof(argv[i + 1]);
    else if (k == "--hz") hz = std::atoi(argv[i + 1]);
  }
  if (!power_on()) {
    std::fprintf(stderr, "không đặt được GPIO17/27 (pinctrl)\n");
    return 1;
  }
  Bus bus;
  bus.fd = open("/dev/i2c-1", O_RDWR);
  if (bus.fd < 0) {
    std::perror("/dev/i2c-1");
    return 1;
  }
  static VL53L8CX_Configuration dev;  // lớn (~vài KB), để static
  std::memset(&dev, 0, sizeof dev);
  dev.platform.address = VL53L8CX_DEFAULT_I2C_ADDRESS;
  dev.platform.Write = i2c_write;
  dev.platform.Read = i2c_read;
  dev.platform.Wait = wait_ms;
  dev.platform.handle = &bus;

  uint8_t alive = 0;
  if (vl53l8cx_is_alive(&dev, &alive) || !alive) {
    std::fprintf(stderr, "VL53L8CX không trả lời ở 0x29\n");
    return 1;
  }
  std::printf("VL53L8CX có mặt. Nạp firmware (ULD %s)...\n", VL53L8CX_API_REVISION);
  const double t0 = now_s();
  if (uint8_t st = vl53l8cx_init(&dev)) {
    std::fprintf(stderr, "vl53l8cx_init lỗi %u\n", st);
    return 1;
  }
  std::printf("Nạp xong sau %.1f s\n", now_s() - t0);
  if (vl53l8cx_set_resolution(&dev, VL53L8CX_RESOLUTION_8X8) || vl53l8cx_set_ranging_frequency_hz(&dev, static_cast<uint8_t>(hz)) ||
      vl53l8cx_start_ranging(&dev)) {
    std::fprintf(stderr, "cấu hình / start lỗi\n");
    return 1;
  }
  std::printf("Đo 8×8 ở %d Hz trong %.0f s\n", hz, seconds);

  static VL53L8CX_ResultsData r;
  const double tstart = now_s();
  double last_print = 0;
  int frames = 0;
  while (now_s() - tstart < seconds) {
    uint8_t ready = 0;
    vl53l8cx_check_data_ready(&dev, &ready);
    if (!ready) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    if (vl53l8cx_get_ranging_data(&dev, &r)) {
      std::fprintf(stderr, "đọc dữ liệu lỗi\n");
      break;
    }
    ++frames;
    std::vector<int> valid;
    for (int z = 0; z < 64; ++z) {
      const int idx = z * VL53L8CX_NB_TARGET_PER_ZONE;
      const uint8_t s = r.target_status[idx];
      if (r.nb_target_detected[z] > 0 && (s == 5 || s == 9)) valid.push_back(r.distance_mm[idx]);
    }
    if (now_s() - last_print >= 1.0) {
      last_print = now_s();
      std::printf("\n[%5.1f s] khung %d, %zu/64 vùng hợp lệ", now_s() - tstart, frames, valid.size());
      if (!valid.empty()) {
        std::nth_element(valid.begin(), valid.begin() + valid.size() / 2, valid.end());
        std::printf(", trung vị %d mm", valid[valid.size() / 2]);
      }
      std::printf("\n");
      for (int row = 0; row < 8; ++row) {
        for (int col = 0; col < 8; ++col) {
          const int z = row * 8 + col, idx = z * VL53L8CX_NB_TARGET_PER_ZONE;
          const uint8_t s = r.target_status[idx];
          if (r.nb_target_detected[z] > 0 && (s == 5 || s == 9)) std::printf("%6d", r.distance_mm[idx]);
          else std::printf("     .");
        }
        std::printf("\n");
      }
      std::fflush(stdout);
    }
  }
  vl53l8cx_stop_ranging(&dev);
  std::printf("\n%d khung trong %.1f s (%.1f Hz)\n", frames, now_s() - tstart, frames / (now_s() - tstart));
  close(bus.fd);
  return 0;
}

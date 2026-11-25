#pragma once
// Đồng hồ CLOCK_MONOTONIC: cùng gốc với clock_nanosleep trong Bno055Imu.

#include <ctime>

#include "hal/interfaces.hpp"

namespace drone {

inline double mono_now() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

class LinuxClock : public Clock {
 public:
  double now() override { return mono_now(); }
};

}  // namespace drone

#include "hal/linux/joystick.hpp"

#include <fcntl.h>
#include <linux/joystick.h>
#include <unistd.h>

#include <cerrno>
#include <ctime>

namespace drone {

namespace {
double monotonic_s() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}
}  // namespace

Joystick::~Joystick() { close_fd(); }

void Joystick::close_fd() {
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
  state_ = RawPilot{};  // mất thiết bị: quên mọi trục và nút
}

void Joystick::try_open() {
  fd_ = ::open(path_.c_str(), O_RDONLY | O_NONBLOCK);
  state_ = RawPilot{};
  state_.connected = fd_ >= 0;
  next_retry_ = monotonic_s() + 1.0;
}

RawPilot Joystick::poll() {
  if (fd_ < 0) {
    if (monotonic_s() >= next_retry_) try_open();
    if (fd_ < 0) return state_;
  }
  js_event ev{};
  while (true) {
    const ssize_t n = ::read(fd_, &ev, sizeof ev);
    if (n == static_cast<ssize_t>(sizeof ev)) {
      const uint8_t type = ev.type & static_cast<uint8_t>(~JS_EVENT_INIT);
      if (type == JS_EVENT_AXIS && ev.number < RawPilot::kAxes) {
        state_.axes[ev.number] = ev.value;
      } else if (type == JS_EVENT_BUTTON && ev.number < 32) {
        const uint32_t bit = 1u << ev.number;
        state_.buttons = ev.value ? (state_.buttons | bit) : (state_.buttons & ~bit);
      }
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;  // đã đọc hết
    close_fd();  // ENODEV hoặc lỗi khác: coi như mất tay cầm
    next_retry_ = monotonic_s() + 1.0;
    break;
  }
  return state_;
}

}  // namespace drone

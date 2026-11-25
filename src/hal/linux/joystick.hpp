#pragma once
// Tay cầm qua Linux joystick API (/dev/input/js*). Không chặn.
// Mất thiết bị (rút dongle, ENODEV) → connected = false, thử mở lại mỗi 1 s.
// Lưu ý: tay cầm chỉ gửi sự kiện khi có thay đổi, nên "lâu không có sự kiện"
// KHÔNG có nghĩa là mất sóng. Xem rủi ro mục 7 trong tài liệu thiết kế.

#include <string>

#include "hal/interfaces.hpp"

namespace drone {

class Joystick : public PilotInput {
 public:
  explicit Joystick(std::string path) : path_(std::move(path)) { try_open(); }
  ~Joystick() override;
  Joystick(const Joystick&) = delete;
  Joystick& operator=(const Joystick&) = delete;

  RawPilot poll() override;

 private:
  void try_open();
  void close_fd();

  std::string path_;
  int fd_ = -1;
  double next_retry_ = 0;
  RawPilot state_;
};

}  // namespace drone

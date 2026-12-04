#pragma once
// Giao diện bus CAN thô: SocketCan (thật) và FakeEscBus (test) cùng cài đặt (F11).
// Không chặn: send trả false khi không gửi được, recv_nonblocking trả nullopt khi không có khung chờ.

#include <optional>

#include "hal_can/dronecan_protocol.hpp"

namespace drone {

class CanBus {
 public:
  virtual ~CanBus() = default;
  virtual bool send(const dronecan::CanFrame& f) = 0;
  virtual std::optional<dronecan::CanFrame> recv_nonblocking() = 0;
};

}  // namespace drone

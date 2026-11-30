#pragma once
// Socket CAN thô (PF_CAN / CAN_RAW), chỉ khung ID mở rộng. Nhận cả khung lỗi để báo sự cố bus.

#include <optional>
#include <string>

#include "hal/linux/dronecan_protocol.hpp"

namespace drone {

class SocketCan {
 public:
  explicit SocketCan(const std::string& iface);  // ném std::runtime_error nếu không mở được
  ~SocketCan();
  SocketCan(const SocketCan&) = delete;
  SocketCan& operator=(const SocketCan&) = delete;

  bool send(const dronecan::CanFrame& f);

  struct Rx {
    bool error = false;          // khung lỗi của driver (bus-off, error-passive, ACK...)
    uint32_t error_class = 0;    // CAN_ERR_* khi error
    dronecan::CanFrame frame;
  };
  // Chờ tối đa timeout_s. nullopt khi hết giờ.
  std::optional<Rx> recv(double timeout_s);

 private:
  int fd_ = -1;
};

}  // namespace drone

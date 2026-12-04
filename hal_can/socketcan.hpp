#pragma once
// Socket CAN thô (PF_CAN / CAN_RAW), chỉ khung ID mở rộng. Nhận cả khung lỗi để báo sự cố bus.

#include <optional>
#include <string>

#include "hal_can/can_bus.hpp"

namespace drone {

class SocketCan : public CanBus {
 public:
  explicit SocketCan(const std::string& iface);  // ném std::runtime_error nếu không mở được
  ~SocketCan() override;
  SocketCan(const SocketCan&) = delete;
  SocketCan& operator=(const SocketCan&) = delete;

  // Không chặn (MSG_DONTWAIT); lỗi gửi chỉ đếm.
  bool send(const dronecan::CanFrame& f) override;

  struct Rx {
    bool error = false;          // khung lỗi của driver (bus-off, error-passive, ACK...)
    uint32_t error_class = 0;    // CAN_ERR_* khi error
    dronecan::CanFrame frame;
  };
  // Chờ tối đa timeout_s. nullopt khi hết giờ.
  std::optional<Rx> recv(double timeout_s);
  // Không chặn: khung dữ liệu kế tiếp đang chờ; khung lỗi của driver bị đếm và bỏ qua.
  std::optional<dronecan::CanFrame> recv_nonblocking() override;
  int send_errors() const { return send_errors_; }
  int bus_errors() const { return bus_errors_; }

 private:
  int fd_ = -1;
  int send_errors_ = 0;
  int bus_errors_ = 0;
};

}  // namespace drone

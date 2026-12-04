#include "hal_can/socketcan.hpp"

#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <stdexcept>

namespace drone {

SocketCan::SocketCan(const std::string& iface) {
  fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd_ < 0) throw std::runtime_error("không tạo được socket CAN: " + std::string(std::strerror(errno)));
  ifreq ifr{};
  std::strncpy(ifr.ifr_name, iface.c_str(), IFNAMSIZ - 1);
  if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0) {
    ::close(fd_);
    throw std::runtime_error("không có giao diện " + iface);
  }
  can_err_mask_t err_mask = CAN_ERR_MASK;
  ::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &err_mask, sizeof err_mask);
  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof addr) < 0) {
    ::close(fd_);
    throw std::runtime_error("không bind được " + iface + ": " + std::strerror(errno));
  }
}

SocketCan::~SocketCan() {
  if (fd_ >= 0) ::close(fd_);
}

bool SocketCan::send(const dronecan::CanFrame& f) {
  can_frame c{};
  c.can_id = (f.id & CAN_EFF_MASK) | CAN_EFF_FLAG;
  c.can_dlc = f.len;
  std::memcpy(c.data, f.data.data(), f.len);
  if (::send(fd_, &c, sizeof c, MSG_DONTWAIT) == static_cast<ssize_t>(sizeof c)) return true;
  ++send_errors_;
  return false;
}

std::optional<SocketCan::Rx> SocketCan::recv(double timeout_s) {
  pollfd p{fd_, POLLIN, 0};
  for (;;) {
    const int r = ::poll(&p, 1, static_cast<int>(timeout_s * 1000));
    if (r <= 0) return std::nullopt;
    can_frame c{};
    if (::read(fd_, &c, sizeof c) != static_cast<ssize_t>(sizeof c)) return std::nullopt;
    Rx rx;
    if (c.can_id & CAN_ERR_FLAG) {
      rx.error = true;
      rx.error_class = c.can_id & CAN_ERR_MASK;
      return rx;
    }
    if (!(c.can_id & CAN_EFF_FLAG) || (c.can_id & CAN_RTR_FLAG)) continue;  // DroneCAN chỉ dùng ID 29 bit
    rx.frame.id = c.can_id & CAN_EFF_MASK;
    rx.frame.len = static_cast<uint8_t>(c.can_dlc > 8 ? 8 : c.can_dlc);
    std::memcpy(rx.frame.data.data(), c.data, rx.frame.len);
    return rx;
  }
}

std::optional<dronecan::CanFrame> SocketCan::recv_nonblocking() {
  for (int i = 0; i < 64; ++i) {  // chặn trên: bus lỗi liên tục không giữ vòng lặp
    const auto rx = recv(0);
    if (!rx) return std::nullopt;
    if (rx->error) {
      ++bus_errors_;
      continue;
    }
    return rx->frame;
  }
  return std::nullopt;
}

}  // namespace drone

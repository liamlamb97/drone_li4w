#pragma once
// Cổng DUY NHẤT tới ESC cho drone_pi. Chỉ khai báo nhà máy: sink tự mở và giữ bus, không lộ CanBus
// hay hàm mã hóa. Hủy đối tượng = shutdown() (0 + DISARMED trong esc_shutdown_s).

#include <memory>
#include <string>

#include "core/params.hpp"
#include "hal/interfaces.hpp"

namespace drone {

// Ném std::runtime_error nếu không mở được giao diện CAN.
std::unique_ptr<MotorSink> make_can_motor_sink(const std::string& iface, const Params& p, Clock& clock);

}  // namespace drone

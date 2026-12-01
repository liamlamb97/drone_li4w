#pragma once
// Thử motor bằng tay cầm trên bàn (esc_tool joy), kiểu "Motor Test" của ArduPilot. Thuần: không I/O.
//
//   nút 1..4 (button 0..3)  chọn M1..M4 (chỉ khi KHÔNG giữ R2)
//   giữ R2                   cho phép quay; chỉ bắt đầu khi lúc bấm R2 cần trái ở nửa dưới
//   cần trái nửa trên        ga 1000 → max_rpm (nửa dưới = 0)
//   thả R2                   cmd 0 + DISARMED ngay
//   L1                       KILL, khóa tới khi thả L1 và R2
//   mất tay cầm              như thả R2
// Chỉ motor đang chọn khác 0. Trần max_rpm kẹp cứng ≤ kJoyMaxRpmLimit.

#include <array>
#include <cstdint>
#include <string>

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

constexpr double kJoyMaxRpmLimit = 5000;  // [chon] không cờ nào vượt qua

struct JoyMotorOut {
  std::array<int16_t, 4> cmd{0, 0, 0, 0};  // RawCommand theo esc_index
  bool armed = false;                      // ArmingStatus FULLY_ARMED
  int selected = -1;                       // 0..3, -1 = chưa chọn
  double rpm = 0;                          // vòng/phút đặt cho motor đang chọn
  std::string status;                      // dòng trạng thái cho người dùng
};

class JoyMotorTest {
 public:
  JoyMotorTest(const Params& p, double max_rpm);
  JoyMotorOut update(const RawPilot& raw);
  // Dừng từ bên ngoài (ESC báo bất thường). Khóa như KILL.
  void trip(const std::string& why);

 private:
  const Params& p_;
  double max_rpm_;
  int selected_ = -1;
  bool enabled_ = false;       // R2 đang giữ và đã bắt đầu hợp lệ
  bool r2_prev_ = false;
  bool killed_ = false;        // KILL / trip: khóa tới khi thả L1 và R2
  std::string trip_why_;
};

}  // namespace drone

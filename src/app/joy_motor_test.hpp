#pragma once
// Thử motor bằng tay cầm trên bàn (esc_tool joy), kiểu "Motor Test" của ArduPilot. Thuần: không I/O.
//
//   mũi tên ↑ ↓ ← →          chọn M1 M2 M3 M4 (chỉ khi đang DISARMED)
//   R1                       chọn CẢ 4 motor (cùng một ga) (chỉ khi đang DISARMED)
//   giữ L2 + R2 ≥ 1 s        ARM (cần trái phải ở nửa dưới, đã chọn motor) / giữ lại ≥ 1 s: DISARM
//   cần trái nửa trên        ga 1000 → max_rpm (nửa dưới = 0)
//   kéo cần trái xuống đáy   DISARM (chỉ sau khi đã đẩy ga lên ít nhất một lần kể từ lúc ARM)
//   L1                       KILL: disarm, khóa tới khi thả L1 và thả L2 + R2
//   mất tay cầm              disarm
//   ga 0 liên tục 10 s       tự disarm
// Chỉ motor đang chọn (hoặc cả 4 khi chọn R1) khác 0. Trần max_rpm kẹp cứng ≤ kJoyMaxRpmLimit.

#include <array>
#include <cstdint>
#include <string>

#include "core/params.hpp"
#include "core/types.hpp"

namespace drone {

constexpr double kJoyMaxRpmLimit = 5000;  // [chon] không cờ nào vượt qua
constexpr double kJoyAutoDisarmS = 10.0;  // [chon] người dùng 2026-12-01 (mặc định, đổi được)
constexpr double kJoyDisarmStick = -0.9;  // [chon] cần trái ≤ 90 % hành trình dưới = "đáy"
constexpr double kJoyThrottleDeadband = 0.1;  // [chon] nửa trên: phải đẩy quá 10 % mới có ga (chống nhiễu quanh tâm)
// Mũi tên (D-pad) của tay cầm DragonRise 0079:181c: [do_thuc_te] ghi trên Pi 2026-12-01.
constexpr int kJoyAxisDpadV = 7;  // ↑ = −32767, ↓ = +32767
constexpr int kJoyAxisDpadH = 6;  // ← = −32767, → = +32767
constexpr int kJoyButtonAll = 7;  // R1 [chua_biet: suy từ L1 = 6, L2 = 8, R2 = 9; ghi lại trên Pi]
constexpr int kJoyAll = 4;        // giá trị `selected` khi chọn cả 4 motor

struct JoyMotorOut {
  std::array<int16_t, 4> cmd{0, 0, 0, 0};  // RawCommand theo esc_index
  bool armed = false;                      // ArmingStatus FULLY_ARMED
  int selected = -1;                       // 0..3 = M1..M4, kJoyAll = cả 4, -1 = chưa chọn
  double rpm = 0;                          // vòng/phút đặt cho motor đang chọn
  std::string status;                      // dòng trạng thái cho người dùng
};

class JoyMotorTest {
 public:
  JoyMotorTest(const Params& p, double max_rpm);
  JoyMotorOut update(const RawPilot& raw, double t);  // t: s, tăng dần
  // Dừng từ bên ngoài (ESC báo bất thường). Khóa như KILL.
  void trip(const std::string& why);

 private:
  void disarm(const std::string& why);

  const Params& p_;
  double max_rpm_;
  int selected_ = -1;
  bool armed_ = false;
  double combo_since_ = -1;   // lúc bắt đầu giữ L2 + R2
  bool combo_used_ = false;   // lần giữ này đã dùng, phải thả ra mới tính lần sau
  double idle_since_ = -1;    // lúc ga về 0 khi đang ARM
  bool throttled_ = false;    // đã đẩy ga > 0 kể từ lúc ARM (mới cho DISARM bằng cần)
  bool killed_ = false;       // KILL / trip: khóa tới khi thả L1 và L2 + R2
  std::string why_;           // lý do disarm / dừng gần nhất
};

}  // namespace drone

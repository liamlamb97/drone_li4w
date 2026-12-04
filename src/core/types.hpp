#pragma once
// Kiểu dữ liệu chung. Mọi vector theo hệ thân FRD, đơn vị SI.

#include <array>
#include <cmath>
#include <cstdint>

#include "core/math.hpp"

namespace drone {

struct ImuSample {
  double t = 0;   // s, theo Clock
  Vec3 gyro;      // rad/s
  Vec3 accel;     // m/s^2, lực riêng (đứng yên: (0, 0, -9.81))
};

// Một lần đo của cảm biến khoảng cách nhìn xuống (ToF), dọc trục z thân.
struct RangeSample {
  double t = 0;        // s, theo Clock
  double range_m = 0;  // m, khoảng cách tới sàn theo trục z thân
};

// Độ cao ước lượng. Trục "lên" (ngược NED) cho dễ đọc: h > 0 là trên sàn.
struct AltEstimate {
  double h = 0;        // m
  double vz = 0;       // m/s, dương = đi lên
  bool valid = false;  // có số đo ToF hợp lệ gần đây
};

// Trạng thái thô của tay cầm, đúng như đọc từ /dev/input/js0.
struct RawPilot {
  static constexpr int kAxes = 8;
  bool connected = false;
  std::array<int16_t, kAxes> axes{};  // -32767..32767
  uint32_t buttons = 0;               // bit i = nút i đang bấm

  bool button(int i) const { return i >= 0 && i < 32 && ((buttons >> i) & 1u); }
};

// Lệnh của phi công sau khi đã ánh xạ.
struct PilotCmd {
  bool link_ok = false;
  double climb = 0;           // -1..1, cần trái dọc: lên = dương, giữa = giữ độ cao
  bool climb_active = false;  // cần trái dọc đang bị gạt (ngoài deadband)
  double roll_sp = 0;         // rad
  double pitch_sp = 0;        // rad
  double yaw_rate_sp = 0;     // rad/s
  bool arm_combo = false;     // L2 + R2 đang cùng bấm
  bool kill = false;          // L1
};

// Starting, AltManual, BlindLanding thêm Ở CUỐI để giá trị số cũ không đổi.
enum class FlightState : uint8_t {
  Disarmed, Armed, Flying, Landing, Fault, Starting, AltManual, BlindLanding
};

inline const char* to_string(FlightState s) {
  switch (s) {
    case FlightState::Disarmed: return "DISARMED";
    case FlightState::Armed: return "ARMED";
    case FlightState::Flying: return "FLYING";
    case FlightState::Landing: return "LANDING";
    case FlightState::Fault: return "FAULT";
    case FlightState::Starting: return "STARTING";
    case FlightState::AltManual: return "ALT_MANUAL";
    case FlightState::BlindLanding: return "BLIND_LANDING";
  }
  return "?";
}

// Nơi DUY NHẤT định nghĩa "đang bay" / "motor đang quay"; switch đủ nhánh (-Werror=switch).
constexpr bool airborne(FlightState s) {
  switch (s) {
    case FlightState::Flying:
    case FlightState::Landing:
    case FlightState::AltManual:
    case FlightState::BlindLanding:
      return true;
    case FlightState::Disarmed:
    case FlightState::Armed:
    case FlightState::Fault:
    case FlightState::Starting:
      return false;
  }
  return false;
}

constexpr bool motors_on(FlightState s) {
  switch (s) {
    case FlightState::Starting:
    case FlightState::Armed:
    case FlightState::Flying:
    case FlightState::Landing:
    case FlightState::AltManual:
    case FlightState::BlindLanding:
      return true;
    case FlightState::Disarmed:
    case FlightState::Fault:
      return false;
  }
  return false;
}

constexpr int kMotors = 4;
using MotorThrust = std::array<double, kMotors>;  // lực đẩy chuẩn hoá 0..1 (1 = lực đẩy tối đa)
using MotorRpm = std::array<double, kMotors>;     // vòng/phút, 0 = dừng

// Tóm tắt trạng thái 4 ESC cho FSM. Mặc định = KHÔNG sẵn sàng (an toàn); healthy() tường minh.
struct EscSummary {
  bool ready = false;     // đủ esc_index 0..3, còn liên lạc, không lỗi, không trùng / không node 65
  bool spinning = false;  // mọi motor được lệnh quay đang quay đúng lệnh (trong dải, ổn định)
  bool stalled = false;   // motor được lệnh quay mà rpm = 0 quá esc_stall_s
  double battery_v = 12.6;  // V, thấp nhất các ESC có mặt
  std::array<char, 48> why{};  // ESC nào, lỗi gì (không cấp phát mỗi chu kỳ)
  static EscSummary healthy() {
    EscSummary s;
    s.ready = true;
    s.spinning = true;
    return s;
  }
};

// Chi tiết từng ESC, chỉ để ghi log.
struct EscDetail {
  int cmd = 0;
  int rpm = 0;
  int pct = 0;
  double v = 0;
  uint32_t err = 0;
  double age_s = -1;
};
using EscDetails = std::array<EscDetail, kMotors>;

// Giá trị thật từ mô phỏng, chỉ để ghi log và chấm test (drone thật: NaN).
struct Truth {
  Euler att{NAN, NAN, NAN};  // rad, FRD/NED
  double alt = NAN;          // m, độ cao so với sàn
};

}  // namespace drone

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

enum class FlightState : uint8_t { Disarmed, Armed, Flying, Landing, Fault };

inline const char* to_string(FlightState s) {
  switch (s) {
    case FlightState::Disarmed: return "DISARMED";
    case FlightState::Armed: return "ARMED";
    case FlightState::Flying: return "FLYING";
    case FlightState::Landing: return "LANDING";
    case FlightState::Fault: return "FAULT";
  }
  return "?";
}

// Giá trị thật từ mô phỏng, chỉ để ghi log và chấm test (drone thật: NaN).
struct Truth {
  Euler att{NAN, NAN, NAN};  // rad, FRD/NED
  double alt = NAN;          // m, độ cao so với sàn
};

constexpr int kMotors = 4;
using MotorThrust = std::array<double, kMotors>;  // lực đẩy chuẩn hoá 0..1 (1 = lực đẩy tối đa)

}  // namespace drone

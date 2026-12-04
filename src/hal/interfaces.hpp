#pragma once
// Hợp đồng giữa lõi thuật toán và phần cứng. Mỗi interface có bản Gazebo và
// bản thật trên Pi. Mọi dữ liệu đi vào lõi đã ở hệ FRD.

#include <optional>

#include "core/safety_gate.hpp"
#include "core/types.hpp"

namespace drone {

class ImuSource {
 public:
  virtual ~ImuSource() = default;
  // Chỗ DUY NHẤT vòng lặp được phép chặn. Trả về nullopt nếu quá timeout_s.
  virtual std::optional<ImuSample> wait_sample(double timeout_s) = 0;
};

class RangeSource {
 public:
  virtual ~RangeSource() = default;
  // Không chặn. Mẫu mới kể từ lần gọi trước, nullopt nếu chưa có hoặc ngoài tầm đo.
  virtual std::optional<RangeSample> poll() = 0;
};

class PilotInput {
 public:
  virtual ~PilotInput() = default;
  virtual RawPilot poll() = 0;  // không chặn
};

class MotorSink {
 public:
  virtual ~MotorSink() = default;
  virtual void write(const SafeCommand& cmd) = 0;  // không chặn
  // Tóm tắt 4 ESC cho FSM. Thuần ảo: sim / bản giả trả EscSummary::healthy() tường minh (không "mở khi lỗi").
  virtual EscSummary status() = 0;
  virtual EscDetails detail() const { return {}; }  // chỉ cho log
  // Thoát bình thường: đưa motor về 0 + DISARMED rồi mới đóng (AT7). Chặn tới esc_shutdown_s. Idempotent.
  virtual void shutdown() {}
};

class Clock {
 public:
  virtual ~Clock() = default;
  virtual double now() = 0;  // s
};

}  // namespace drone

#pragma once
// Vòng chạy của `drone_pi run`: FlightLoop::step() lặp tới khi hết giờ hoặc có tín hiệu dừng,
// rồi (luôn luôn, kể cả khi step ném lỗi) gọi MotorSink::shutdown() = 0 + DISARMED (AT7).
// Tách khỏi main_pi để thử bằng FakeEscBus.

#include <csignal>
#include <iosfwd>
#include <vector>

#include "app/logger.hpp"
#include "core/flight_loop.hpp"

namespace drone {

struct RunOptions {
  double seconds = 0;  // <= 0: chạy tới khi có tín hiệu dừng
  const volatile std::sig_atomic_t* stop = nullptr;
  bool keep_cycle_times = false;  // giữ chu kỳ từng vòng (--stats)
};

struct RunStats {
  long cycles = 0;
  long imu_missing = 0;  // chu kỳ không có mẫu IMU hợp lệ
  long overruns = 0;     // chu kỳ > Params::overrun_s
  FlightState last_state = FlightState::Disarmed;
  uint64_t log_dropped = 0;
  std::vector<double> cycle_s;
};

// logger có thể null. Trả thống kê sau khi motor đã được shutdown().
RunStats run_session(FlightLoop& loop, MotorSink& motors, Clock& clock, Logger* logger, const Params& p,
                     const RunOptions& opt);

// `--fly`: in cảnh báo rồi đọc một dòng; chỉ đúng "bay" mới cho phép bay.
bool confirm_fly(std::istream& in, std::ostream& out);

}  // namespace drone

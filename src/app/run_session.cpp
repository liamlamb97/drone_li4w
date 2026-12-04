#include "app/run_session.hpp"

#include <iostream>
#include <string>

namespace drone {

RunStats run_session(FlightLoop& loop, MotorSink& motors, Clock& clock, Logger* logger, const Params& p,
                     const RunOptions& opt) {
  RunStats st;
  const double t0 = clock.now();
  const auto stopped = [&] { return opt.stop && *opt.stop != 0; };
  try {
    while (!stopped() && (opt.seconds <= 0 || clock.now() - t0 < opt.seconds)) {
      const CycleRecord rec = loop.step();
      if (logger) logger->push({rec, Truth{}});
      ++st.cycles;
      if (!rec.imu_ok) ++st.imu_missing;
      if (rec.cycle_s > p.overrun_s) ++st.overruns;
      if (opt.keep_cycle_times && st.cycles > 1) st.cycle_s.push_back(rec.cycle_s);
      st.last_state = rec.state;
    }
  } catch (...) {
    motors.shutdown();
    throw;
  }
  motors.shutdown();
  if (logger) st.log_dropped = logger->dropped();
  return st;
}

bool confirm_fly(std::istream& in, std::ostream& out) {
  out << "CẢNH BÁO: --fly cho phép FLYING (motor quay có lực nâng).\n"
         "ĐÃ LẮP CÁNH? dây buộc ở bốn góc? công tắc cắt điện trong tầm tay?\n"
         "Gõ 'bay' để cho phép bay, gõ gì khác để hủy: "
      << std::flush;
  std::string line;
  if (!std::getline(in, line)) return false;
  while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
  return line == "bay";
}

}  // namespace drone

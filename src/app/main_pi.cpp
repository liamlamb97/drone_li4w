// drone_pi: chạy trên Raspberry Pi.
//
//   drone_pi run    [--seconds S] [--fly] [--stats] [--rt] [--port DEV] [--joy DEV] [--can IF]
//                   [--config FILE] [--pi-config FILE] [--log FILE]
//       Chu trình bay thật: IMU + tay cầm + ToF + ESC qua CAN + FlightLoop. Mặc định là chế độ bàn
//       (bench: không vào FLYING). --fly: in cảnh báo, đợi gõ "bay" mới cho bay. Nạp flight.conf rồi pi.conf;
//       pi.conf BẮT BUỘC đủ khóa (thiếu → thoát mã 2, chưa mở CAN). SIGINT/SIGTERM → motor về 0 + DISARMED
//       0.5 s rồi thoát; SIGHUP bị bỏ qua (mất ssh không giết tiến trình; chạy trong tmux).
//   drone_pi alt    [--seconds S] [--port DEV] [--config FILE] [--pi-config FILE]
//       IMU + ToF, không motor, không CAN: in độ cao thô / ước lượng / vz mỗi 0.2 s.
//   drone_pi imu    [--seconds S] [--port DEV] [--config FILE]
//       In accel/gyro (hệ FRD) 5 lần/giây. Đặt drone phẳng: accel ≈ (0, 0, -9.8).
//   drone_pi jitter [--seconds S] [--port DEV] [--config FILE] [--log FILE] [--rt]
//       Chạy FlightLoop đầy đủ với IMU thật, không phi công, không motor; in phân bố
//       thời gian chu kỳ. --rt: mlockall + SCHED_FIFO 80 (cần quyền rtprio).

#include <sched.h>
#include <sys/mman.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <iostream>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "app/config.hpp"
#include "app/logger.hpp"
#include "app/run_session.hpp"
#include "core/flight_loop.hpp"
#include "hal/linux/bno055_imu.hpp"
#include "hal/linux/can_motor_sink.hpp"
#include "hal/linux/joystick.hpp"
#include "hal/linux/linux_clock.hpp"
#ifdef DRONE_WITH_VL53L8CX
#include "hal/linux/vl53l8cx_range.hpp"
#endif

using namespace drone;

namespace {

volatile std::sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

struct NoRange : RangeSource {
  std::optional<RangeSample> poll() override { return std::nullopt; }
};
struct NoPilot : PilotInput {
  RawPilot poll() override { return {}; }
};
struct DiscardMotors : MotorSink {
  void write(const SafeCommand&) override {}
  EscSummary status() override { return EscSummary::healthy(); }
};

struct Args {
  std::string cmd;
  std::string port = "/dev/ttyAMA3";
  std::string config = "config/flight.conf";
  std::string pi_config = "config/pi.conf";
  std::string joy = "/dev/input/js0";
  std::string can = "can0";
  std::string log;
  double seconds = 10;
  bool seconds_given = false;
  bool rt = false;
  bool fly = false;
  bool stats = false;
};

[[noreturn]] void usage(const char* msg) {
  std::fprintf(stderr,
               "%s\n"
               "dùng: drone_pi imu    [--seconds S] [--port DEV] [--config FILE]\n"
               "      drone_pi jitter [--seconds S] [--port DEV] [--config FILE] [--log FILE] [--rt]\n"
               "      drone_pi run    [--seconds S] [--fly] [--stats] [--rt] [--port DEV] [--joy DEV] [--can IF]\n"
               "                      [--config FILE] [--pi-config FILE] [--log FILE]\n"
               "      drone_pi alt    [--seconds S] [--port DEV] [--config FILE] [--pi-config FILE]\n",
               msg);
  std::exit(2);
}

Args parse(int argc, char** argv) {
  if (argc < 2) usage("thiếu lệnh");
  Args a;
  a.cmd = argv[1];
  if (a.cmd != "imu" && a.cmd != "jitter" && a.cmd != "run" && a.cmd != "alt") usage(("không hiểu lệnh: " + a.cmd).c_str());
  for (int i = 2; i < argc; ++i) {
    const std::string k = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc) usage(("thiếu giá trị cho " + k).c_str());
      return argv[++i];
    };
    if (k == "--seconds") { a.seconds = std::stod(val()); a.seconds_given = true; }
    else if (k == "--pi-config") a.pi_config = val();
    else if (k == "--joy") a.joy = val();
    else if (k == "--can") a.can = val();
    else if (k == "--fly") a.fly = true;
    else if (k == "--stats") a.stats = true;
    else if (k == "--port") a.port = val();
    else if (k == "--config") a.config = val();
    else if (k == "--log") a.log = val();
    else if (k == "--rt") a.rt = true;
    else usage(("không hiểu tham số: " + k).c_str());
  }
  return a;
}

std::string default_log(const char* kind) {
  char buf[64];
  const std::time_t now = std::time(nullptr);
  std::strftime(buf, sizeof buf, "_%Y%m%d_%H%M%S.csv", std::localtime(&now));
  return std::string("logs/pi_") + kind + buf;
}

void go_realtime() {
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    std::fprintf(stderr, "cảnh báo: mlockall lỗi: %s\n", std::strerror(errno));
  }
  sched_param sp{};
  sp.sched_priority = 80;
  if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) {
    std::fprintf(stderr, "cảnh báo: SCHED_FIFO lỗi (%s), chạy ưu tiên thường\n", std::strerror(errno));
  } else {
    std::fprintf(stderr, "SCHED_FIFO 80 + mlockall: bật\n");
  }
}

// In: trung bình, p50, p99, p99.9, max (ms).
void print_dist(const char* name, std::vector<double> v) {
  if (v.empty()) return;
  std::sort(v.begin(), v.end());
  const double n = static_cast<double>(v.size());
  auto pct = [&](double p) { return v[std::min(v.size() - 1, static_cast<std::size_t>(p * n))] * 1e3; };
  double sum = 0;
  for (double x : v) sum += x;
  std::printf("%-16s tb %6.3f  p50 %6.3f  p99 %6.3f  p99.9 %6.3f  max %6.3f ms\n", name,
              sum / n * 1e3, pct(0.5), pct(0.99), pct(0.999), v.back() * 1e3);
}

bno055::AxisMap axis_map(const Params& p) { return {p.imu_axis_x, p.imu_axis_y, p.imu_axis_z}; }

void print_errors(const Bno055Imu& imu) {
  std::printf("lần đọc hỏng: hết giờ %llu", static_cast<unsigned long long>(imu.timeouts()));
  const auto& c = imu.error_counts();
  for (int i = 0; i < 256; ++i) {
    if (c[i] == 0) continue;
    if (i == 0) std::printf(", byte đầu lạ %llu", static_cast<unsigned long long>(c[i]));
    else std::printf(", EE %02X: %llu", i, static_cast<unsigned long long>(c[i]));
  }
  std::printf("\n");
}

int run_imu(const Args& a, const Params& p) {
  Bno055Imu imu(a.port, axis_map(p), 1.0 / p.loop_rate_hz);
  std::fprintf(stderr, "BNO055 sẵn sàng (AMG) trên %s. Ctrl-C để dừng.\n", a.port.c_str());
  const double t0 = mono_now();
  double next_print = t0;
  Vec3 acc_sum, gyr_sum, gyr_sq;
  long n = 0;
  std::vector<double> reads;
  while (!g_stop && mono_now() - t0 < a.seconds) {
    const auto s = imu.wait_sample(p.imu_timeout_s);
    if (!s) continue;
    reads.push_back(imu.last_read_s());
    acc_sum = acc_sum + s->accel;
    gyr_sum = gyr_sum + s->gyro;
    gyr_sq = gyr_sq + Vec3{s->gyro.x * s->gyro.x, s->gyro.y * s->gyro.y, s->gyro.z * s->gyro.z};
    ++n;
    if (s->t >= next_print) {
      next_print += 0.2;
      const double r2d = 180.0 / M_PI;
      std::printf("accel FRD (%6.2f %6.2f %6.2f) |a| %5.2f m/s²   gyro (%7.2f %7.2f %7.2f) °/s\n",
                  s->accel.x, s->accel.y, s->accel.z, s->accel.norm(), s->gyro.x * r2d,
                  s->gyro.y * r2d, s->gyro.z * r2d);
      std::fflush(stdout);
    }
  }
  if (n == 0) {
    std::printf("không đọc được mẫu nào (lỗi %llu, mã EE %02X)\n",
                static_cast<unsigned long long>(imu.failures()), imu.last_error());
    return 1;
  }
  const double dur = mono_now() - t0;
  const double nn = static_cast<double>(n);
  const Vec3 am = acc_sum * (1.0 / nn), gm = gyr_sum * (1.0 / nn);
  const double r2d = 180.0 / M_PI;
  auto sd = [&](double sq, double m) { return std::sqrt(std::max(0.0, sq / nn - m * m)) * r2d; };
  std::printf("\n%ld mẫu trong %.1f s (%.1f Hz), lỗi đọc %llu, thử lại %llu\n", n, dur, nn / dur,
              static_cast<unsigned long long>(imu.failures()),
              static_cast<unsigned long long>(imu.retries()));
  std::printf("accel trung bình (%.3f %.3f %.3f) |a| %.3f m/s²\n", am.x, am.y, am.z, am.norm());
  std::printf("gyro trung bình (%.3f %.3f %.3f) °/s, độ lệch chuẩn (%.3f %.3f %.3f) °/s\n", gm.x * r2d,
              gm.y * r2d, gm.z * r2d, sd(gyr_sq.x, gm.x), sd(gyr_sq.y, gm.y), sd(gyr_sq.z, gm.z));
  print_dist("đọc UART", reads);
  print_errors(imu);
  return 0;
}

int run_jitter(const Args& a, const Params& p) {
  Bno055Imu imu(a.port, axis_map(p), 1.0 / p.loop_rate_hz);
  NoRange range;
  NoPilot pilot;
  DiscardMotors motors;
  LinuxClock clock;

  const std::string log_path = a.log.empty() ? default_log("jitter") : a.log;
  const auto dir = std::filesystem::path(log_path).parent_path();
  if (!dir.empty()) std::filesystem::create_directories(dir);
  auto logger = std::make_unique<Logger>(log_path);
  if (a.rt) go_realtime();  // sau khi tạo thread log: thread đó giữ SCHED_OTHER (F16)

  FlightLoop loop(p, imu, range, pilot, motors, clock);
  const std::size_t cap = static_cast<std::size_t>(a.seconds * p.loop_rate_hz) + 100;
  std::vector<double> cycle, late, read;
  cycle.reserve(cap);
  late.reserve(cap);
  read.reserve(cap);
  long overruns = 0, missing = 0;
  FlightState worst = FlightState::Disarmed;

  std::fprintf(stderr, "đo %.0f s, motor: không có (lệnh bị bỏ)...\n", a.seconds);
  const double t0 = clock.now();
  while (!g_stop && clock.now() - t0 < a.seconds) {
    const CycleRecord rec = loop.step();
    logger->push({rec, Truth{}});
    if (!rec.imu_ok) ++missing;
    if (cycle.size() < cap) {
      if (!cycle.empty() || rec.cycle_s != 1.0 / p.loop_rate_hz) cycle.push_back(rec.cycle_s);
      late.push_back(imu.last_wake_late_s());
      read.push_back(imu.last_read_s());
    }
    if (rec.cycle_s > p.overrun_s) ++overruns;
    if (rec.state != FlightState::Disarmed) worst = rec.state;
  }
  const uint64_t dropped = logger->dropped();
  logger.reset();

  std::printf("%zu chu kỳ, IMU lỗi đọc %llu (thử lại %llu), chu kỳ không có mẫu %ld, chu kỳ > %.0f ms: %ld\n",
              cycle.size(), static_cast<unsigned long long>(imu.failures()),
              static_cast<unsigned long long>(imu.retries()), missing, p.overrun_s * 1e3, overruns);
  print_dist("chu kỳ", cycle);
  print_dist("thức dậy trễ", late);
  print_dist("đọc UART", read);
  print_errors(imu);
  std::printf("trạng thái: %s, log %s, bỏ %llu bản ghi\n",
              worst == FlightState::Disarmed ? "luôn DISARMED" : to_string(worst), log_path.c_str(),
              static_cast<unsigned long long>(dropped));
  return 0;
}

// Thoát mã 2 (không mở CAN, không mở IMU) khi thiếu pi.conf hoặc thiếu khóa bắt buộc (AT9).
constexpr int kExitConfig = 2;

// Nạp flight.conf rồi pi.conf. false = đã in lý do, phải thoát mã kExitConfig.
bool load_pi_params(const Args& a, Params& p) {
  load_config_file(p, a.config);
  std::set<std::string> read;
  try {
    read = load_config_file(p, a.pi_config);
  } catch (const std::exception& e) {
    if (!std::filesystem::exists(a.pi_config)) {
      std::fprintf(stderr, "lỗi: `drone_pi %s` bắt buộc có %s (không mở được)\n", a.cmd.c_str(), a.pi_config.c_str());
      return false;
    }
    throw;
  }
  const auto missing = missing_required_keys(read);
  if (missing.empty()) return true;
  std::fprintf(stderr, "lỗi: %s thiếu khóa bắt buộc:", a.pi_config.c_str());
  for (const auto& k : missing) std::fprintf(stderr, " %s", k.c_str());
  std::fprintf(stderr, "\n");
  return false;
}

std::unique_ptr<RangeSource> make_range(Clock& clock, const Params& p) {
#ifdef DRONE_WITH_VL53L8CX
  Vl53l8cxRange::Options o;
  o.hz = static_cast<int>(p.tof_hz);
  o.rule.min_valid = p.tof_min_valid;
  o.rule.near_ground_m = p.tof_near_ground_m;
  return std::make_unique<Vl53l8cxRange>(o, clock);
#else
  (void)clock;
  (void)p;
  std::fprintf(stderr, "cảnh báo: bản build này không có ToF (DRONE_WITH_VL53L8CX=OFF): không có độ cao, sẽ không ARM được\n");
  return std::make_unique<NoRange>();
#endif
}

int run_alt(const Args& a, const Params& p) {
#ifndef DRONE_WITH_VL53L8CX
  (void)a;
  (void)p;
  std::fprintf(stderr, "lỗi: `drone_pi alt` cần bản build có ToF (cmake -DDRONE_WITH_VL53L8CX=ON)\n");
  return 1;
#else
  LinuxClock clock;
  Bno055Imu imu(a.port, axis_map(p), 1.0 / p.loop_rate_hz);
  auto range = make_range(clock, p);
  NoPilot pilot;
  DiscardMotors motors;
  FlightLoop loop(p, imu, *range, pilot, motors, clock);
  std::fprintf(stderr, "độ cao: ToF thô / ước lượng / vz. Ctrl-C để dừng.\n");
  const double t0 = clock.now();
  double next_print = t0;
  long valid = 0, total = 0;
  while (!g_stop && (a.seconds <= 0 || clock.now() - t0 < a.seconds)) {
    const CycleRecord r = loop.step();
    ++total;
    valid += r.alt.valid;
    if (r.t >= next_print) {
      next_print += 0.2;
      if (std::isfinite(r.range_m)) std::printf("thô %6.3f m", r.range_m);
      else std::printf("thô   ---   ");
      std::printf("   ước lượng %6.3f m %s   vz %+6.3f m/s\n", r.alt.h, r.alt.valid ? "hợp lệ " : "MẤT ĐỘ CAO", r.alt.vz);
      std::fflush(stdout);
    }
  }
  std::printf("\n%ld chu kỳ, độ cao hợp lệ %.1f %%\n", total,
              total ? 100.0 * static_cast<double>(valid) / static_cast<double>(total) : 0.0);
  return 0;
#endif
}

int run_fly(const Args& a, const Params& p) {
  if (a.fly && !confirm_fly(std::cin, std::cerr)) {
    std::fprintf(stderr, "\nđã hủy: không gõ 'bay'\n");
    return 1;
  }
  const std::string log_path = a.log.empty() ? default_log("run") : a.log;
  const auto dir = std::filesystem::path(log_path).parent_path();
  if (!dir.empty()) std::filesystem::create_directories(dir);

  LinuxClock clock;
  Bno055Imu imu(a.port, axis_map(p), 1.0 / p.loop_rate_hz);
  auto range = make_range(clock, p);
  Joystick pilot(a.joy);
  auto motors = make_can_motor_sink(a.can, p, clock);  // hủy = shutdown(); run_session cũng gọi tường minh
  auto logger = std::make_unique<Logger>(log_path);
  // Sau khi tạo thread ToF và thread log: sched_setscheduler chỉ đổi thread gọi, thread tạo sau mới
  // thừa kế SCHED_FIFO; hai thread kia giữ SCHED_OTHER (F16).
  if (a.rt) go_realtime();
  FlightLoop loop(p, imu, *range, pilot, *motors, clock, FlightLoop::Options{/*bench=*/!a.fly, /*hover_known_required=*/true});

  RunOptions o;
  o.seconds = a.seconds_given ? a.seconds : 0;
  o.stop = &g_stop;
  o.keep_cycle_times = a.stats;
  std::fprintf(stderr, "chạy %s, CAN %s, log %s. Ctrl-C hoặc SIGTERM để dừng (motor về 0 + DISARMED).\n",
               a.fly ? "ĐƯỢC PHÉP BAY (--fly)" : "chế độ bàn (không vào FLYING)", a.can.c_str(), log_path.c_str());
  const RunStats st = run_session(loop, *motors, clock, logger.get(), p, o);
  logger.reset();

  std::printf("%ld chu kỳ, IMU lỗi %ld, chu kỳ > %.0f ms: %ld, trạng thái cuối %s, bỏ %llu bản ghi log\n", st.cycles,
              st.imu_missing, p.overrun_s * 1e3, st.overruns, to_string(st.last_state),
              static_cast<unsigned long long>(st.log_dropped));
  if (a.stats) print_dist("chu kỳ", st.cycle_s);
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  const Args args = parse(argc, argv);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  try {
    Params params;
    if (args.cmd == "run" || args.cmd == "alt") {
      std::signal(SIGHUP, SIG_IGN);
      if (!load_pi_params(args, params)) return kExitConfig;
      return args.cmd == "run" ? run_fly(args, params) : run_alt(args, params);
    }
    load_config_file(params, args.config);
    return args.cmd == "imu" ? run_imu(args, params) : run_jitter(args, params);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "lỗi: %s\n", e.what());
    return 1;
  }
}

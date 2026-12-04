// drone_pi: chạy trên Raspberry Pi. Bản này CHƯA có motor: không có MotorSink thật,
// lệnh motor bị bỏ đi. Dùng để kiểm IMU và đo nhịp vòng lặp.
//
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
#include <memory>
#include <string>
#include <vector>

#include "app/config.hpp"
#include "app/logger.hpp"
#include "core/flight_loop.hpp"
#include "hal/linux/bno055_imu.hpp"
#include "hal/linux/linux_clock.hpp"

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
  std::string log;
  double seconds = 10;
  bool rt = false;
};

[[noreturn]] void usage(const char* msg) {
  std::fprintf(stderr,
               "%s\n"
               "dùng: drone_pi imu    [--seconds S] [--port DEV] [--config FILE]\n"
               "      drone_pi jitter [--seconds S] [--port DEV] [--config FILE] [--log FILE] [--rt]\n",
               msg);
  std::exit(2);
}

Args parse(int argc, char** argv) {
  if (argc < 2) usage("thiếu lệnh");
  Args a;
  a.cmd = argv[1];
  if (a.cmd != "imu" && a.cmd != "jitter") usage(("không hiểu lệnh: " + a.cmd).c_str());
  for (int i = 2; i < argc; ++i) {
    const std::string k = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc) usage(("thiếu giá trị cho " + k).c_str());
      return argv[++i];
    };
    if (k == "--seconds") a.seconds = std::stod(val());
    else if (k == "--port") a.port = val();
    else if (k == "--config") a.config = val();
    else if (k == "--log") a.log = val();
    else if (k == "--rt") a.rt = true;
    else usage(("không hiểu tham số: " + k).c_str());
  }
  return a;
}

std::string default_log() {
  char buf[64];
  const std::time_t now = std::time(nullptr);
  std::strftime(buf, sizeof buf, "logs/pi_jitter_%Y%m%d_%H%M%S.csv", std::localtime(&now));
  return buf;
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
  if (a.rt) go_realtime();
  Bno055Imu imu(a.port, axis_map(p), 1.0 / p.loop_rate_hz);
  NoRange range;
  NoPilot pilot;
  DiscardMotors motors;
  LinuxClock clock;

  const std::string log_path = a.log.empty() ? default_log() : a.log;
  const auto dir = std::filesystem::path(log_path).parent_path();
  if (!dir.empty()) std::filesystem::create_directories(dir);
  auto logger = std::make_unique<Logger>(log_path);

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

}  // namespace

int main(int argc, char** argv) {
  const Args args = parse(argc, argv);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  try {
    Params params;
    load_config_file(params, args.config);
    return args.cmd == "imu" ? run_imu(args, params) : run_jitter(args, params);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "lỗi: %s\n", e.what());
    return 1;
  }
}

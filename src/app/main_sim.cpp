// drone_sim: chạy bộ điều khiển với drone quad_x450 trong Gazebo.
//
// Cần một server Gazebo đang chạy ở trạng thái DỪNG (drone_sim tự bước thời gian):
//   sim/run.sh            có giao diện, đừng bấm ▶
//   sim/run.sh -s         không giao diện
//
// Dùng:
//   drone_sim --scenario tests/sim/scenarios/hover.csv [--log out.csv]
//   drone_sim --joystick /dev/input/js0                 (tự chạy đúng thời gian thực)

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>

#include "app/config.hpp"
#include "app/logger.hpp"
#include "core/flight_loop.hpp"
#include "hal/fake/scripted_pilot.hpp"
#include "hal/gz/gz_world.hpp"
#include "hal/linux/joystick.hpp"

using namespace drone;

namespace {

volatile std::sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

struct Args {
  std::string scenario;
  std::string joystick;
  std::string log;
  std::string config = "config/flight.conf";
  double duration = 0;     // 0 = hết kịch bản / chạy mãi với tay cầm
  bool realtime = false;   // tự bật khi dùng tay cầm
};

[[noreturn]] void usage(const char* msg) {
  std::fprintf(stderr,
               "%s\n"
               "用法: drone_sim (--scenario FILE | --joystick DEV) [--log FILE] [--config FILE]\n"
               "                [--duration S] [--realtime]\n",
               msg);
  std::exit(2);
}

Args parse(int argc, char** argv) {
  Args a;
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    auto val = [&]() -> std::string {
      if (i + 1 >= argc) usage(("缺少參數值：" + k).c_str());
      return argv[++i];
    };
    if (k == "--scenario") a.scenario = val();
    else if (k == "--joystick") a.joystick = val();
    else if (k == "--log") a.log = val();
    else if (k == "--config") a.config = val();
    else if (k == "--duration") a.duration = std::stod(val());
    else if (k == "--realtime") a.realtime = true;
    else usage(("無法辨識的參數：" + k).c_str());
  }
  if (a.scenario.empty() == a.joystick.empty()) usage("請在 --scenario 與 --joystick 中擇一");
  if (!a.joystick.empty()) a.realtime = true;
  if (a.log.empty()) {
    char buf[64];
    const std::time_t now = std::time(nullptr);
    std::strftime(buf, sizeof buf, "logs/sim_%Y%m%d_%H%M%S.csv", std::localtime(&now));
    a.log = buf;
  }
  return a;
}

}  // namespace

int main(int argc, char** argv) {
  const Args args = parse(argc, argv);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  try {
    Params params;
    load_config_file(params, args.config);

    GzWorld world(GzOptions{});
    if (!world.wait_ready(60)) {
      std::fprintf(stderr, "Gazebo 60 秒後仍未就緒。是否已執行 sim/run.sh？\n");
      return 1;
    }

    std::unique_ptr<Scenario> scenario;
    std::unique_ptr<PilotInput> pilot;
    if (!args.scenario.empty()) {
      scenario = std::make_unique<Scenario>(Scenario::load(args.scenario));
      pilot = std::make_unique<ScriptedPilot>(*scenario, params, world);
    } else {
      pilot = std::make_unique<Joystick>(args.joystick);
    }

    const auto log_dir = std::filesystem::path(args.log).parent_path();
    if (!log_dir.empty()) std::filesystem::create_directories(log_dir);
    auto logger = std::make_unique<Logger>(args.log);

    // Sim: không phải bàn thử, cho phép FLYING (Options.bench mặc định là true).
    FlightLoop loop(params, world, world, *pilot, world, world, FlightLoop::Options{/*bench=*/false, /*hover_known_required=*/false});
    const double t0 = world.now();
    const double end = scenario ? t0 + scenario->end_time()
                                : (args.duration > 0 ? t0 + args.duration : 1e18);
    const double hard_end = args.duration > 0 ? t0 + args.duration : 1e18;
    const auto wall0 = std::chrono::steady_clock::now();

    std::string last_reason;
    FlightState last_state = FlightState::Disarmed;
    long steps = 0;
    while (!g_stop && world.now() < end && world.now() < hard_end) {
      if (scenario) {
        const ScenarioRow& row = scenario->at(world.now() - t0);
        world.set_imu_drop(!row.imu_ok);
        world.set_motor_fail(row.motor_fail);
        world.set_range_drop(!row.range_ok);
      }
      const CycleRecord rec = loop.step();
      logger->push({rec, world.truth()});
      ++steps;

      const std::string& reason = loop.fsm().reason();
      if (rec.state != last_state || reason != last_reason) {
        std::fprintf(stderr, "[%7.3f s] %-8s %s\n", rec.t - t0, to_string(rec.state), reason.c_str());
        last_state = rec.state;
        last_reason = reason;
      }

      if (args.realtime) {
        const auto target = wall0 + std::chrono::duration<double>(world.now() - t0);
        std::this_thread::sleep_until(target);
      }
    }

    world.write(SafetyGate::all_off());
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
    const double sim = world.now() - t0;
    const uint64_t dropped = logger->dropped();
    logger.reset();  // xả log ra file
    std::fprintf(stderr, "完成：%ld 個週期，模擬 %.2f 秒，實際耗時 %.2f 秒（×%.1f），記錄檔 %s，丟棄 %llu 筆\n",
                 steps, sim, wall, wall > 0 ? sim / wall : 0.0, args.log.c_str(),
                 static_cast<unsigned long long>(dropped));
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "錯誤：%s\n", e.what());
    return 1;
  }
}

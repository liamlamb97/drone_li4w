#pragma once
// Kịch bản test: một file CSV mô tả cần gạt, nút và lỗi giả lập theo thời gian.
// Mỗi dòng có hiệu lực từ t của nó tới dòng sau. Cột:
//   t, lx, ly, rx, ry, arm, kill, connected, imu_ok, motor_fail, range_ok
// lx, ly, rx, ry: -1..1 theo nghĩa vật lý (phải = +, lên = +).
// arm = giữ L2+R2, kill = L1, connected = tay cầm còn sóng,
// imu_ok = 0 để giả lập mất IMU, motor_fail = số motor hỏng (-1 = không),
// range_ok = 0 để giả lập mất ToF.

#include <string>
#include <vector>

#include "core/params.hpp"
#include "hal/interfaces.hpp"

namespace drone {

struct ScenarioRow {
  double t = 0;
  double lx = 0, ly = 0, rx = 0, ry = 0;
  bool arm = false, kill = false, connected = true, imu_ok = true;
  int motor_fail = -1;
  bool range_ok = true;
};

class Scenario {
 public:
  static Scenario load(const std::string& path);  // ném std::runtime_error nếu sai
  const ScenarioRow& at(double t) const;
  double end_time() const { return rows_.back().t; }

 private:
  std::vector<ScenarioRow> rows_;
};

class ScriptedPilot : public PilotInput {
 public:
  ScriptedPilot(const Scenario& sc, const Params& p, Clock& clock) : sc_(sc), p_(p), clock_(clock) {}
  RawPilot poll() override;

  // Đổi một dòng kịch bản sang trục/nút thô đúng như tay cầm thật gửi.
  static RawPilot to_raw(const ScenarioRow& row, const Params& p);

 private:
  const Scenario& sc_;
  const Params& p_;
  Clock& clock_;
};

}  // namespace drone

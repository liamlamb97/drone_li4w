#include "hal/fake/scripted_pilot.hpp"

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace drone {

namespace {

int16_t to_axis(double v) { return static_cast<int16_t>(std::lround(clamp(v, -1.0, 1.0) * 32767.0)); }

void set_axis(RawPilot& raw, int index, double v) {
  if (index >= 0 && index < RawPilot::kAxes) raw.axes[index] = to_axis(v);
}

void set_button(RawPilot& raw, int index, bool on) {
  if (on && index >= 0 && index < 32) raw.buttons |= (1u << index);
}

}  // namespace

Scenario Scenario::load(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("không mở được kịch bản: " + path);
  Scenario sc;
  std::string line;
  int lineno = 0;
  while (std::getline(in, line)) {
    ++lineno;
    if (line.empty() || line[0] == '#' || line[0] == 't') continue;  // chú thích hoặc dòng tiêu đề
    std::stringstream ss(line);
    std::string cell;
    std::vector<double> v;
    while (std::getline(ss, cell, ',')) v.push_back(std::stod(cell));
    if (v.size() != 11) {
      throw std::runtime_error(path + ":" + std::to_string(lineno) + ": cần 11 cột, có " +
                               std::to_string(v.size()));
    }
    ScenarioRow r;
    r.t = v[0]; r.lx = v[1]; r.ly = v[2]; r.rx = v[3]; r.ry = v[4];
    r.arm = v[5] != 0; r.kill = v[6] != 0; r.connected = v[7] != 0; r.imu_ok = v[8] != 0;
    r.motor_fail = static_cast<int>(v[9]);
    r.range_ok = v[10] != 0;
    if (!sc.rows_.empty() && r.t <= sc.rows_.back().t) {
      throw std::runtime_error(path + ":" + std::to_string(lineno) + ": t phải tăng dần");
    }
    sc.rows_.push_back(r);
  }
  if (sc.rows_.empty()) throw std::runtime_error("kịch bản rỗng: " + path);
  return sc;
}

const ScenarioRow& Scenario::at(double t) const {
  const ScenarioRow* cur = &rows_.front();
  for (const auto& r : rows_) {
    if (r.t > t + 1e-9) break;
    cur = &r;
  }
  return *cur;
}

RawPilot ScriptedPilot::to_raw(const ScenarioRow& row, const Params& p) {
  RawPilot raw;
  raw.connected = row.connected;
  // Quy ước trục của tay cầm thật: đẩy lên = âm.
  set_axis(raw, p.axis_yaw, row.lx);
  set_axis(raw, p.axis_climb, -row.ly);
  set_axis(raw, p.axis_roll, row.rx);
  set_axis(raw, p.axis_pitch, -row.ry);
  set_button(raw, p.button_arm_a, row.arm);
  set_button(raw, p.button_arm_b, row.arm);
  set_button(raw, p.button_kill, row.kill);
  return raw;
}

RawPilot ScriptedPilot::poll() { return to_raw(sc_.at(clock_.now()), p_); }

}  // namespace drone

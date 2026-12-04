#include "app/config.hpp"

#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace drone {

namespace {

std::string trim(const std::string& s) {
  const auto b = s.find_first_not_of(" \t\r");
  if (b == std::string::npos) return "";
  const auto e = s.find_last_not_of(" \t\r");
  return s.substr(b, e - b + 1);
}

[[noreturn]] void fail(const std::string& where, const std::string& msg) {
  throw std::runtime_error(where + ": " + msg);
}

}  // namespace

std::set<std::string> apply_config_text(Params& p, const std::string& text, const std::string& source) {
  auto dfields = p.double_fields();
  auto ifields = p.int_fields();
  auto lfields = p.int_list_fields();
  std::set<std::string> keys;
  std::istringstream in(text);
  std::string line;
  int lineno = 0;
  while (std::getline(in, line)) {
    ++lineno;
    const std::string where = source + ":" + std::to_string(lineno);
    line = trim(line.substr(0, line.find('#')));
    if (line.empty()) continue;
    const auto eq = line.find('=');
    if (eq == std::string::npos) fail(where, "thiếu '='");
    const std::string key = trim(line.substr(0, eq));
    const std::string val = trim(line.substr(eq + 1));

    if (key == "bench_mode") fail(where, "bench_mode không phải tham số: chỉ đặt từ dòng lệnh");

    bool found = false;
    for (auto& f : dfields) {
      if (key == f.name) {
        std::size_t used = 0;
        double v = 0;
        try { v = std::stod(val, &used); } catch (...) { used = 0; }
        if (used != val.size() || val.empty()) fail(where, "giá trị không phải số: " + val);
        *f.value = v;
        found = true;
      }
    }
    for (auto& f : ifields) {
      if (key == f.name) {
        std::size_t used = 0;
        int v = 0;
        try { v = std::stoi(val, &used); } catch (...) { used = 0; }
        if (used != val.size() || val.empty()) fail(where, "giá trị không phải số nguyên: " + val);
        *f.value = v;
        found = true;
      }
    }
    for (auto& f : lfields) {
      if (key != f.name) continue;
      std::vector<int> v;
      std::istringstream parts(val);
      std::string item;
      while (std::getline(parts, item, ',')) {
        item = trim(item);
        std::size_t used = 0;
        int x = 0;
        try { x = std::stoi(item, &used); } catch (...) { used = 0; }
        if (used != item.size() || item.empty()) fail(where, "phần tử không phải số nguyên: " + item);
        v.push_back(x);
      }
      if (v.size() != f.count) fail(where, key + " cần đúng " + std::to_string(f.count) + " số nguyên");
      for (std::size_t i = 0; i < f.count; ++i) f.values[i] = v[i];
      found = true;
    }
    if (!found) fail(where, "không có tham số tên '" + key + "'");
    keys.insert(key);
  }
  return keys;
}

std::set<std::string> load_config_file(Params& p, const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("không mở được config: " + path);
  std::stringstream ss;
  ss << in.rdbuf();
  return apply_config_text(p, ss.str(), path);
}

const std::vector<std::string>& required_pi_keys() {
  static const std::vector<std::string> keys = {
      "range_offset_m", "alt_max_m", "alt_unlearned_max_m", "hover_thrust_guess", "esc_nodes",
      "arm_battery_min_v", "att_kp", "rate_rp_kp", "rate_rp_ki", "rate_rp_kd", "rate_yaw_kp",
      "rate_yaw_ki", "alt_kp", "vz_kp", "vz_ki", "vz_i_limit"};
  return keys;
}

std::vector<std::string> missing_required_keys(const std::set<std::string>& read) {
  std::vector<std::string> miss;
  for (const auto& k : required_pi_keys())
    if (!read.count(k)) miss.push_back(k);
  // Tạm (§21.2): phải có tether_mode hoặc hover_tether để biết có được ARM khi chưa đo hover.
  if (!read.count("tether_mode") && !read.count("hover_tether")) miss.push_back("tether_mode");
  return miss;
}

}  // namespace drone

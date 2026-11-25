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

void apply_config_text(Params& p, const std::string& text, const std::string& source) {
  auto dfields = p.double_fields();
  auto ifields = p.int_fields();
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
    if (!found) fail(where, "không có tham số tên '" + key + "'");
  }
}

void load_config_file(Params& p, const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("không mở được config: " + path);
  std::stringstream ss;
  ss << in.rdbuf();
  apply_config_text(p, ss.str(), path);
}

}  // namespace drone

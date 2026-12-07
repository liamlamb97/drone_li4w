#include <gtest/gtest.h>

#include <array>
#include <set>
#include <string>
#include <vector>

#include "app/config.hpp"

using namespace drone;

TEST(Config, OverridesKnownKeys) {
  Params p;
  apply_config_text(p, "# chỉnh PID\nrate_rp_kp = 0.1   # mới\nbutton_kill=5\n");
  EXPECT_DOUBLE_EQ(p.rate_rp_kp, 0.1);
  EXPECT_EQ(p.button_kill, 5);
}

TEST(Config, UnknownKeyIsAnError) {
  Params p;
  EXPECT_THROW(apply_config_text(p, "rate_kp = 0.1\n"), std::runtime_error);
}

TEST(Config, BadValueIsAnError) {
  Params p;
  EXPECT_THROW(apply_config_text(p, "rate_rp_kp = 0.1x\n"), std::runtime_error);
  EXPECT_THROW(apply_config_text(p, "button_kill = 4.5\n"), std::runtime_error);
  EXPECT_THROW(apply_config_text(p, "att_kp\n"), std::runtime_error);
}

TEST(Config, ShippedFileLoads) {
  Params p;
  load_config_file(p, DRONE_SOURCE_DIR "/config/flight.conf");
}

// ---- M1 chu trình bay thật ----
#include <cctype>
#include <cstring>
#include <fstream>
#include <sstream>

namespace {

std::string slurp(const std::string& path) {
  std::ifstream in(path);
  EXPECT_TRUE(in.good()) << path;
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

bool has_label(const std::string& s) {
  return s.find("[do_thuc_te]") != std::string::npos || s.find("[chon]") != std::string::npos ||
         s.find("[uoc_luong]") != std::string::npos || s.find("[chua_biet]") != std::string::npos ||
         s.find("goal") != std::string::npos;
}

}  // namespace

TEST(AT9_Config, IntListParsed) {
  Params p;
  const auto keys = apply_config_text(p, "esc_nodes = 10, 11,12 ,13\nrate_rp_kp = 0.2\n");
  EXPECT_EQ(p.esc_nodes, (std::array<int, 4>{10, 11, 12, 13}));
  EXPECT_EQ(keys, (std::set<std::string>{"esc_nodes", "rate_rp_kp"}));
  EXPECT_THROW(apply_config_text(p, "esc_nodes = 1,2,3\n"), std::runtime_error);
  EXPECT_THROW(apply_config_text(p, "esc_nodes = 1,2,3,4,5\n"), std::runtime_error);
  EXPECT_THROW(apply_config_text(p, "esc_nodes = 1,2,x,4\n"), std::runtime_error);
}

TEST(AT9_Config, BenchKeyInFileIsError) {
  Params p;
  EXPECT_THROW(apply_config_text(p, "bench_mode = 1\n"), std::runtime_error);
  EXPECT_THROW(apply_config_text(p, "bench_mode = 0\n"), std::runtime_error);
}

TEST(AT9_Config, MissingRequiredKeyExit2) {
  // drone_pi run thoát mã 2 khi danh sách này khác rỗng (nối dây ở M6).
  Params p;
  const auto full = apply_config_text(p, slurp(DRONE_SOURCE_DIR "/config/pi.conf"));
  EXPECT_TRUE(missing_required_keys(full).empty());
  for (const std::string& k : required_pi_keys()) {
    auto fewer = full;
    fewer.erase(k);
    const auto miss = missing_required_keys(fewer);
    ASSERT_EQ(miss.size(), 1u) << k;
    EXPECT_EQ(miss[0], k);
  }
  // Một trong hai: tether_mode hoặc hover_tether.
  auto none = full;
  none.erase("tether_mode");
  EXPECT_FALSE(missing_required_keys(none).empty());
  none.insert("hover_tether");
  EXPECT_TRUE(missing_required_keys(none).empty());
  EXPECT_FALSE(missing_required_keys({}).empty());
}

TEST(RB3_Conf, PiConfOffset0p012AndTof30Hz) {
  Params p;
  load_config_file(p, DRONE_SOURCE_DIR "/config/flight.conf");
  load_config_file(p, DRONE_SOURCE_DIR "/config/pi.conf");
  EXPECT_DOUBLE_EQ(p.range_offset_m, 0.012);
  EXPECT_DOUBLE_EQ(p.tof_hz, 30);
  EXPECT_EQ(p.esc_nodes, (std::array<int, 4>{69, 66, 67, 68}));
  EXPECT_DOUBLE_EQ(p.hover_thrust_guess, 0.38);
  EXPECT_DOUBLE_EQ(p.alt_max_m, 0.6);
  EXPECT_DOUBLE_EQ(p.alt_unlearned_max_m, 0.3);
  EXPECT_DOUBLE_EQ(p.arm_battery_min_v, 11);
  // PID thật = sim x 0.6 (goal §7).
  const Params sim;
  EXPECT_NEAR(p.rate_rp_kp, sim.rate_rp_kp * 0.6, 1e-12);
  EXPECT_NEAR(p.vz_kp, sim.vz_kp * 0.6, 1e-12);
  EXPECT_NEAR(p.att_kp, sim.att_kp * 0.6, 1e-12);
}

// Dòng khai báo trường `double|int tên =` (cùng ý với ^\s*(double|int)\s+(\w+)\s*=). Không dùng std::regex:
// libstdc++ 13 báo -Wmaybe-uninitialized giả trong regex khi biên dịch với sanitizer + -Werror.
static bool parse_field(const std::string& line, std::string* name) {
  const size_t i = line.find_first_not_of(" \t");
  if (i == std::string::npos) return false;
  for (const char* type : {"double", "int"}) {
    const size_t n = std::strlen(type);
    if (line.compare(i, n, type) != 0) continue;
    size_t j = i + n;
    if (j >= line.size() || !std::isspace(static_cast<unsigned char>(line[j]))) continue;
    j = line.find_first_not_of(" \t", j);
    if (j == std::string::npos) continue;
    size_t k = j;
    while (k < line.size() && (std::isalnum(static_cast<unsigned char>(line[k])) || line[k] == '_')) ++k;
    if (k == j) continue;
    const size_t eq = line.find_first_not_of(" \t", k);
    if (eq == std::string::npos || line[eq] != '=') continue;
    *name = line.substr(j, k - j);
    return true;
  }
  return false;
}

TEST(RB7_Labels, EveryParamFieldHasOriginLabel) {
  const std::string text = slurp(DRONE_SOURCE_DIR "/src/core/params.hpp");
  std::istringstream in(text);
  std::string line;
  std::vector<std::string> comment_block;  // các dòng chú thích liền kề phía trên
  int n_fields = 0;
  std::vector<std::string> bad;
  while (std::getline(in, line)) {
    std::string field_name;
    if (parse_field(line, &field_name)) {
      ++n_fields;
      bool ok = has_label(line);
      for (const auto& c : comment_block) ok = ok || has_label(c);
      if (!ok) bad.push_back(field_name);
      comment_block.clear();
    } else if (line.find_first_not_of(" \t") != std::string::npos &&
               line.compare(line.find_first_not_of(" \t"), 2, "//") == 0) {
      comment_block.push_back(line);
    } else {
      comment_block.clear();
    }
  }
  EXPECT_GT(n_fields, 100);
  std::string names;
  for (const auto& b : bad) names += b + " ";
  EXPECT_TRUE(bad.empty()) << "thiếu nhãn nguồn: " << names;
}

TEST(RB7_Labels, PiConfKeysAllLabeled) {
  const std::string text = slurp(DRONE_SOURCE_DIR "/config/pi.conf");
  std::istringstream in(text);
  std::string line;
  int n = 0;
  while (std::getline(in, line)) {
    const auto first = line.find_first_not_of(" \t");
    if (first == std::string::npos || line[first] == '#') continue;
    ++n;
    EXPECT_TRUE(has_label(line.substr(line.find('#') == std::string::npos ? line.size() : line.find('#'))))
        << "pi.conf thiếu nhãn: " << line;
  }
  EXPECT_GE(n, 17);
}

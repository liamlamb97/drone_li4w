#include <gtest/gtest.h>

#include <algorithm>

#include <cmath>
#include <cstring>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "app/logger.hpp"

using namespace drone;

namespace {

// Tách một dòng CSV có trường đặt trong dấu nháy kép ("" = một dấu nháy).
std::vector<std::string> split_csv(const std::string& line) {
  std::vector<std::string> out;
  std::string cur;
  bool quoted = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (quoted) {
      if (c == '"' && i + 1 < line.size() && line[i + 1] == '"') { cur += '"'; ++i; }
      else if (c == '"') quoted = false;
      else cur += c;
    } else if (c == '"') quoted = true;
    else if (c == ',') { out.push_back(cur); cur.clear(); }
    else cur += c;
  }
  out.push_back(cur);
  return out;
}

std::vector<std::string> split_plain(const std::string& s) {
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string tok;
  while (std::getline(ss, tok, ',')) out.push_back(tok);
  return out;
}

void set_reason(CycleRecord& c, const char* text) {
  c.reason.fill('\0');
  std::strncpy(c.reason.data(), text, c.reason.size() - 1);
}

// Ghi các dòng bằng Logger thật rồi đọc lại (hủy Logger = xả hết).
std::vector<std::string> write_rows(const std::vector<LogRow>& rows) {
  // ctest -j chạy mỗi test một tiến trình: tên file phải riêng theo tiến trình.
  const auto path = std::filesystem::temp_directory_path() /
                    ("drone_test_logger_" + std::to_string(::getpid()) + ".csv");
  {
    Logger lg(path.string());
    for (const LogRow& r : rows) EXPECT_TRUE(lg.push(r));
  }
  std::ifstream f(path);
  std::vector<std::string> lines;
  std::string l;
  while (std::getline(f, l)) lines.push_back(l);
  std::filesystem::remove(path);
  return lines;
}

const char* kOldHeader =
    "t,state,imu_ok,imu_fault,loop_fault,"
    "gx,gy,gz,ax,ay,az,roll,pitch,yaw,"
    "range_new,alt_valid,alt,vz,h_sp,vz_sp,"
    "link_ok,climb,roll_sp,pitch_sp,yaw_rate_sp,arm_combo,kill,"
    "rate_sp_x,rate_sp_y,rate_sp_z,u_x,u_y,u_z,collective,m0,m1,m2,m3,cycle_s,"
    "true_roll,true_pitch,true_yaw,true_alt";

}  // namespace

TEST(TC8_Log, OldColumnsPrefixUnchanged) {
  const std::string h = Logger::header();
  const std::string old = kOldHeader;
  ASSERT_EQ(split_plain(old).size(), 43u);
  EXPECT_EQ(h.substr(0, old.size()), old);
  EXPECT_EQ(h[old.size()], ',') << "cột mới nối tiếp ngay sau cột cũ";
}

TEST(TC8_Log, NewColumnsAtEndInOrder) {
  std::string expect = "range_m";
  for (const char* g : {"esc_cmd", "esc_rpm", "esc_pct", "esc_v", "esc_err", "esc_age"})
    for (int i = 1; i <= 4; ++i) expect += "," + std::string(g) + std::to_string(i);
  expect += ",batt_v,batt_low_warn,esc_ready,esc_spinning,esc_stalled,armed_sent,reason";
  expect += ",alt_mode,hover_ref,hover_learned,accel_bias_z,fb_r,td_suspect,td_confirm,vz_at_loss,vib_sigma";
  std::string h = Logger::header();
  while (!h.empty() && (h.back() == '\n' || h.back() == '\r')) h.pop_back();
  const auto cols = split_plain(h);
  const auto want = split_plain(expect);
  ASSERT_EQ(cols.size(), 43u + want.size());
  EXPECT_EQ(std::vector<std::string>(cols.begin() + 43, cols.end()), want);
}

TEST(TC8_Log, RowFieldCountEqualsHeader) {
  LogRow r;
  set_reason(r.c, "ESC lỗi: M2 (node 66), mất \"esc.Status\"");
  const auto lines = write_rows({r, LogRow{}});
  ASSERT_EQ(lines.size(), 3u);
  const std::size_t n = split_plain(lines[0]).size();
  EXPECT_EQ(split_csv(lines[1]).size(), n);
  EXPECT_EQ(split_csv(lines[2]).size(), n);
}

TEST(TC8_Log, EscValuesRoundTrip) {
  LogRow r;
  r.c.range_m = 0.482;
  r.c.state = FlightState::Starting;
  r.c.esc_detail[0] = {757, 1860, 9, 11.9, 0, 0.012};
  r.c.esc_detail[3] = {800, 2000, 10, 11.8, 7, 0.03};
  r.c.esc.battery_v = 11;
  r.c.esc.ready = true;
  r.c.esc.spinning = false;
  r.c.esc.stalled = true;
  r.c.batt_low_warn = true;
  r.c.armed_sent = true;
  const auto lines = write_rows({r});
  ASSERT_EQ(lines.size(), 2u);
  const auto head = split_plain(lines[0]);
  const auto row = split_csv(lines[1]);
  ASSERT_EQ(head.size(), row.size());
  auto col = [&](const std::string& name) {
    for (std::size_t i = 0; i < head.size(); ++i)
      if (head[i] == name) return row[i];
    ADD_FAILURE() << "thiếu cột " << name;
    return std::string();
  };
  EXPECT_EQ(col("state"), "STARTING");
  EXPECT_NEAR(std::stod(col("range_m")), 0.482, 1e-3);
  EXPECT_EQ(std::stoi(col("esc_cmd1")), 757);
  EXPECT_EQ(std::stoi(col("esc_rpm1")), 1860);
  EXPECT_EQ(std::stoi(col("esc_pct1")), 9);
  EXPECT_NEAR(std::stod(col("esc_v1")), 11.9, 1e-3);
  EXPECT_NEAR(std::stod(col("esc_age1")), 0.012, 1e-4);
  EXPECT_EQ(std::stoi(col("esc_rpm4")), 2000);
  EXPECT_EQ(std::stoi(col("esc_err4")), 7);
  EXPECT_NEAR(std::stod(col("batt_v")), 11.0, 1e-3);
  EXPECT_EQ(col("batt_low_warn"), "1");
  EXPECT_EQ(col("esc_ready"), "1");
  EXPECT_EQ(col("esc_spinning"), "0");
  EXPECT_EQ(col("esc_stalled"), "1");
  EXPECT_EQ(col("armed_sent"), "1");
}

TEST(TC8_Log, NoRangeSampleIsEmptyOrNan) {
  LogRow r;  // range_m mặc định = NaN
  const auto lines = write_rows({r});
  const auto head = split_plain(lines[0]);
  const auto row = split_csv(lines[1]);
  for (std::size_t i = 0; i < head.size(); ++i) {
    if (head[i] == "range_m") {
      EXPECT_TRUE(row[i].empty() || row[i] == "nan") << row[i];
    }
  }
}

TEST(TC8_Log, ReasonIsCsvEscaped) {
  LogRow r;
  set_reason(r.c, "ESC lỗi: M3 (node 67), \"mất\"\nxuống dòng");
  const auto lines = write_rows({r});
  ASSERT_EQ(lines.size(), 2u) << "xuống dòng trong lý do không được tách dòng log";
  const auto head = split_plain(lines[0]);
  const auto row = split_csv(lines[1]);
  ASSERT_EQ(row.size(), head.size());
  const auto at = std::find(head.begin(), head.end(), "reason") - head.begin();
  EXPECT_EQ(row[static_cast<std::size_t>(at)], "ESC lỗi: M3 (node 67), \"mất\" xuống dòng");
}

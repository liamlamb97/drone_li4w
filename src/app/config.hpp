#pragma once
// Đọc config/flight.conf: mỗi dòng "tên = giá_trị", '#' là chú thích.
// Tên không có trong Params, hoặc giá trị không đọc được → ném std::runtime_error,
// để gõ sai không bị âm thầm bỏ qua.

#include <set>
#include <string>
#include <vector>

#include "core/params.hpp"

namespace drone {

// Trả tập khóa đã đọc. Danh sách số nguyên: "esc_nodes = 69,66,67,68" (đúng số phần tử).
// Khóa "bench_mode" luôn là lỗi: bench chỉ đặt từ dòng lệnh (FlightLoop::Options).
std::set<std::string> apply_config_text(Params& p, const std::string& text,
                                        const std::string& source = "config");
std::set<std::string> load_config_file(Params& p, const std::string& path);

// Khóa BẮT BUỘC trong config/pi.conf (cộng: tether_mode hoặc hover_tether).
const std::vector<std::string>& required_pi_keys();
// Các khóa bắt buộc chưa có trong tập khóa đã đọc (rỗng = đủ).
std::vector<std::string> missing_required_keys(const std::set<std::string>& read);

}  // namespace drone

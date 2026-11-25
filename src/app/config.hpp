#pragma once
// Đọc config/flight.conf: mỗi dòng "tên = giá_trị", '#' là chú thích.
// Tên không có trong Params, hoặc giá trị không đọc được → ném std::runtime_error,
// để gõ sai không bị âm thầm bỏ qua.

#include <string>

#include "core/params.hpp"

namespace drone {

void apply_config_text(Params& p, const std::string& text, const std::string& source = "config");
void load_config_file(Params& p, const std::string& path);

}  // namespace drone

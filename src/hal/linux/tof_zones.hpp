#pragma once
// Từ các vùng của ToF nhiều vùng (VL53L8CX) ra một khoảng cách xuống sàn. Thuần: không I/O, không cần driver ST.
//
// Vùng hợp lệ: có mục tiêu, status 5 hoặc 9 (ULD: đo tốt), khoảng cách > 0.
//   ≥ min_valid vùng hợp lệ                     → trung vị
//   ít hơn, nhưng ≥ 1 vùng và MỌI vùng < near_ground_m → trung vị (đang đứng trên sàn: cảm biến gắn dưới
//                                                  bụng chỉ cách sàn ~13 mm, dưới tầm đo tối thiểu, đa số vùng
//                                                  báo không hợp lệ; đo 2026-12-02)
//   còn lại                                     → không có số đo

#include <cstdint>
#include <optional>
#include <vector>

namespace drone::tof {

struct Zone {
  int16_t distance_mm = 0;
  uint8_t status = 255;
  bool has_target = false;
};

struct ZoneRule {
  int min_valid = 4;            // vùng (trên 16 ở 4×4)
  double near_ground_m = 0.05;  // m
};

std::optional<double> range_from_zones(const std::vector<Zone>& zones, const ZoneRule& rule);  // m

}  // namespace drone::tof

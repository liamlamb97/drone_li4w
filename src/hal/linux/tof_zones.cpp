#include "hal/linux/tof_zones.hpp"

#include <algorithm>

namespace drone::tof {

std::optional<double> range_from_zones(const std::vector<Zone>& zones, const ZoneRule& rule) {
  std::vector<int> d;
  d.reserve(zones.size());
  for (const Zone& z : zones)
    if (z.has_target && (z.status == 5 || z.status == 9) && z.distance_mm > 0) d.push_back(z.distance_mm);
  if (d.empty()) return std::nullopt;
  std::sort(d.begin(), d.end());
  const double median_m = (d.size() % 2 ? d[d.size() / 2] : 0.5 * (d[d.size() / 2 - 1] + d[d.size() / 2])) / 1000.0;
  if (static_cast<int>(d.size()) >= rule.min_valid) return median_m;
  if (d.back() / 1000.0 < rule.near_ground_m) return median_m;  // ít vùng, tất cả sát sàn
  return std::nullopt;
}

}  // namespace drone::tof

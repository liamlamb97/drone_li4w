---
tags: [drone_li4w, arch]
---
# Đường tham số + lint nhãn nguồn

params.yaml → gen_model.py → model.sdf + hal.conf (có sim.truth_wait_s). check_model kiểm các số trùng nhau, flow.latency_s ≤ flow_max_latency_s, flow_timeout_s + chu kỳ vòng < 0.2 s. Lint chỉ nhận [chon]/[uoc_luong]/[chua_biet], quét cả constexpr kGyroHist trong params.hpp (K1). check_model.py chỉ chạy trên server Gazebo riêng, không cùng main_sim hay phần cứng (K2).

Đáp ứng: [[TC2]] [[RB4]] [[RB6]]

File: sim/tools/gen_model.py, sim/tools/check_model.py, tests/lint/check_param_sources.py, sim/check.sh

Chi tiết: [[architecture]] §2.7, §6

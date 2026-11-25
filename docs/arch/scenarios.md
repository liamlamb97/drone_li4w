---
tags: [drone_li4w, arch]
---
# Kịch bản Gazebo + bộ chấm

CSV 13 cột (r1, flow_fault). 11 kịch bản mới, sửa hover/kill. Mọi kịch bản kiểm thêm truth_lag và số bản ghi bị bỏ.

Đáp ứng: [[TC1]] [[TC2]] [[TC3]] [[TC4]] [[TC5]] [[TC6]] [[TC7]] [[TC8]] [[TC9]] [[AT1]] [[AT2]] [[AT3]] [[AT4]]

File: tests/sim/run_scenarios.py, tests/sim/scenarios/*.csv, src/hal/fake/scripted_pilot.{hpp,cpp}

Chi tiết: [[architecture]] §2.14, §7, §8

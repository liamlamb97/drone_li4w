---
tags: [drone_li4w, arch]
---
# Logger + CycleRecord

Thêm 53 cột vào cuối log: chế độ, flow, ước lượng (có nav_lock_why 0–4, F25, §14e), điểm đặt, Truth (vị trí/vận tốc thật, rpm), truth_lag.

Đáp ứng: [[TC3]] [[TC4]] [[TC5]] [[TC6]] [[TC7]] [[TC9]] [[AT3]]

File: src/app/logger.{hpp,cpp}, src/core/flight_loop.hpp

Chi tiết: [[architecture]] §2.13

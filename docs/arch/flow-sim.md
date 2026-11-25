---
tags: [drone_li4w, arch]
---
# FlowSim (PMW3901 giả)

Optical flow giả, thuần C++ (thư viện drone_sim_models, luôn build, không gz — F16): lượng tử hoá mang phần dư, nhiễu (rút 1 lần mỗi mẫu), bias hằng 0.003 rad/s cả 2 trục (không trôi, không hạ để vừa TC5), sai tỉ lệ, trễ, 4 loại lỗi áp lúc take(). Rác (fault 2) là một bước hằng +2.5 rad/s, không có dạng tăng dần; bộ phát hiện bước nhảy dựa vào đúng điều này, ramp là giới hạn còn lại ghi R15 (§14e), không sửa mô hình cho vừa. Hạt giống lấy từ GZ_SEED.

Đáp ứng: [[TC5]] [[TC6]] [[TC7]] [[AT3]] [[RB1]] [[RB2]]

File: src/hal/gz/sim_models.{hpp,cpp}, CMakeLists.txt (target drone_sim_models)

Chi tiết: [[architecture]] §2.6, §4.1

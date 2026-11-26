---
tags: [drone_li4w, arch]
---
# NavEstimator

Lọc bù bậc 2 ước lượng vận tốc/vị trí ngang từ flow + IMU + độ cao. Cổng NIS theo phương sai P_v, nhưng trong lúc loại liên tiếp cổng dùng P_gate_ cố định từ mẫu bị loại đầu, không nới theo P_v (F26; mẫu đầu sau khoảng trống ở d ≥ 0.8 m chốt lại theo P_v), flow_min_updates, hết hạn flow_timeout_s = 0.18 s theo tem FlowSample.t (AT3 chấm ≤ 0.2 s), khoá tới lần arm sau khi gặp rác, khi đang bay mà quá flow_silence_lock_s = 1 s không nhận mẫu nào (F25), khi hai mẫu liền nhau có tốc độ ảnh đã bù quay lệch quá flow_jump_max_rad_s = 1.25 rad/s (Jump, chạy cả ARMED trên đất sau khởi tạo), hoặc khi đang bay mà flow có lại sau khoảng trống ở d < flow_gap_min_d_m = 0.8 m (LowGap) (§14e: bịt lỗ d nhỏ của cổng NIS; còn lại ghi R15: rác tăng dần chậm, bước nhỏ, ngoài vùng E1 sát đất, phần cứng thật ở h 2–5 cm; F26: ngoài E1 ở d < 0.45 m ngang / 0.55 m đang hạ thì NIS dự phòng còn lọt (người dùng chấp nhận 2026-11-26), khoảng trống 0.3–1 s rồi rác ở d 0.8–2 m còn lọt tới 6–16% (chưa chấp nhận, §15.10); rác bắt đầu trên đất vẫn bị hiệu chuẩn chặn), chỉ khởi tạo khi ARMED trên đất (F18). Trừ bias flow do [[flow-bias-cal]] hiệu chuẩn trên đất (F23); reset() lúc arm không xoá hiệu chuẩn. Trạng thái: chưa hiệu chuẩn, chưa khởi tạo, NotInit (đã cất cánh mà chưa khởi tạo), đang nhận, hợp lệ, hết hạn, khoá (lý do rác, im lặng, bước nhảy hoặc khoảng trống khi bay thấp; cột nav_lock_why 1–4) (F22, F25, §14e). Chuỗi bước nhảy (jump_prev_*) bị reset() xoá. predict() nhận in_flight. kGyroHist là constexpr trong params.hpp (K1).

Đáp ứng: [[TC5]] [[TC6]] [[TC7]] [[AT3]] [[RB2]] [[RB3]]

File: src/core/nav_estimator.{hpp,cpp}

Chi tiết: [[architecture]] §2.8, §4.1, §4.2

---
tags: [drone_li4w, arch]
---
# NavEstimator

Lọc bù bậc 2 ước lượng vận tốc/vị trí ngang từ flow + IMU + độ cao. Cổng NIS theo phương sai P_v, flow_min_updates, hết hạn flow_timeout_s = 0.18 s theo tem FlowSample.t (AT3 chấm ≤ 0.2 s), khoá tới lần arm sau khi gặp rác hoặc khi đang bay mà quá flow_silence_lock_s = 1 s không nhận mẫu nào (F25: bịt lỗ im lặng dài rồi rác; ở d < 0.54 m cổng NIS không loại được rác sau im lặng < 1 s, ghi R15), chỉ khởi tạo khi ARMED trên đất (F18). Trừ bias flow do [[flow-bias-cal]] hiệu chuẩn trên đất (F23); reset() lúc arm không xoá hiệu chuẩn. Trạng thái: chưa hiệu chuẩn, chưa khởi tạo, NotInit (đã cất cánh mà chưa khởi tạo), đang nhận, hợp lệ, hết hạn, khoá (lý do rác hoặc im lặng, cột nav_lock_why) (F22, F25). predict() nhận in_flight. kGyroHist là constexpr trong params.hpp (K1).

Đáp ứng: [[TC5]] [[TC6]] [[TC7]] [[AT3]] [[RB2]] [[RB3]]

File: src/core/nav_estimator.{hpp,cpp}

Chi tiết: [[architecture]] §2.8, §4.1, §4.2

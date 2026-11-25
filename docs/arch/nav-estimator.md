---
tags: [drone_li4w, arch]
---
# NavEstimator

Lọc bù bậc 2 ước lượng vận tốc/vị trí ngang từ flow + IMU + độ cao. Cổng NIS theo phương sai P_v, flow_min_updates, hết hạn flow_timeout_s = 0.18 s theo tem FlowSample.t (AT3 chấm ≤ 0.2 s), khoá khi gặp rác, chỉ khởi tạo khi ARMED trên đất (F18). Trừ bias flow do [[flow-bias-cal]] hiệu chuẩn trên đất (F23); reset() lúc arm không xoá hiệu chuẩn. Trạng thái: chưa hiệu chuẩn, chưa khởi tạo, NotInit (đã cất cánh mà chưa khởi tạo), đang nhận, hợp lệ, hết hạn, khoá (F22).

Đáp ứng: [[TC5]] [[TC6]] [[TC7]] [[AT3]] [[RB2]] [[RB3]]

File: src/core/nav_estimator.{hpp,cpp}

Chi tiết: [[architecture]] §2.8, §4.1, §4.2

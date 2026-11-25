---
tags: [drone_li4w, arch]
---
# NavEstimator

Lọc bù bậc 2 ước lượng vận tốc/vị trí ngang từ flow + IMU + độ cao. Cổng NIS theo phương sai P_v, flow_min_updates, hết hạn 0.2 s theo tem FlowSample.t, khoá khi gặp rác.

Đáp ứng: [[TC5]] [[TC6]] [[TC7]] [[AT3]] [[RB2]] [[RB3]]

File: src/core/nav_estimator.{hpp,cpp}

Chi tiết: [[architecture]] §2.8, §4.1, §4.2

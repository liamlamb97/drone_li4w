---
tags: [drone_li4w, arch]
---
# FlowBiasCalibrator

Hiệu chuẩn bias optical flow khi drone đứng yên trên đất (F23, phương án a của người dùng). Chạy ở DISARMED và ARMED khi gyro đã hiệu chuẩn (gyro_cal_.ready(), F24: mọi mẫu trước đó bị bỏ), gyro yên và ToF trong tầm (d ≥ flow_min_range_m). Mốc kịch bản: gyro xong ≈ 2 s, flow xong ≈ 22 s, cất cánh 24 s. Lấy trung bình cộng tốc độ ảnh đã bù quay trong flow_cal_s = 20 s, rồi trừ đi khi bay. Còn sót σ/√N ≈ 0.0011 rad/s mỗi trục (FlowSim: bias hằng 0.003 rad/s, không trôi). Bias lớn hơn flow_bias_max_rad_s = 0.02 rad/s thì từ chối, R1 bị từ chối cả chuyến bay. NavEstimator::reset() lúc arm không xoá kết quả. Không phải điều kiện để arm. Rác bắt đầu trên đất sau khi khởi tạo bị bộ phát hiện bước nhảy (§14e) bắt trước ở mẫu đầu; mẫu rác vẫn vào hiệu chuẩn nên cal_ok cũng rơi nếu drone còn trên đất ≥ 0.15 s; rác bật sát lúc cất cánh thì cal_ok giữ 1 và chỉ Jump chặn. Chỉ dùng cảm biến giả (RB2).

Đáp ứng: [[TC5]] [[AT3]] [[RB2]] [[RB3]] [[RB4]]

File: src/core/nav_estimator.{hpp,cpp} (thành viên của NavEstimator), tests/unit/test_nav_estimator.cpp

Chi tiết: [[architecture]] §2.8, §4.1, §4.2, §7.2

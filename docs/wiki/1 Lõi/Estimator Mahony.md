---
tags:
  - drone_li4w
  - xong
  - loi
---

# Estimator Mahony

Bộ lọc Mahony ước lượng tư thế (quaternion thân FRD → đất NED) từ gyro + accel, kèm hiệu chuẩn bias gyro 2 s trước khi arm.

- `mahony_kp` 1.0 khi đất, `mahony_kp_flight` 0.05 khi bay: khi bay accel đo lực đẩy, không thấy độ nghiêng.
- Code: `src/core/estimator.{hpp,cpp}`; test `test_estimator`.
- Bài học: [[Bias gyro làm nghiêng dần]], [[Roll 20 độ thành 29 độ]].
- Tham số ở [[Params]]. Chủ đề học tiếp: Mahony và điều khiển tầng.

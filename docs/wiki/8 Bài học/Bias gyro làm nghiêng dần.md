---
tags:
  - drone_li4w
  - xong
  - baihoc
---

# Bias gyro làm nghiêng dần

- **Triệu chứng:** Drone nghiêng dần mà ước lượng vẫn báo 0°.
- **Nguyên nhân gốc:** Bias gyro ~0.4°/s, và khi bay accel không thấy độ nghiêng.
- **Cách sửa:** Hiệu chuẩn gyro 2 s trước khi arm.
- **Bài học:** Khi bay, chỉ gyro biết tư thế.

Liên quan: [[Estimator Mahony]], [[State machine]], [[Bài học]].

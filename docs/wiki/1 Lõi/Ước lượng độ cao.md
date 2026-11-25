---
tags:
  - drone_li4w
  - xong
  - loi
---

# Ước lượng độ cao

Lọc bù bậc 3: ghép accel (nhanh, trôi) với ToF (chậm, ổn định), ra độ cao, v_z và bias accel. `alt_tau_s` 0.5 s.

- Bỏ mẫu NaN, mẫu lệch dự đoán > 0.5 m, mẫu khi nghiêng > 35°.
- Code: `src/core/altitude_estimator.{hpp,cpp}`; test `test_altitude`.
- Nguồn đo: [[VL53L1X ToF]] (trên Pi chưa có).
- Bài học: [[ToF NaN không cất cánh được]], [[Mất độ cao khi gạt chéo]].

---
tags:
  - drone_li4w
  - xong
  - loi
---

# Điều khiển độ cao

Hai vòng: P độ cao (`alt_kp` 1.0) → PI vận tốc đứng (`vz_kp` 0.3, `vz_ki` 0.1) → ga tổng. Tích phân tự học ga hover. Trần 2.5 m, giảm tốc từ trước khi tới trần.

- Cần trái = vận tốc lên/xuống, thả cần = đứng yên ở độ cao đó.
- Code: `src/core/altitude_controller.{hpp,cpp}`; test `test_altitude`; kịch bản `alt_hold`, `ceiling`, `land`.
- Bài học: [[Drone vọt lên 5 km]], [[Vượt trần 2.65 m]].

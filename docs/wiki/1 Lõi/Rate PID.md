---
tags:
  - drone_li4w
  - xong
  - loi
---

# Rate PID

Vòng trong: sai số tốc độ quay → mô-men. Roll/pitch PID 0.08 / 0.04 / 0.002, yaw PI 0.15 / 0.02.

- D tính trên giá trị đo, lọc 40 Hz. Chống tích luỹ: `i_limit` 0.3, chỉ tích phân khi đã bay.
- Code: `src/core/rate_controller.{hpp,cpp}`; test `test_rate_controller`.
- Lý thuyết đã học: P là lò xo, I là trí nhớ, D là phanh; sai số xác lập; integral windup. Còn mở: chọn `i_limit` 0.1 / 0.2 / 0.3.
- PID mới chỉnh cho mô hình Gazebo; drone thật phải chỉnh lại ([[Rủi ro]]).

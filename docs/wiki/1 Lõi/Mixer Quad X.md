---
tags:
  - drone_li4w
  - xong
  - loi
---

# Mixer Quad X

Mô-men roll/pitch/yaw + ga tổng → 4 motor, hệ FRD, thứ tự motor kiểu ArduPilot. Bão hoà thì hy sinh yaw trước.

Bảng dấu (roll, pitch, yaw) đã tự suy ra khi học: M1 − − +, M2 − + −, M3 + + +, M4 + − −.
Yaw đến từ mô-men phản lực của cánh.

- Code: `src/core/mixer.{hpp,cpp}`; test `test_mixer`.
- Còn phải đối chiếu nhãn tay khung với chỉ số motor trong code trước khi đi dây: [[Việc chờ quyết định]], [[Khung F450]].
- Đầu ra đi qua [[Safety gate]] tới [[MotorSink ESC]].

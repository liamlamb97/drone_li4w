---
tags:
  - drone_li4w
  - dang-lam
---

# Drone li4w

Bộ điều khiển bay quadcopter viết từ đầu bằng C++17. Chạy trong Gazebo trước, giờ đang chuyển lên Raspberry Pi 4.

## Bản đồ
- Lõi thuật toán: [[Flight loop]] nối mọi khối: [[Estimator Mahony]], [[Ước lượng độ cao]], [[Điều khiển độ cao]], [[Điều khiển góc]], [[Rate PID]], [[Mixer Quad X]], [[Pilot mapper]], [[State machine]], [[Safety gate]], [[Params]]
- Phần cứng ảo (HAL): [[Giao diện HAL]], [[Gazebo world]], [[BNO055 UART]], [[Tay cầm Linux]], [[Kịch bản giả]], [[VL53L1X ToF]], [[MotorSink ESC]]
- Chương trình: [[drone_sim]], [[drone_pi]]
- Phần cứng thật: [[Raspberry Pi 4]], [[IMU BNO055]], [[ESC B-G431B-ESC1]], [[Motor 2212 920KV]], [[Pin 3S hay 4S]], [[Khung F450]], [[Nguồn BEC]]
- Lộ trình lên Pi: [[6a Build trên Pi]] → [[6b BNO055 qua UART]] → [[6c Đo jitter]] → [[6d Cảm biến độ cao]] → [[6e Lệnh motor qua ESC]] → [[6f Nguồn và công tắc]]
- Kiểm chứng: [[Unit test]], [[Kịch bản Gazebo]], [[Đo jitter trên Pi]]
- Quản lý: [[Việc chờ quyết định]], [[Rủi ro]], [[Đã chốt 2026-11-20]], [[Bài học]]

Thiết kế chi tiết: `docs/design/controller_architecture.html`, `docs/design/system_overview.html`.

## Màu trong graph view
Đỏ = chờ bạn quyết. Cam = chờ phần cứng. Xanh dương = đang làm. Xanh lá = xong.

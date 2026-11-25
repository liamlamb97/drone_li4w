# Đo trước khi chốt kiến trúc (2a)

Ngày 2026-11-25. Không có con số nào chưa biết mà làm hai hướng kiến trúc khác nhau, nên bỏ qua phần đo.

Các điểm đã kiểm trên PC:
- Gazebo gz-sim 8.15 có sẵn hai plugin `apply-link-wrench-system` và `odometry-publisher-system` (thư mục `/opt/ros/jazzy/opt/gz_sim_vendor/lib/gz-sim-8/plugins`). Plugin odometry gửi đủ vị trí và twist ở 200 Hz.
- Mô hình motor đã có:
  - độ trễ rotor (`time_constant_up` 12.5 ms, `time_constant_down` 25 ms);
  - `rotor_drag_coefficient`, tức lực cản rotor tỉ lệ với vận tốc;
  - topic `motor_speed/<i>`, cho đọc được tốc độ quay thật của rotor.

Các tham số dưới đây còn `[uoc_luong]`, cần đo trên phần cứng thật. Chúng không làm đổi kiến trúc:
- `esc_tau_s`: đo bằng Motor Profiler hoặc thử trên bàn.
- Hệ số cản thân drone.
- Nhiễu và tần số của optical flow: lấy theo datasheet PMW3901.

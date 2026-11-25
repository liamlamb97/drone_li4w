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

## Kết quả đo M1–M3 (2026-11-25, trên PC)

Hai ứng viên kiến trúc nêu 3 điều chưa biết. Cả 3 đã đo bằng `sim/probe/probe_gz.py`: tự bật server Gazebo không giao diện, chỉ đặt tư thế và lực, không đụng phần cứng thật.

| # | Câu hỏi | Kết quả đo | Hệ quả kiến trúc |
|---|---|---|---|
| M1 | Gửi wrench `persistent` lặp lại mỗi chu kỳ thì lực được thay thế hay cộng dồn? | **Cộng dồn.** Lần gửi thứ 2 làm gia tốc tăng từ 5.6 lên 14.7 m/s². Gửi `wrench/clear` xong gia tốc vẫn còn. | **Không áp lực cản từ HAL qua apply-link-wrench được.** Lực cản thân phải tính trong vòng vật lý, bằng một plugin gz-sim riêng (hướng của ứng viên B). |
| M2 | `twist` trong odometry thuộc hệ nào? | **Hệ thân FLU.** Quay yaw 90° rồi đẩy theo +x của world thì `v.y` của thân là −0.25 m/s. | Flow giả lập và log vận tốc thật phải xoay twist từ hệ thân sang hệ world bằng quaternion của pose. |
| M3 | Topic `motor_speed/<i>` báo rad/s thật không? | **Topic này không tồn tại.** Plugin motor của gz-sim 8 không phát `motorSpeedPubTopic`. | Muốn đo tốc độ rotor cho TC3 thì thêm plugin `joint-state-publisher` (có sẵn). Vận tốc khớp rotor đã bị chia cho `rotorVelocitySlowdownSim` (= 10), nên phải nhân lại. |

---
tags:
  - drone_li4w
  - cho-quyet
---

# Việc chờ quyết định

- [x] Chọn [[Pin 3S hay 4S]]: 3S.
- [x] Giao tiếp [[MotorSink ESC]]: CAN.
- [x] Firmware ESC có CAN: bạn tự viết. Phần FOC lấy từ MCSDK (sinh project một lần trên máy Windows bằng MC Workbench và Motor Profiler). Phần CAN và an toàn viết trên Linux.
- [ ] Firmware hiện tại do đồng nghiệp làm: xin được mã nguồn không? ([[ESC B-G431B-ESC1]])
- [ ] Sao lưu firmware 3 ESC còn lại (cần đồng ý từng lần).
- [ ] Kiểm dấu trục X/Y của [[IMU BNO055]] bằng `drone_pi imu`.
- [ ] Đối chiếu nhãn motor trên [[Khung F450]] với [[Mixer Quad X]].
- [ ] [[Nguồn BEC]] cho Pi.
- [ ] Nguồn DC giới hạn dòng để thử trên bàn (phải có trước lần đầu cho motor quay).
- [ ] Phần 2 của bước 6e: chọn giao thức CAN (A / B / C) và bitrate. `can0` đang ở 125 kbit/s: có dự án nào khác đang dùng không?

# Nhật ký vòng lặp (loop-log)

| Thời điểm | Phần | ID | Lỗi | Nguyên nhân gốc | Sửa tại đâu | Commit |
|---|---|---|---|---|---|---|
| 2026-11-25 | 2c vòng 1 | TC3, TC4, AT3, TC9, TC2/RB4 | Cổng 2 KHÔNG ĐẠT: ứng viên A thắng (15 ✅ so với 12 ✅ của B) nhưng còn 1 ❌ và 3 ⚠️ | A định áp lực cản qua wrench persistent, mà M1 đo là cộng dồn. Cả A và B đều đọc topic `motor_speed`, mà M3 đo là không tồn tại. Cổng loại flow rác còn lỏng | Phần 2: giao kiến trúc sư sửa F1–F11 (`arch-review.md`) | (sau) |
| 2026-11-25 | 2c vòng 2 | TC6, TC9, AT3, TC3, RB1, RB4, an toàn | Cổng 2 KHÔNG ĐẠT: 12 ✅ / 4 ⚠️ / 3 ❌ | Cách đo đã nới ngưỡng của goal: AT3 chấm 0.215 s, TC6 nhận cả 1.3 m/s, TC9 dùng cửa sổ 0.15 s. Thư viện sim_models phụ thuộc gz. Tham số chưa có nhãn nguồn. Rác flow có ngay từ lúc arm vẫn lọt | Phần 2: F12, F14–F18 do kiến trúc sư sửa. F13 hỏi người dùng (đã chốt, ghi trong goal.md mục 7) | (sau) |
| 2026-11-25 | 2c vòng 3 | AT3 (lặp lại), TC9, TC3, TC5 | Cổng 2 KHÔNG ĐẠT: 16 ✅ / 2 ⚠️ / 1 ❌ | AT3: còn 3 kịch bản ở §8 chấm ngưỡng 0.215 s. Đây là lỗi F12 quay lại lần 2 vì lần sửa trước chưa hết. Blender giữ góc phanh 1 s khi mất flow, làm chậm việc lui về giữ góc. Ngân sách sai số TC5 thật là 0.31 m, lớn hơn ngưỡng 0.3 m | **DỪNG, hỏi người dùng** (luật bế tắc: cùng ID, cùng nguyên nhân, quay lại lần 2). Đề xuất sửa F19–F23 | (sau) |

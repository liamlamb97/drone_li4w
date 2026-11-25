# Nhật ký vòng lặp (loop-log)

| Thời điểm | Phần | ID | Lỗi | Nguyên nhân gốc | Sửa tại đâu | Commit |
|---|---|---|---|---|---|---|
| 2026-11-25 | 2c vòng 1 | TC3, TC4, AT3, TC9, TC2/RB4 | Cổng 2 KHÔNG ĐẠT: ứng viên A thắng (15 ✅ so với 12 ✅ của B) nhưng còn 1 ❌ và 3 ⚠️ | A định áp lực cản qua wrench persistent, mà M1 đo là cộng dồn. Cả A và B đều đọc topic `motor_speed`, mà M3 đo là không tồn tại. Cổng loại flow rác còn lỏng | Phần 2: giao kiến trúc sư sửa F1–F11 (`arch-review.md`) | (sau) |

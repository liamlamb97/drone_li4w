---
tags: [obs, fail, drone_li4w]
---
# Vòng 4: Cổng 2 không đạt, dừng hẳn

Trước: [[vong-3]]

- Kết quả: 17 ✅, 1 ⚠️ ([[TC5]]), 1 ❌ ([[AT3]]).
- F24 ([[TC5]]): hiệu chuẩn bias flow chưa chờ gyro hiệu chuẩn xong. Sai số thêm ~0.014 m mỗi trục.
- F25 ([[AT3]]): im lặng lâu (≥ ~4.5 s) rồi flow quay lại là rác → P_v đã nở, NIS ≈ 14.6 < 16, rác được nhận, R1 được chấp nhận, drone bay đi ~2.75 m/s. Trần `nav_pv_max` = 4.0 không chặn được.
- Nguyên nhân gốc F25: thiết kế vừa nói "P_v nở cho tới khi cổng mở là lỗ" vừa dựa vào chính cơ chế đó để nhận lại flow sau im lặng.
- Phần 2 đã bị quay về 4 lần (> 3) → luật bế tắc, dừng hỏi người dùng.

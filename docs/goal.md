# Mục tiêu: drone_li4w, mô phỏng v2 (3S, trễ ESC, lực cản, giữ vị trí)
Trạng thái: ĐÃ KHÓA (2026-11-25). Chỉ người dùng được sửa.
Chế độ quan sát: BẬT (vault mở ở `docs/`)

Bước 6e (ESC qua CAN) có yêu cầu riêng ở `docs/requirements.md` và đang tạm dừng.

## 1. Hệ thống làm gì
Vẫn là bộ điều khiển bay hiện có, bay bằng tay cầm trong Gazebo (gz sim 8.15). Có 4 thay đổi:
1. Mô hình drone khớp phần cứng thật: pin 3S, cánh 1045, motor 2212 920KV.
2. Lệnh motor có độ trễ giống ESC thật (vòng tốc độ của FOC).
3. Thân drone chịu lực cản không khí, nên khi nghiêng giữ nguyên thì drone đạt vận tốc giới hạn thay vì tăng tốc mãi.
4. **Giữ vị trí** bằng optical flow: thả cần phải thì drone đứng yên tại chỗ. Gạt cần phải thì drone bay ngang theo vận tốc tương ứng. Nút **R1** chuyển giữa *giữ vị trí* và *giữ góc*. Khi khởi động, drone ở chế độ giữ góc như hiện nay.

## 2. Ngoài phạm vi
- Chạy trên Pi và ESC thật (bước 6e đang tạm dừng).
- Gió, nhiễu loạn, hiệu ứng gần mặt đất, pin tụt áp theo thời gian.
- Bay theo waypoint, tự bay về chỗ cất cánh.
- Chỉnh PID cho drone thật.

## 3. Tiêu chí hoàn thành (ngưỡng là đề xuất, người dùng duyệt)
| ID | Tiêu chí | Ngưỡng đo được | Bằng chứng | Offline? |
|---|---|---|---|---|
| TC1 | Vẫn bay bằng tay cầm | Mode 2 như cũ: arm, cất cánh, cần trái giữ độ cao, L1 = KILL | Người dùng bay tay, có log và đồ thị | Một phần (kịch bản tay cầm giả). Người dùng bay thử |
| TC2 | Mô hình 3S + 1045 | Mọi số trong `params.yaml` có nguồn gốc ghi rõ. Ga hover trong khoảng 0.35–0.65. `sim/check.sh` PASS | Output `check.sh`, log hover | Có |
| TC3 | Trễ ESC | Bước lệnh RPM: đạt 63% sau `esc_tau_s` ±20% | Đồ thị lệnh và RPM từ log kịch bản | Có |
| TC4 | Lực cản không khí | Nghiêng cố định 15°: vận tốc ngang hội tụ, khớp công thức ±20% | Đồ thị v(t), so với v_lim tính tay | Có |
| TC5 | Giữ vị trí khi thả cần | Hover 30 s không chạm cần: lệch ngang ≤ 0.3 m so với chỗ thả | Đồ thị quỹ đạo x-y (vị trí thật) | Có |
| TC6 | Dừng khi thả cần | Bay 1.5 m/s rồi thả cần: dừng trong ≤ 1.5 m, vọt ngược ≤ 0.3 m | Đồ thị vị trí và vận tốc | Có |
| TC7 | Bám vận tốc ngang | Gạt hết cần phải: 2.0 m/s ±15%. Không vượt nghiêng tối đa | Đồ thị v ngang và góc nghiêng | Có |
| TC9 | Nút chuyển chế độ | Bấm R1: đổi giữa giữ vị trí và giữ góc, không giật góc quá 5° khi chuyển. Chế độ đang dùng ghi trong log | Log kịch bản, người dùng bay thử | Có |
| TC8 | Không làm hỏng cái cũ | 13 kịch bản cũ PASS với ngưỡng cũ (được chỉnh lại tham số). Unit test PASS | `run_scenarios.sh`, `ctest` | Có |

## 4. Ràng buộc cứng
- RB1: C++17. Lõi (`src/core/`) thuần, không phụ thuộc Gazebo. Mô hình vật lý giả (trễ ESC, lực cản, cảm biến giả) chỉ nằm ở phía mô phỏng (`sim/`, `src/hal/gz/`).
- RB2: Bộ điều khiển không được dùng vị trí hoặc vận tốc **thật** của Gazebo. Chỉ được dùng cảm biến giả lập có nhiễu: **optical flow nhìn xuống** (kiểu PMW3901, chọn 2026-11-25) kết hợp ToF độ cao đã có, cùng loại sẽ gắn trên drone thật.
- RB3: Vòng điều khiển vẫn 200 Hz. Phần thêm vào lõi phải chạy được trên Pi 4: < 0.2 ms mỗi chu kỳ.
- RB4: Mọi tham số mới nằm trong `params.hpp` / `params.yaml`, có nhãn nguồn gốc `[chon]` / `[uoc_luong]` / `[chua_biet]`.
- RB6: Pin 3S 2200 mAh, khoảng 0.19 kg `[uoc_luong]`. Cánh 1045 (10×4.5).
- RB5: Lệnh motor phía sim đi qua cùng đường đổi lực đẩy → RPM mà ESC thật sẽ dùng (bước 6e, mục 2), để sau này không phải chỉnh lại.

## 5. An toàn
- AT1: KILL (L1) vẫn tắt motor ngay trong chu kỳ bấm. Mọi lệnh motor vẫn đi qua `SafetyGate`.
- AT2: Bộ giữ vị trí không bao giờ đặt góc nghiêng tổng vượt `max_tilt_sp_deg` (30°).
- AT3: Mất cảm biến vị trí, hoặc dữ liệu của nó không hợp lệ quá 0.2 s → tự về chế độ giữ góc như hiện nay. Drone không lật, phi công vẫn điều khiển được, log ghi lý do. Kiểm bằng kịch bản mới `flow_loss`.
- AT4: Các luật an toàn cũ giữ nguyên: mất IMU, mất tay cầm, mất độ cao, lật quá 60°, trần 2.5 m.

## 6. Ưu tiên khi phải đánh đổi
an toàn > khớp phần cứng thật > giữ vị trí chính xác > cảm giác bay mượt > tốc độ mô phỏng

## 7. Câu hỏi còn mở
- Số nút R1 trên tay cầm chưa ghi lại. Mặc định là button7, suy ra từ L1 = 6, L2 = 8, R2 = 9. Sửa trong `config/flight.conf` sau khi bay thử.
- Q2 (nút chuyển chế độ) người dùng để trống, đang dùng mặc định: có nút, R1, khởi động ở giữ góc.
- **TC9, người dùng chốt 2026-11-25 (trả lời câu hỏi của giám khảo):** "giật" gồm cả hai điều kiện sau.
  1. Bấm R1 khi cần phải ở giữa: trong 1 s sau đó góc nghiêng thay đổi ≤ 5°.
  2. Bấm R1 khi đang gạt cần: góc đặt không nhảy quá 5° trong bất kỳ 0.1 s nào (đổi mượt, ≤ 50°/s). Tổng thay đổi được phép lớn.

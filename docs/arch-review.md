---
tags: [drone_li4w]
---
# Chấm kiến trúc (Cổng 2), mô phỏng v2

Thước đo: [[goal]] (đã khóa). Số đo thật: `docs/probes.md`, mục "Kết quả đo M1–M3". Ứng viên: `docs/arch-candidates/A.md`, `docs/arch-candidates/B.md`. Đã đối chiếu với code ở nhánh `bs/sim-v2` (commit `7daf561`).

## Vòng 1 (2026-11-25)

### 1. Ba số đo đè lên giả định của ứng viên

| Đo | Sự thật | A | B |
|---|---|---|---|
| M1: wrench `persistent` gửi lặp lại | **Cộng dồn**, `clear` không xoá | **Trái.** Lực cản thân đi qua `wrench/clear` + `wrench/persistent` mỗi 5 ms (§1, §2.4, §4.5). Lực sẽ tăng dần mỗi chu kỳ. Cơ chế TC4 hỏng | Đường chính đúng (plugin `drone::BodyDrag`, `AddWorldForce` trong `PreUpdate`). **Trái** ở đường lui §1.2 ("wrench từ HAL mỗi chu kỳ"), đó chính là đường M1 đã bác |
| M2: twist odometry | **Hệ thân FLU** | FlowSim nhận `v_body` từ twist: đúng. Nhưng `Truth.vel` ghi "(x, −y, −z của Gazebo)" và §4.5 còn để ngỏ "hoặc twist đã ở world": chưa chốt phép xoay | **Trái.** `on_odom` đưa twist thẳng vào `Truth::vel` (gắn nhãn NED) và vào `FlowTruth.v_ned`, không xoay thân → world. Mọi bộ chấm TC4, TC6, TC7 đọc `true_v*` sẽ sai hệ. FlowSim cũng sai khi yaw ≠ 0 hoặc khi nghiêng |
| M3: `motor_speed/<i>` | **Không tồn tại** (`gen_model.py:201` có khai báo nhưng plugin gz-sim 8 không phát) | **Trái.** `Truth.rpm_true` đọc topic này. TC3 không có số đo | **Trái.** `Truth::rpm` đọc topic này (§2.10). TC3 không có số đo |

Hệ quả: cả hai bản như đang viết đều không đo được TC3. A còn không tạo được lực cản đúng (TC4).

### 2. Bảng chấm từng ID

✅ = thiết kế đảm bảo được. ⚠️ = có cơ chế nhưng còn lỗ, phải sửa. ❌ = cơ chế sai, hoặc trái số đo.

| ID | A | Lý do (A) | B | Lý do (B) |
|---|---|---|---|---|
| TC1 | ✅ | Mode 2 không đổi, khởi động ở Angle, KILL là luật 1 | ✅ | Như A |
| TC2 | ✅ | 1.358 kg, T_max 8.3 N → t_h = 0.40. Mọi số có nhãn. `check.sh` kiểm khớp RPM | ✅ | t_h = 0.427, có lint nhãn nguồn (cần sửa: xem RB4) |
| TC3 | ⚠️ | EscLag đo được, nhưng `rpm_true` lấy từ topic không tồn tại (M3). Lọc ở 200 Hz bậc thang 5 ms, lệch so với vòng FOC liên tục | ⚠️ | Trễ đặt trong plugin ở 1 kHz (tốt), bộ chấm hồi quy ln(1−y) (tốt). Nhưng nguồn RPM vẫn là `motor_speed` (M3) |
| TC4 | ❌ | Lực cản qua apply-link-wrench persistent, mà M1 đo là cộng dồn. Plugin chỉ là "dự phòng" chưa có hợp đồng | ⚠️ | Plugin đúng cơ chế. Nhưng: `drag.linear` k1 = 0.7 cố ý "lớn hơn thực tế 2–3 lần để vừa phòng 40 m" (chỉnh vật lý để vừa tiêu chí, trái ưu tiên "khớp phần cứng thật"). `k_r` thiếu cos²θ và ω_θ. `Truth::vel` sai hệ (M2). Đường lui trái M1 |
| TC5 | ✅ | Lọc bù bậc 2, flow mang phần dư lượng tử. Ước lượng trôi ≈ 0.03 m / 30 s. Gốc chấm = vị trí thật đúng lúc vào PosHold, đúng nghĩa "chỗ thả" | ⚠️ | Kalman tốt, nhiễu flow có bias + trễ (thực hơn). Nhưng bộ chấm lấy mốc ở `t_sw + 1 s`, làm mềm "chỗ thả" của goal |
| TC6 | ✅ | Có tính quãng dừng ≈ 1.1 m (≤ 1.5 m) và vọt ngược ≈ 0.1 m. Chốt ở 0.2 m/s | ⚠️ | Không có ngân sách quãng dừng. vel_kp 1.5 + slew 2.5 m/s² + trễ góc cho ước tính ≈ 1.3–1.8 m. Chốt ở 0.3 m/s với pos_kp 0.5 làm vọt ngược sát 0.3 m. Hiện đang dựa vào lực cản bị thổi phồng để phanh. Bộ chấm đọc `true_v` sai hệ |
| TC7 | ✅ | vel_max 2.0, I bù lực cản, acc_max 4.9 m/s² (26.5°) | ⚠️ | Cơ chế đúng, nhưng `drag_ff_per_s` chỉnh theo lực cản bị thổi phồng. Bộ chấm đọc `true_v` sai hệ (M2) |
| TC8 | ✅ | CSV 13 cột, chuyển hết 13 file cũ. Cột log thêm vào cuối | ✅ | Cột mới tuỳ chọn, cột log thêm vào cuối |
| TC9 | ⚠️ | Bumpless + slew 30°/s. Nhưng kịch bản chỉ đổi chế độ lúc hover, cần ở giữa, nên phần bumpless khi đang bay chưa được thử | ⚠️ | Có đổi chế độ khi đang bay, nhưng thước đo "Δatt_sp mỗi chu kỳ ≤ 5°" đạt dễ dàng dưới slew 100°/s (một cú dốc 15° vẫn PASS) |
| RB1 | ✅ | Lõi không có gz. Vật lý giả ở `src/hal/gz/sim_models` | ✅ | Plugin ở `sim/plugins`, FlowSensorModel ở HAL |
| RB2 | ✅ | Lõi chỉ nhận Imu/Range/Flow. `Truth` chỉ vào Logger. Có lint grep | ✅ | Như A |
| RB3 | ✅ | ≈ 1–2 µs, có `bench_core` | ✅ | ≈ 1–5 µs, có `bench_pos` p99.9 |
| RB4 | ✅ | Mọi tham số mới có nhãn. Sim đi qua `hal.conf` sinh ra từ yaml (một nguồn) | ⚠️ | k1 biết là sai mà gắn `[chua_biet]`: sai nhãn. Lint nhận cả nhãn ngoài 3 nhãn của RB4 (`nhan_motor`, `datasheet`, `cong_thuc`). Đường `flow.*` sang C++ còn "file `sim_flow.conf` **hoặc** `GzOptions`", chưa chốt |
| RB5 | ✅ | `to_rpm(const SafeCommand&)` dùng chung, có STOP và `motor_rpm_min` | ✅ | `SafeCommand::rpm()` tính trong SafetyGate. Ràng buộc bằng kiểu, mạnh hơn A |
| RB6 | ✅ | Pin 3S 0.19 kg, cánh 0.254 m | ✅ | Như A |
| AT1 | ✅ | KILL luật 1. `to_rpm` chỉ nhận SafeCommand. `esc_step` chạy qua FSM thật | ✅ | KILL luật 1, có `kill_poshold`. Ghi chú: chế độ `--esc-step` lái motor bằng `SafetyGate::apply(Flying)` mà bỏ FSM (không có luật KILL). Chỉ trong sim, **không ghép** |
| AT2 | ✅ | acc_max 26.5°, rồi `limit_tilt`, rồi kẹp cuối trong FlightLoop cho mọi chế độ. LANDING = 0 | ✅ | pos_tilt_max 25°, `limit_tilt_total` trước AttitudeController cho mọi chế độ (§0 nói "trong AttitudeController" nhưng §2.5 là FlightLoop gọi: lệch lời nhưng không lỗ) |
| AT3 | ⚠️ | Hết hạn 0.2 s, về Angle ngay, không tự quay lại. Lỗ: cổng cố định ≈ 2.6 m/s ở d = 1 m nên flow rác chất lượng cao (+2.5 rad/s) **lọt qua** và kéo v̂. Hợp lệ ngay sau **một** mẫu. Chỉ thử im lặng và quality 0 | ✅ | NIS với phương sai, `flow_min_updates`, `σ_v` tối đa. Có `flow_garbage` (+2.5 rad/s) và quality thấp. Về Angle ngay khi `pos_valid` rơi, không tự quay lại. (Ngưỡng chấm 0.25 s hơi lỏng, xem F6) |
| AT4 | ✅ | Luật cũ giữ nguyên. Lưu ý: chế độ PosHold được **giữ qua LANDING → FLYING** (§3.3), nên sau mất tay cầm có thể tự trở lại PosHold | ✅ | Rời FLYING thì ép Angle. Có `link_loss_poshold` |

Tóm tắt:

| Ứng viên | ✅ | ⚠️ | ❌ |
|---|---|---|---|
| A | 15 | 3 | 1 (TC4) |
| B | 12 | 7 | 0 |

### 3. Các điểm soi riêng

**Chỉnh vật lý để vừa tiêu chí (B).** Ở §6.2, B ghi `drag.linear = 0.7` là "lớn hơn thực tế khoảng 2 đến 3 lần để v_lim ở 15° còn ~3.5 m/s, vừa phòng 40 m". TC4 chỉ đòi khớp công thức, nên số nào cũng PASS. Thổi phồng lực cản làm hỏng "khớp phần cứng thật" (ưu tiên số 2). Nó còn làm TC6 và TC7 dễ một cách giả tạo (lực cản tự phanh hộ, `drag_ff` học theo số sai). Rủi ro R1 của B ("nếu thiếu băng thông thì hạ `esc_tau_s` xuống 0.02") cùng một lỗi: đổi vật lý thay vì chỉnh bộ điều khiển. TC8 cho phép chỉnh PID, nên phải chỉnh PID.

**Phòng 300 m (A) khả thi.** `gen_model.py:256` sinh tường từ `room_size_m`. Mặt `plane` va chạm của DART là vô hạn, `<size>40 40</size>` chỉ là hình hiển thị (nên nới theo phòng cho đẹp, không bắt buộc). Quãng bay TC4 khoảng 66–90 m, dưới nửa cạnh 150 m. ToF và flow giả lấy độ cao thật trên sàn z = 0, không phụ thuộc kích thước phòng. Giá phải trả là kịch bản dài hơn (ưu tiên cuối).

**Đường tới motor.** Cả hai không né SafetyGate: A bắt `to_rpm` chỉ nhận `SafeCommand`, B tính `rpm` ngay trong SafetyGate. Lối né duy nhất thấy được là `--esc-step` của B (bỏ FSM, nên bỏ luật KILL). Không ghép lối đó.

**Fallback AT3.** Cả hai dùng một bộ đếm thời gian duy nhất ở bộ ước lượng (0.2 s), FSM chuyển Angle ngay chu kỳ thấy `valid = false`, không tự quay lại. Lỗ thật nằm ở **phát hiện** dữ liệu sai của A (cổng cố định, hợp lệ sau 1 mẫu). Bộ đếm phải tính theo tem `FlowSample.t`, không theo lúc mẫu đến (A chưa ghi rõ `last_fix_t` lấy từ đâu).

**AT2.** Cả hai kẹp nghiêng tổng lần cuối cho mọi chế độ ngay trước vòng góc. Đạt.

**RB2.** Cả hai: bộ điều khiển chỉ dùng flow giả có nhiễu + ToF + IMU. `Truth` chỉ vào log. Đạt.

**Độ rõ interface.**
- A: kiểu, đơn vị, hệ trục, chủ sở hữu trạng thái đều ghi. Quy ước dấu flow khoá bằng unit test vòng FlowSim → NavEstimator. Thứ tự luật FSM rõ.
- B cũng rõ, với các lỗi nhỏ:
  - `drag_tilt15` ghi `ry = −0.525` là "15° về trước". Theo `ScriptedPilot::to_raw` (`axis_pitch = −ry`) và `PilotMapper` (đẩy lên = âm = chúi mũi), ry âm là **ngửa mũi, bay lùi**. Bộ chấm theo độ lớn nên vẫn chạy, nhưng mô tả sai.
  - stateDiagram thiếu ARMED → FAULT. Code có cạnh này (`motors_on` gồm Armed).
  - §2.11 nói "`sim/plugins/CMakeLists.txt` thêm trước `add_compile_options`". Thật ra dòng `-Werror` nằm ở `CMakeLists.txt` gốc dòng 15, còn `sim/plugins/` chưa tồn tại.

**Sơ đồ theo chuẩn.** Cả hai có đủ: flowchart LR tổng thể, flowchart TD vòng lặp, stateDiagram-v2, công thức có đơn vị, bảng an toàn, bảng tham số có nhãn nguồn, bảng rủi ro, bảng truy vết đủ 19 ID. A còn có stateDiagram pha Move/Brake/Hold.

**RB5, không chặn cổng.** `docs/requirements.md` chỉ chốt đơn vị "Tốc độ quay (RPM)", chưa có công thức thrust → RPM. Công thức `rpm = rpm_max·√t` (cộng STOP và `motor_rpm_min` của A) là đề xuất. Cần người dùng duyệt trước bước 6e, nhưng không chặn Cổng 2.

**Tham số, không chặn cổng.** `flow.count_rad`: theo trí nhớ, firmware Bitcraze dùng `thetapix ≈ 0.717 rad / 35 px` và hệ số 0.1, tức ≈ 0.0020 rad/count. Số này ủng hộ 0.0021 của A, nhưng vẫn để `[chua_biet]` cho tới khi mở mã nguồn kiểm.

### 4. Chọn ứng viên

**Chọn A làm nền** (15 ✅ so với 12 ✅). Không phải dùng tới mục 6 để phân xử. A giữ vật lý thật (CdA 0.04 m², k1 = 0, phòng 300 m) và đã tính sẵn ngân sách TC6. Lỗi ❌ duy nhất của A (TC4) sửa được bằng cách lấy nguyên khối plugin của B, mà chính A cũng đã nêu làm dự phòng.

**Ghép từ B (cụ thể):**

| # | Lấy từ B | Thay cho khối nào của A | Vì sao |
|---|---|---|---|
| G1 | Plugin `drone::BodyDrag` (B §2.11: `ISystemConfigure` + `ISystemPreUpdate`, `Link::AddWorldForce`, `EnableVelocityChecks`) | `body_drag()` + ApplyLinkWrench trong HAL | M1. Công thức trong plugin dùng **của A**: `F = −½ρ(CdA_xy·\|v_xy\|·v_xy, CdA_z·\|v_z\|·v_z)` |
| G2 | Trễ ESC trong `MulticopterMotorModel`: `timeConstantUp = timeConstantDown = esc_tau_s` (B §4.4) | `EscLag` 200 Hz trong HAL | Lọc liên tục ở 1 kHz, giống vòng FOC hơn. Bớt một class. Chính A ghi đây là dự phòng ở R3 |
| G3 | Bộ chấm TC3 bằng hồi quy `ln(1−y)` trên y ∈ [0.1, 0.9] (B §4.4) | `t63` một điểm của A | Không nhạy lệch một dòng log |
| G4 | Cổng NIS có phương sai + `flow_min_updates` + `σ_v` tối đa (B §4.2), hoặc tương đương trên bộ lọc bù của A | Cổng cố định `flow_innov_gate_m_s` | AT3: chặn rác chất lượng cao. Vẫn giữ phần nới theo 1 count của A để không bỏ mẫu lượng tử |
| G5 | Kịch bản `flow_garbage` (fault 2 = +2.5 rad/s chất lượng cao, fault 3 = quality thấp), `kill_poshold`, `link_loss_poshold` | — | AT1, AT3, AT4 trong PosHold |
| G6 | Luật FSM "rời FLYING thì `mode = Angle`; LANDING → FLYING về Angle" (B §2.7 luật 3–4) | A giữ PosHold qua LANDING | An toàn trên hết: không tự trở lại PosHold sau sự cố |
| G7 | Lint nhãn nguồn `check_param_sources.py` (chỉ nhận `[chon]`/`[uoc_luong]`/`[chua_biet]`) | "review nhãn" | TC2, RB4: kiểm bằng máy |
| G8 | (khuyến nghị) Mô hình flow có `bias_rad_s`, `scale_err`, `latency_s` (B §2.10) | FlowSim chỉ có nhiễu trắng + lượng tử | Khớp cảm biến thật hơn. TC5 khó hơn nhưng trung thực |
| G9 | (khuyến nghị) `SafeCommand::rpm()` tính trong SafetyGate | `to_rpm(SafeCommand)` gọi ở HAL | RB5 bằng kiểu: sink không thể tự tính khác |
| G10 | (khuyến nghị) `test_poshold_closed_loop` ngoài Gazebo | — | Chỉnh PID trước khi tốn thời gian Gazebo |

**Không ghép:** `--esc-step` của B (bỏ FSM), `drag.linear` k1 = 0.7, phòng 40 m, đường lui wrench từ HAL.

### 5. Danh sách sửa bắt buộc để qua Cổng 2 (trên A + ghép)

| # | ID | Vấn đề | Cách sửa đề xuất |
|---|---|---|---|
| F1 | TC4, RB1, M1 | Lực cản qua apply-link-wrench persistent là cộng dồn | Bỏ hẳn: `DragCoeffs`/`body_drag()` trong HAL, publish `wrench/*`, `Truth.drag`, cột `drag_x..z`, nút ALW trên sơ đồ, R1 của A. Thêm plugin `sim/plugins/body_drag/` (G1), đọc `<link_name>`, `<rho>`, `<cda_xy>`, `<cda_z>` do `gen_model.py` sinh từ `params.yaml`. Không có đường lui. **Bước đầu tiên của kế hoạch**: plugin build, nạp được, và một phép thử ngược M1: lực hằng thì gia tốc hằng, không cộng dồn. Tích hợp build: `add_subdirectory(sim/plugins)` đặt **trước** `add_compile_options(... -Werror ...)` ở `CMakeLists.txt` gốc (dòng 15), và đặt `GZ_SIM_SYSTEM_PLUGIN_PATH` trong `server.sh`, `run.sh`, `check_model.py`. Bộ chấm `drag_tilt` dùng đúng công thức của plugin cộng lực cản rotor có cos²θ và ω_θ (A §4.5), θ̄ thật |
| F2 | TC3, M3 | `motor_speed/<i>` không tồn tại | Thêm plugin `gz-sim-joint-state-publisher-system` cho 4 khớp `rotor_<i>_joint`. `rpm_true = |vel_khớp| × rotorVelocitySlowdownSim (10) × 60/2π`. Xoá `motorSpeedPubTopic` trong `gen_model.py:201` và mọi subscribe `motor_speed`. Bộ chấm dùng hồi quy G3, t0 ghim vào dòng `rpm_cmd` đổi |
| F3 | TC3, RB1 | Trễ ESC lọc bậc thang 5 ms ở HAL | Theo G2: `rotor.time_constant_up/down = esc_tau_s` (một khoá trong yaml, `gen_model` ghi vào cả hai). Xoá `EscLag`, `rpm_esc`. `esc_step` giữ dạng của A (qua FSM thật: ARMED idle, rồi KILL) |
| F4 | TC4–TC7, M2 | Hệ của twist chưa chốt | Chốt trong hợp đồng GzWorld: `v_body_FRD = flu_to_frd(twist.linear)` cho FlowSim. `Truth.vel_NED = R_NED←FRD(q) · v_body_FRD`, với `q` lấy từ pose như `on_odom` đang làm. Xoá câu "hoặc twist đã ở world". Thêm vào `check_model.py` phép kiểm dấu M2 (yaw 90°, đẩy +x world → `true_vx > 0`, `true_vy ≈ 0`) |
| F5 | AT3 | Rác chất lượng cao lọt cổng; hợp lệ sau 1 mẫu | Theo G4: cổng theo phương sai (NIS ≤ `flow_gate_sigma`²) và `valid` cần `accepted ≥ flow_min_updates`. Thêm `flow_garbage` (fault 2 = +2.5 rad/s quality cao, fault 3 = quality 5). PASS: `mode` về Angle ≤ 0.2 s + 1 chu kỳ + 1 chu kỳ flow sau lúc lỗi, `hypot(vx̂, vŷ)` ≤ 1 m/s trong lúc chờ. Thêm unit test tương ứng |
| F6 | AT3 | Mốc của bộ đếm 0.2 s chưa rõ | `last_fix_t = FlowSample.t` của mẫu được nhận (không phải lúc nhận). `valid = now − last_fix_t ≤ flow_timeout_s`. Ngưỡng chấm `flow_loss`/`flow_garbage`: ≤ `flow_timeout_s + flow_period + loop_period` tính từ lúc lỗi (0.215 s với 100 Hz), không dùng 0.25 s |
| F7 | AT3, AT4, AT1 | PosHold được giữ qua LANDING → FLYING | Theo G6: vào LANDING/ARMED/FAULT/DISARMED thì `mode = Angle`, có lý do trong log. Sửa stateDiagram 3.3 cho khớp. Thêm `kill_poshold` và `link_loss_poshold` (G5) |
| F8 | TC9 | Chưa thử đổi chế độ khi đang bay; thước đo "giật" chưa định nghĩa | Định nghĩa (người dùng duyệt): trong [t_sw, t_sw + 0.15 s], `max |att_sp − att_sp(t_sw⁻)| ≤ 5°` (slew 30°/s cho 4.5°) **và** `max |tilt_true − tilt_true(t_sw)| ≤ 5°`. Lúc hover giữ thêm cửa sổ 1.0 s của A. `mode_switch` thêm hai lần đổi khi đang bay 1 m/s: Angle → PosHold khi cần giữ nguyên, và PosHold → Angle |
| F9 | TC2, RB4 | Nhãn nguồn chưa kiểm bằng máy | G7: lint chỉ nhận 3 nhãn của RB4, chạy trong `sim/check.sh`, áp cho `params.yaml` và mọi trường mới trong `params.hpp`. Thêm khoá mới: `esc_tau_s`, `body_drag.*`, `flow.*` (kể cả `bias/scale/latency` nếu theo G8), `flow_gate_sigma`, `flow_min_updates` |
| F10 | TC3, TC5–TC7 | Đồng bộ dữ liệu thật với IMU | Đưa vào hợp đồng (không để ở rủi ro): `wait_sample` chờ tem odometry **và** joint_state ≥ tem IMU rồi mới trả mẫu. Có bộ đếm lệch, ghi vào log. Bộ chấm FAIL nếu lệch > 0 hoặc `dropped` > 0 |
| F11 | mọi ID (chuẩn tài liệu) | Tài liệu A sau ghép không còn khớp | Cập nhật: sơ đồ 3.1 (BodyDrag trong khối Gazebo, motor plugin `tau = esc_tau_s`, bỏ EscLag/ALW), 3.2 (bỏ bước wrench), bảng an toàn (KILL: rotor giảm theo `esc_tau_s` trong plugin), bảng tham số (`rotor.time_constant_*`, `body_drag.*` vào plugin, nguồn gốc), truy vết TC3/TC4/AT3, rủi ro (bỏ R1, sửa R2/R3, thêm "plugin không build"), §12 danh sách file (`sim/plugins/body_drag/*`, `CMakeLists.txt`) |

Không chặn cổng, ghi lại cho người dùng:
- Công thức thrust → RPM cho 6e cần duyệt.
- `flow.count_rad` cần kiểm theo mã Bitcraze.
- `button_mode = 7` cần kiểm khi bay thử.
- Ý nghĩa "không giật 5°" ở F8 cần duyệt.

### 6. Kết luận Cổng 2

**KHÔNG ĐẠT** (Vòng 1).

- Không ứng viên nào có mọi TC và AT ✅.
- A: TC4 ❌ (trái M1); TC3, TC9, AT3 ⚠️.
- B: TC3–TC7, TC9, RB4 ⚠️, kèm chỉnh vật lý để vừa tiêu chí.

Hướng đi: lấy A làm nền, ghép G1–G7 và sửa F1–F11, rồi chấm lại ở Vòng 2. Sau khi sửa, không còn RB nào bị vi phạm và không thấy lỗ an toàn nào chưa có cách xử lý.

---

## Vòng 2 (2026-11-25, bs-arch-reviewer, chấm độc lập)

Đầu vào: `docs/goal.md`, `docs/architecture.md` (vòng 2, commit `7daf561`), `docs/probes.md`, code hiện có. Không đọc các vòng trước, không đọc `docs/arch-candidates/`.

Đã kiểm khẳng định với code/PC: `CMakeLists.txt` dòng 11 (`option(DRONE_WITH_GZ…)`) và 15 (`add_compile_options(…-Werror…)`) đúng; `gen_model.py:201–202` đúng (`motorSpeedPubTopic`, slowdown 10 viết cứng); `gz_world.cpp:143` đúng (`omega_max·sqrt(t)`); `SafeCommand` có ctor private, chỉ `SafetyGate` tạo được, `MotorSink::write(const SafeCommand&)`; plugin `libgz-sim8-joint-state-publisher-system.so`, `multicopter-motor-model`, `odometry-publisher` có trong `/opt/ros/jazzy/opt/gz_sim_vendor/lib/gz-sim-8/plugins`; tổng khối lượng 1.498 − 0.33 + 0.19 = 1.358 kg khớp `params.yaml` hiện có.

### Bảng chấm

| ID | Điểm | Lý do |
|---|---|---|
| TC1 | ✅ | Mode 2, arm/KILL giữ nguyên; khởi động Angle; R1 = button7 không trùng 6/8/9 |
| TC2 | ✅ | t_h = 0.40 tính có đơn vị; lint 3 nhãn cho toàn yaml + khối sim-v2; `check.sh` build plugin rồi kiểm |
| TC3 | ⚠️ | Trễ là bộ lọc thật của motor plugin (1 kHz), RPM thật qua JointStatePublisher × slowdown đúng M3. Nhưng goal nói "đạt 63% **sau** `esc_tau_s`", còn §7.1 chỉ chấm độ dốc hồi quy, cố ý bỏ trễ thuần. Ước tính t₆₃ trực tiếp ≈ 31 ms vẫn trong ±6 ms, nên không phải nới thực tế, nhưng phải chấm cả t₆₃ (F15) |
| TC4 | ✅ | Lực cản trong `PreUpdate` qua `AddWorldForce` (cùng cơ chế motor plugin dùng mỗi bước, không cộng dồn như M1), có phép thử ngược rơi tự do; v_lim có lực cản rotor cos²θ, θ̄ và Σ\|ω\| đo; phòng 300 m; không chỉnh vật lý |
| TC5 | ⚠️ | Ngân sách 0.26/0.3 m sát ngưỡng; giả định v₀ ≤ 0.1 m/s lúc bấm R1 nhưng không có kiểm điều kiện trước. Đã ghi R5 + 3 hạt giống ở phần 5 → không chặn. Nên thêm kiểm `|v_true(t_sw)| ≤ 0.1 m/s` |
| TC6 | ❌ | Ngân sách 1.1 m / 0.1 m ổn, nhưng điều kiện trước `v̄(12–13) = 1.5 ±0.2 m/s` chấp nhận lần chạy 1.3 m/s (quãng dừng nhỏ hơn ~25%) như "bay 1.5 m/s": nới tiêu chí (F14) |
| TC7 | ✅ | `vel_max_xy` 2.0, deadband co giãn về 1 khi gạt hết (`pilot_mapper.cpp:11`); I bù lực cản; chéo 0.7071 → 1.96 m/s trong ±15% |
| TC8 | ✅ | 13 CSV thêm `,0,0`, cột log thêm cuối, DictReader theo tên; kiểm thêm `truth_lag` chỉ siết, không nới; R4 (trễ ESC) xử lý bằng chỉnh PID, cấm hạ `esc.tau_s` |
| TC9 | ❌ | "Giật ≤ 5°" bị định nghĩa bằng cửa sổ 0.15 s (slew 30°/s cho 4.5°), riêng hover có cửa sổ 1 s. Ở 2 lần đổi khi bay, cửa sổ ngắn chính là thứ làm PASS: lần 20 s (PosHold → Angle, cần giữ ry = 0.55) góc đặt đi từ ≈ 2° tới 0.526 × 30° ≈ 15.8°, tức ≈ 14° trong ≈ 0.47 s; lần 15 s (Angle → PosHold, trôi 1 m/s) Brake đòi a = vel_kp·1 = 2 m/s² ≈ 11.5°. Đây là định nghĩa thay ngưỡng mà §15 tự xếp "không chặn cổng"; chỉ người dùng được quyết (F13) |
| RB1 | ⚠️ | Lõi thuần, lint include gz. Nhưng `sim_models.cpp` vào `drone_gz` (chỉ build khi `DRONE_WITH_GZ=ON`), trong khi `test_sim_models` và vòng FlowSim→NavEstimator ở `unit_tests`, và §9 hứa build `unit_tests` với GZ OFF: mâu thuẫn, link sẽ lỗi (F16) |
| RB2 | ✅ | `FlightLoop` chỉ nhận Imu/Range/Flow/Pilot; `Truth` chỉ vào `Logger`; FlowSim dùng twist thật đúng vai cảm biến giả có nhiễu, bias, lượng tử, trễ; d trong lõi từ ToF |
| RB3 | ✅ | ~1–2 µs/chu kỳ, không cấp phát; `bench_core` p99.9 ≤ 20 µs trên PC cho biên ~10× tới 0.2 ms |
| RB4 | ⚠️ | Bảng §6 đủ cho phần lớn, nhưng tham số mới `truth_wait_s = 0.5` (GzOptions), kẹp Δ ≤ 0.05 s, lịch sử gyro 32 mẫu không nằm trong `params.hpp`/`params.yaml`/`hal.conf`, không có nhãn (F17) |
| RB5 | ✅ | `thrust_to_rpm` duy nhất trong `SafetyGate` → `SafeCommand::rpm()`; `GzWorld::write` chỉ đọc rpm; lint cấm `sqrt` trong HAL; k_F = T_max/ω_max² nên T = t·T_max nhất quán |
| RB6 | ✅ | Pin 0.19 kg [uoc_luong], cánh 0.254 m, `check_model` in tổng 1.358 ±0.01 kg |
| AT1 | ✅ | KILL là luật 1 FSM, `SafetyGate` DISARMED → thrust 0, rpm 0 cùng chu kỳ; `esc_step` đi qua FSM thật; không còn đường lái motor né gate; `kill_poshold` kiểm `rpm_cmd = 0` |
| AT2 | ✅ | `acc_max_xy` 26.5° → `limit_tilt` trong PosCtl → slew → `limit_tilt` lần cuối trong `FlightLoop` cho mọi chế độ FLYING (kẹp sau slew); LANDING = 0; chấm hypot ≤ 30° ở mọi kịch bản mới |
| AT3 | ❌ | Cơ chế đúng: hạn theo tem cảm biến, chỉ một bộ đếm, FSM chạy trước khi tính góc đặt, không tự quay lại, khoá rác. Nhưng §7.4 chấm ≤ **0.215 s** trong khi goal là 0.2 s, và §15 không xin người dùng duyệt. Theo chính thiết kế, khoảng thời gian xấu nhất ≈ 0.185 s (Silent/LowQuality: tem nhận cuối ≤ t_lỗi − `latency_s` 0.02, cộng 0.2 + 0.005) và ≈ 0.11 s (Garbage: 10 lần trượt NIS), nên 15 ms dư là nới không cần thiết (F12) |
| AT4 | ✅ | Luật cũ giữ, chạy trước luật chế độ; rời FLYING → Angle; có `link_loss_poshold`; mất độ cao → `NoAlt` → Angle trước LANDING |

**Tổng: 12 ✅, 4 ⚠️, 3 ❌.**

### Sơ đồ, truy vết, nhất quán

- Đủ chuẩn: `flowchart LR` tổng thể, `flowchart TD` một chu kỳ, 3 `stateDiagram-v2` (FSM + chế độ, pha PosHold, NavEstimator), công thức có đơn vị (§4), bảng an toàn §5, bảng tham số có nguồn gốc §6, rủi ro §11, truy vết §9 đủ 19 ID.
- Interface đủ cho coder: chữ ký, hệ trục (FRD/NED, FLU chỉ ở `src/hal/gz/`), đơn vị, bảng chủ sở hữu trạng thái §2.0. Ngoại lệ: chỗ build `sim_models` (F16).
- Không thấy chỉnh vật lý để vừa tiêu chí (cấm hạ `esc.tau_s`, `flow.bias_rad_s`; không lực cản tuyến tính giả).
- Lỗ an toàn chưa xử lý (không có trong bộ kịch bản): `NavEstimator` lấy luôn mẫu tốt **đầu tiên** sau `reset()` làm v̂. Nếu flow đã rác hằng số từ lúc arm, không có bước nhảy nào để cổng NIS bắt, nav hợp lệ, R1 được nhận và PosHold bay theo vận tốc giả (tới 26.5°). §4.2 tự thừa nhận rác hằng số không phân biệt được sau bước nhảy (F18).

### Sửa bắt buộc

| ID | Vấn đề | Cách sửa |
|---|---|---|
| F12 | AT3 chấm ≤ 0.215 s, goal là 0.2 s, không được người dùng duyệt | Chấm `mode = Angle` ≤ 0.2 s tính từ lúc bật lỗi cho cả 3 kịch bản. Nếu ngân sách xấu nhất (tem trễ + chu kỳ flow + chu kỳ vòng) có thể vượt, hạ `flow_timeout_s` (vd. 0.18 s, [chon]) thay vì nới ngưỡng. Thêm unit test thời hạn xấu nhất |
| F13 | TC9: cửa sổ 0.15 s là cái làm 2 lần đổi khi bay PASS (≈ 14° và ≈ 11.5° trong < 0.5 s); §15 tự coi là "không chặn cổng" | Đưa định nghĩa "giật" lên người dùng quyết **trước** cổng (đây là làm rõ goal, không phải lựa chọn đo). Nếu không duyệt: chấm \|Δ góc\| ≤ 5° trên cả cửa sổ blend 0.5 s (và tilt thật 1 s) cho mọi lần đổi, hoặc định nghĩa giật là phần lệch so với quỹ đạo góc đặt mà chế độ mới tự đòi, và nói rõ trong bảng |
| F14 | TC6: điều kiện trước 1.5 ±0.2 m/s cho phép chạy ở 1.3 m/s | Một phía: `v̄(12–13) ∈ [1.5, 1.7] m/s` (hoặc ≥ 1.5), ngược lại kịch bản không hợp lệ. Không thì quy đổi `s_stop` về 1.5 m/s theo v₀² |
| F15 | TC3: chỉ chấm độ dốc hồi quy, bỏ trễ thuần, trong khi goal đo "đạt 63% sau τ" | Chấm thêm t₆₃ trực tiếp: từ tem dòng có bước `rpm_cmd` tới lúc `y` vượt 0.63 (nội suy tuyến tính giữa 2 mẫu 5 ms), trong `esc.tau_s` ±20%. Giữ hồi quy làm chẩn đoán |
| F16 | `sim_models.cpp` nằm trong `drone_gz` (chỉ có khi GZ ON) nhưng test nằm ở `unit_tests` build với GZ OFF | Tách thư viện tĩnh `drone_sim_models` (không gz, cờ đầy đủ), luôn build; `drone_gz` và `unit_tests` link vào. Ghi vào §13 |
| F17 | Tham số mới ngoài `params.*`/`hal.conf`: `truth_wait_s`, kẹp Δ 0.05 s, lịch sử gyro 32 mẫu (RB4) | Đưa `truth_wait_s` vào `hal.conf`/`params.yaml` có nhãn; đưa kẹp Δ và độ dài lịch sử vào `params.hpp` có nhãn (hoặc `static_assert` lịch sử ≥ (`flow.latency_s` + chu kỳ flow)/chu kỳ IMU) |
| F18 | Rác hằng số có từ trước mẫu nhận đầu tiên lọt qua khởi tạo, PosHold bay theo vận tốc giả | Chỉ khởi tạo khi ARMED trên đất (thân đứng yên: \|v_meas\| ≤ ngưỡng, [chon]) hoặc kiểm nhất quán v_meas với tích phân accel trong `flow_min_updates` mẫu đầu; thêm biến thể `flow_garbage_from_arm` (fault 2 từ 0 s, R1 lúc 8 s phải bị từ chối) |

### Kết luận Cổng 2: **KHÔNG ĐẠT**

Có 3 ❌ (TC6, TC9, AT3). Cả 3 là định nghĩa đo nới ngưỡng goal, không phải lỗi cơ chế. Cộng thêm một lỗ an toàn chưa được xét (F18). Kiến trúc lõi (BodyDrag, đường RPM qua `SafetyGate`, NIS + khoá, chế độ trong FSM) vững; vòng sau chỉ cần sửa F12–F18, không cần đổi khối.

---

## Vòng 3 (2026-11-25, bs-arch-reviewer, chấm độc lập)

Đầu vào: `docs/goal.md` (đã khoá, gồm định nghĩa TC9 ở §7), `docs/architecture.md` (commit `cfb4bc8`), `docs/probes.md` (M1–M3). Đã đối chiếu code: `safety_gate.{hpp,cpp}`, `flight_loop.cpp`, `pilot_mapper.cpp`, `scripted_pilot.cpp` (dấu `ry` → `stick_fwd` khớp), `params.hpp` (`range_offset_m` 0.10 ≥ `flow_min_range_m` 0.08, nên khởi tạo trên đất được; `gyro_still_rad_s` đã có), `gen_model.py:201–202`, `CMakeLists.txt:11/15` (đúng như §2.4), 13 CSV cũ. Không chạy Gazebo.

### Chấm từng ID

| ID | Điểm | Lý do |
|---|---|---|
| TC1 | ✅ | Mode 2, L1 = KILL giữ nguyên; khởi động Angle; R1 = button7 không trùng nút cũ (6/8/9) |
| TC2 | ✅ | Hover 0.40 tính từ m = 1.358 kg, T_max 8.3 N; lint 3 nhãn cho yaml và khối sim-v2; `check.sh` build plugin |
| TC3 | ✅ | τ đặt thẳng vào bộ lọc 1 kHz của `MulticopterMotorModel`, RPM thật lấy qua JointStatePublisher × slowdown (M3), chấm t₆₃ trực tiếp gồm trễ thuần, ±20% đúng goal |
| TC4 | ✅ | Lực cản trong `PreUpdate` (tránh M1), CdA 0.04 m² không chỉnh, công thức chấm gồm lực cản rotor cos²θ, θ̄ và Σ\|ω\| đo; phòng 300 m đủ |
| TC5 | ⚠️ | Định nghĩa "chỗ thả" không nới. Nhưng ngân sách §4.2/§7.2 sai: `bias_rad_s` cộng vào **cả 2 trục** (§2.6) mà chấm bằng hypot → bias ≈ 0.14 m, nhiễu ≈ 0.04 m, tổng ≈ 0.31 m > 0.3 m. R5 ghi số sai (F23) |
| TC6 | ✅ | Ngân sách 1.1–1.3 m < 1.5 m, vọt ngược ≈ 0.1 m; điều kiện trước một phía [1.5, 1.7] m/s không nới |
| TC7 | ✅ | `vel_max_xy` 2.0, deadband đã co giãn nên gạt hết = 1; kiểm cả góc đặt và nghiêng thật ≤ 30° |
| TC8 | ⚠️ | Rủi ro R4 (trễ ESC 30 ms mất pha) đã ghi, cấm hạ `esc.tau_s`, kiểm bằng 13 kịch bản cũ với ngưỡng cũ ở phần 5. Được qua cổng |
| TC9 | ✅ | Dải yên 3.5°/1 s (đk 1) và slew vector 30°/s tới khi bám kịp (đk 2, ≤ 3.5° mỗi 0.1 s) đúng định nghĩa người dùng; đo bằng vector, chặt hơn goal |
| RB1 | ✅ | Lõi thuần, `FlowSim` trong `src/hal/gz/` không include gz, plugin ở `sim/plugins/`; `lint_core_pure` |
| RB2 | ✅ | `FlightLoop` chỉ nhận Imu/Range/Flow/Pilot; `Truth` chỉ vào `Logger` (code hiện tại: `main_sim.cpp:128`); khởi tạo dùng gyro, không dùng v thật |
| RB3 | ✅ | Ước tính 1–2 µs, không cấp phát; `bench_core` p99.9 ≤ 20 µs trên PC (biên 10× so với 0.2 ms) |
| RB4 | ✅ | Bảng §6 đủ nhãn; `hal.conf` sinh từ yaml; `check_model.py` kiểm số trùng |
| RB5 | ✅ | `thrust_to_rpm` duy nhất trong `SafetyGate`, sink chỉ đọc `rpm()`, xoá `sqrt` ở HAL; khớp `requirements.md` (lệnh RPM) |
| RB6 | ✅ | Pin 0.19 kg, cánh 0.254 m; `check_model` in tổng khối lượng |
| AT1 | ✅ | KILL thắng trong FSM → DISARMED → `SafetyGate` trả thrust 0 và rpm 0 cùng chu kỳ; không có overload né cổng |
| AT2 | ✅ | `acc_max_xy` 26.5°, `limit_tilt` trong PosCtl, blender là tổ hợp lồi trong đĩa 30°, `limit_tilt` cuối ở mọi chế độ; hypot(φ, θ) ≥ nghiêng thật |
| AT3 | ❌ | (a) §8 `flow_loss`, `flow_garbage` (và `flow_lowq` "như `flow_loss`") vẫn chấm **≤ 0.215 s**, nới ngưỡng 0.2 s của goal, trái §7.4 và §14b F12 (F19). (b) Blender bật dải yên cả khi FlowLost/FlowLocked: thả cần thì góc đặt bị giữ trong 3.5° quanh góc PosHold cũ (tới ≈ 26° lúc Brake) suốt 1 s, rồi slew thêm ≈ 0.8 s. Không phải "giữ góc như hiện nay", và không có rủi ro hay kịch bản nào bắt được, vì `flow_loss` gây lỗi lúc hover (F20) |
| AT4 | ✅ | Luật cũ giữ nguyên; rời FLYING → Angle; NoAlt làm nav hết hạn trước LANDING 0.3 s |

Tổng: **16 ✅, 2 ⚠️, 1 ❌**.

### Soi riêng
- **Né SafetyGate / KILL:** không thấy. `check_model.py` lái motor trực tiếp nhưng chỉ trong Gazebo không giao diện, không phải đường điều khiển bay.
- **Chỉnh vật lý:** không thấy. CdA, `rotor_drag_coefficient` và τ là số có nguồn; R4 và R5 cấm hạ số để vừa.
- **Định nghĩa đo nới ngưỡng:** có một chỗ (AT3 0.215 s ở §8), xem F19.
- **Sơ đồ:** có đủ flowchart LR, TD, 3 stateDiagram-v2, công thức có đơn vị, bảng an toàn, bảng tham số và rủi ro. Nhưng §3.1 thiếu `SetpointBlender` và lần `limit_tilt` cuối (PC/MAP → ATT vẽ thẳng), mâu thuẫn §2.12 và §3.2 (F22).
- **Truy vết:** đủ 19 ID.
- **Mâu thuẫn nội bộ:** R2 ghi "TC3 dùng hồi quy nên miễn nhiễm với trễ thuần" và §14 F2 ghi "bộ chấm dùng hồi quy G3", trái §7.1/F15 (F21).

### Danh sách sửa bắt buộc

| # | ID | Vấn đề | Cách sửa |
|---|---|---|---|
| F19 | AT3 | §8 dòng `flow_loss` (l.1025) và `flow_garbage` (l.1026) chấm "≤ 0.215 s"; `flow_lowq` thừa hưởng qua "Như `flow_loss`" | Đổi cả ba thành "`mode = Angle` ≤ 0.2 s tính từ chu kỳ bật lỗi (§7.4)". Không có cộng thêm |
| F20 | AT3, TC9 | Dải yên 1 s áp cả cho FlowLost/FlowLocked (§2.9b l.425/450, §2.12 l.499, §5 l.863). Goal §7 đk 1 chỉ nói về **bấm R1**. Dải yên làm chậm việc về thăng bằng khi mất cảm biến | `start(t, last_roll, last_pitch, quiet)` với `quiet = centred && event ∈ {PilotToPosHold, PilotToAngle}`. Khi lui vì lỗi thì không có dải yên. Nếu giữ slew thì ghi số (≤ 30°/s, xấu nhất 26.5° → 0 trong ≈ 0.9 s) vào bảng an toàn và một rủi ro mới. Thêm kịch bản (hoặc biến thể `pos_stop`) bật `flow_fault = 1` giữa lúc Brake mạnh (≈ 13.2 s), kiểm góc đặt về góc cần đòi trong thời gian đã ghi. Thêm ca này vào `test_setpoint_blender` và `test_flight_loop` |
| F21 | TC3 | R2 và §14 F2 còn nói chấm bằng hồi quy, miễn nhiễm trễ thuần | Sửa R2: trễ thuần tính vào t₆₃, ngân sách ≈ 1 ms trong dải ±6 ms, `cmd_settle_us` bảo đảm lệnh tới trước bước, hồi quy chỉ để chẩn đoán. Ghi chú F2 là đã thay bằng F15 |
| F22 | sơ đồ, interface | §3.1 thiếu `SetpointBlender` và `limit_tilt` cuối. Luật chế độ §2.11 không loại trừ nhau: FlowLost (luật 2) và sườn R1 (luật 3) cùng chu kỳ thì `RefusedNoFlow` ghi đè `FlowLost`, mất lý do AT3 trong log. Bảng chủ sở hữu §2.0 thiếu trạng thái khởi tạo của `NavEstimator` (bộ gom mẫu init, cờ đã khởi tạo, `last_fix_t_`). stateDiagram của NavEstimator thiếu nhánh "đã cất cánh mà chưa khởi tạo" (`NotInit`) | Thêm nút BLEND (PC/MAP → BLEND → limit_tilt → ATT, FSM `mode_event` → BLEND) vào §3.1. Ghi luật 2 thắng và `return` trước luật 3 trong cùng chu kỳ, kèm unit test. Bổ sung bảng §2.0 và trạng thái `NotInit` |
| F23 | TC5 | Ngân sách §4.2 (l.783) và §7.2 (l.974) tính bias 0.10 m và nhiễu 0.03 m **mỗi trục**, nhưng bias cộng vào cả hai trục và chấm bằng hypot. Đúng ra ≈ 0.14 + 0.04 + 0.08 + 0.05 ≈ 0.31 m > 0.3 m. `v₀ ≤ 0.1 m/s` lúc vào PosHold không được kiểm | Tính lại ngân sách theo hypot (hoặc theo RSS, ghi rõ cách cộng). Sửa R5 cho đúng số và nói rõ đây là rủi ro sát ngưỡng, kiểm bằng 3 hạt giống ở phần 5. Bộ chấm `pos_hold` kiểm `\|v_true(t_sw)\| ≤ 0.1 m/s` như điều kiện trước. **Không** hạ `flow.bias_rad_s` |

### Kết luận Cổng 2 (vòng 3): **KHÔNG ĐẠT**

AT3 là ❌: định nghĩa đo ở §8 nới ngưỡng, và blender làm chậm việc lui an toàn. TC5 ⚠️ chưa đủ điều kiện qua cổng vì rủi ro R5 ghi số sai. TC8 ⚠️ được qua cổng (R4 đã ghi, có cách kiểm ở phần 5). Sửa F19–F23 rồi chấm lại. Không cần đo thêm và không cần sửa goal.

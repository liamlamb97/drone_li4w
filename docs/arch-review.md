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

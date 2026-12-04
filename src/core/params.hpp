#pragma once
// NƠI DUY NHẤT chứa giá trị mặc định của tham số.
// config/flight.conf chỉ ghi đè. Nguồn gốc: xem bảng mục 6 trong
// docs/design/controller_architecture.html.
//   [chon]      = chọn theo thiết kế
//   [uoc_luong] = ước lượng, chưa đo
//   [chua_biet] = đoán ban đầu, phải chỉnh trong Gazebo / trên drone

#include <array>
#include <cstddef>
#include <vector>

namespace drone {

struct Params {
  // --- Vòng lặp và IMU
  double loop_rate_hz = 200;        // [chon] theo tần số IMU
  double imu_timeout_s = 0.020;     // [uoc_luong] 4 chu kỳ
  double imu_dt_min_s = 0.002;      // [chon] mẫu đến quá sát nhau = lỗi
  double imu_dt_max_s = 0.020;      // [chon]
  int imu_bad_limit = 3;            // [chon] số mẫu sai liên tiếp → lỗi IMU
  // Trục FRD lấy từ trục nào của chip IMU: ±1..3 = ±x/y/z của chip. Mặc định: chip nằm
  // ngửa, trục x chip chỉ về mũi (chip FLU → FRD). [chua_biet] kiểm bằng `drone_pi imu`.
  int imu_axis_x = 1;               // [chua_biet]
  int imu_axis_y = -2;              // [chua_biet] như imu_axis_x
  int imu_axis_z = -3;              // [chua_biet] như imu_axis_x
  double gyro_max_rad_s = 34.9;     // [chon] 2000 °/s, dải đo BNO055
  double accel_max_m_s2 = 157.0;    // [chon] 16 g, dải đo BNO055
  double overrun_s = 0.010;         // [uoc_luong]
  int overrun_limit = 5;            // [uoc_luong]

  // --- Estimator (Mahony)
  // Khi bay, accel đo lực đẩy (luôn dọc trục thân) nên KHÔNG thấy được độ nghiêng:
  // drone nghiêng 20° mà accel vẫn báo "thăng bằng". Vì vậy dưới đất dùng Kp cao để
  // hội tụ nhanh, còn khi bay dùng Kp rất thấp để tin gyro (bias đã hiệu chuẩn).
  double mahony_kp = 1.0;           // [chua_biet] 1/s, khi DISARMED / ARMED
  double mahony_ki = 0.05;          // [chua_biet] 1/s^2, khi DISARMED / ARMED
  double mahony_kp_flight = 0.05;   // [chua_biet] 1/s, khi FLYING / LANDING
  double accel_reject_g = 0.15;     // [uoc_luong]
  // Hiệu chuẩn bias gyro khi DISARMED và đứng yên. Lúc bay, accel không thấy được
  // độ nghiêng (lực đẩy luôn dọc trục thân), nên bias gyro không trừ = drone trôi.
  double gyro_cal_s = 2.0;          // [chon] phải đứng yên chừng này mới cho arm
  double gyro_cal_tau_s = 1.0;      // [chon] hằng số thời gian trung bình
  double gyro_still_rad_s = 0.1;    // [uoc_luong] |gyro| dưới mức này = đứng yên
  double accel_still_g = 0.05;      // [uoc_luong] | |a| - g | dưới mức này = đứng yên

  // --- Điều khiển
  double max_tilt_sp_deg = 30;      // [chon]
  double max_yaw_rate_deg = 180;    // [chon]
  double max_rate_sp_deg = 200;     // [chon] giới hạn ω đặt của vòng góc
  double att_kp = 4.5;              // [uoc_luong] ANGLE_P mặc định của ArduPilot, 1/s
  double rate_rp_kp = 0.08;         // [chua_biet] u/(rad/s)
  double rate_rp_ki = 0.04;         // [chua_biet]
  double rate_rp_kd = 0.002;        // [chua_biet]
  double rate_yaw_kp = 0.15;        // [chua_biet]
  double rate_yaw_ki = 0.02;        // [chua_biet]
  double d_lpf_hz = 40;             // [chon] dưới Nyquist 100 Hz
  double i_limit = 0.3;             // [uoc_luong]

  // --- Motor
  double idle_thrust = 0.05;        // [chon] cánh quay chậm khi ARMED
  double hover_thrust_guess = 0.5;  // [uoc_luong] khớp mô hình quad_x450

  // --- Độ cao (ToF nhìn xuống + accel). Mục 4.8 trong thiết kế.
  double alt_tau_s = 0.5;           // [uoc_luong] hằng số thời gian lọc bù bậc 3
  double range_timeout_s = 0.3;     // [chon] không có số đo hợp lệ chừng này = mất độ cao
  double range_max_tilt_deg = 35;   // [chon] nghiêng hơn thì bỏ số đo ToF; > max_tilt_sp_deg
                                    // để góc vọt quá một chút không làm mất độ cao
  double range_reject_m = 0.5;      // [chon] số đo lệch dự đoán hơn chừng này = bỏ (bàn ghế)
  double range_offset_m = 0.10;     // [uoc_luong] ToF đọc chừng này khi drone đứng trên sàn
                                    // (= chiều cao chân quad_x450). Drone thật: đo lại.
  double climb_max_m_s = 1.0;       // [chon] gạt hết cần lên
  double descent_max_m_s = 0.7;     // [chon] gạt hết cần xuống
  double alt_kp = 1.0;              // [uoc_luong] PSC_POSZ_P của ArduPilot, 1/s
  double vz_kp = 0.3;               // [chua_biet] ga/(m/s); 0.15 vọt 13 cm khi thả cần (Gazebo)
  double vz_ki = 0.1;               // [chua_biet] ga/m
  double vz_i_limit = 0.2;          // [chon]
  double alt_max_m = 2.5;           // [chon] trần, thấp hơn tầm ToF 4 m
  double collective_min = 0.1;      // [chon] khi bay không tắt hẳn motor
  double collective_max = 0.9;      // [chon] chừa 10% cho roll/pitch

  // --- Tay cầm (Mode 2)
  double stick_deadband = 0.05;     // [chon]
  double yaw_sign = 1;              // [do_thuc_te] đã ghi 2026-11-20: axis0 phải = +
  int axis_yaw = 0;                 // cần trái ngang [do_thuc_te] (đã ghi)
  int axis_climb = 1;               // cần trái dọc, lên = âm [do_thuc_te] (đã ghi)
  int axis_roll = 2;                // cần phải ngang, trái = âm [do_thuc_te] (đã ghi)
  int axis_pitch = 3;               // cần phải dọc, lên = âm [do_thuc_te] (đã ghi)
  int button_arm_a = 8;             // L2 [do_thuc_te] (đã ghi)
  int button_arm_b = 9;             // R2 [do_thuc_te] (đã ghi)
  int button_kill = 6;              // [do_thuc_te] L1, đã ghi 2026-11-20 (bấm 3 lần → button6)

  // --- State machine và an toàn
  double arm_hold_s = 1.0;          // [chon]
  double arm_tilt_max_deg = 10;     // [chon]
  double takeoff_stick = 0.5;       // [chon] cần trái lên quá mức này khi ARMED = cất cánh
  double land_h_m = 0.10;           // [chon] dưới độ cao này ...
  double land_vz_m_s = 0.2;         // [chon] ... và |v_z| nhỏ hơn ...
  double land_time_s = 0.5;         // [chon] ... suốt chừng này = đã đáp (F3b, TC6 ≤ 1 s)
  double auto_disarm_s = 5.0;       // [chon] ARMED mà không cất cánh chừng này = tự disarm
  double tilt_fault_deg = 60;       // [chon] Phần 1
  double tilt_fault_s = 0.1;        // [chon] Phần 1
  double pilot_timeout_s = 0.5;     // [chon] Phần 1
  double landing_descent_m_s = 0.4;    // [chon] F3a; LANDING có độ cao: hạ đều
  double landing_margin_s = 3.0;    // [chon] LANDING có độ cao: quá h/descent + chừng này thì tắt
  // Chỉ dùng khi LANDING mà mất độ cao: hạ hở vòng.
  double landing_thrust_ratio = 0.85;  // [uoc_luong] × ga hover
  double landing_time_s = 5.0;      // [uoc_luong]

  // --- Chu trình bay thật (Drone/architecture-flight.md). Mặc định = giá trị cho sim;
  // config/pi.conf ghi đè cho drone thật.
  // Motor / ESC
  double motor_rpm_max = 8300;      // [uoc_luong] sim v2
  double motor_rpm_min = 1000;      // [do_thuc_te] firmware ESC
  double arm_battery_min_v = 11;    // [chon] từ chối ARM dưới mức này
  double battery_land_v = 9;        // [chon] V nguyên: "<= 9" nghĩa là V thật < 10.0
  double battery_land_s = 2;        // [chon] liên tục chừng này = LANDING
  double esc_start_timeout_s = 3;   // [chon] STARTING quá hạn = FAULT
  double esc_status_timeout_s = 0.2;      // [chon] esc.Status im lặng
  double esc_nodestatus_timeout_s = 3;    // [chon] NodeStatus im lặng
  double esc_stall_s = 0.3;         // [chon] lệnh quay mà rpm = 0
  double esc_err_grace_s = 1.5;     // [chon] mã lỗi sau lệnh đầu được tha chừng này
  double esc_pct_tol = 2;           // [do_thuc_te] |ga % báo - dự kiến|
  double esc_spin_band = 0.2;       // [chon] rpm trong ±20 % lệnh
  double esc_spin_settle_s = 1.5;   // [chon] chờ rpm hội tụ
  double esc_spin_stable_s = 0.3;   // [chon] ổn định liên tục chừng này = đang quay
  double esc_shutdown_s = 0.5;      // [chon] thoát chương trình: gửi 0 + DISARMED chừng này
  double esc_shutdown_hz = 50;      // [chon]
  int can_rx_max_per_cycle = 32;    // [chon] số khung CAN đọc tối đa mỗi chu kỳ
  int local_node = 126;             // [chon] node ID của Pi, không trùng 66-69
  std::array<int, 4> esc_nodes{69, 66, 67, 68};  // [do_thuc_te] node ESC ↔ esc_index 0..3

  // ToF
  double tof_hz = 30;               // [chon]
  int tof_min_valid = 4;            // [chon] số vùng hợp lệ tối thiểu / 16
  double tof_near_ground_m = 0.05;  // [chon] đứng trên đất đọc 12 mm
  double tof_silence_s = 1;         // [chon]
  double tof_reinit_s = 1;          // [chon]
  int tof_ground_frames = 3;        // [chon]

  // Vòng lặp
  double loop_stall_s = 0.09;       // [chon] < timeout lệnh ESC 0.1 s

  // Hạ cánh có ToF
  double slow_zone_m = 0.3;         // [chon] dưới độ cao này kẹp vz
  double touchdown_vz_m_s = 0.3;    // [chon] tốc độ hạ trong vùng chậm
  double retake_alt_valid_s = 0.5;  // [chon]
  double link_regain_s = 0.5;       // [chon]

  // Độ cao drone thật
  double alt_unlearned_max_m = 2.5; // [chon] = alt_max_m mặc định → vô hiệu ở sim; pi.conf 0.3
  double ceiling_decel = 1.0;       // [chon] m/s^2, trần mềm
  double vz_sp_slew = 1.0;          // [chon] m/s^2
  int use_hover_ref_ff = 0;         // [chon] 1 = feedforward hover_ref; sim 0, drone thật 1

  // Rung / f_bias
  double vib_max = 0.5;             // [chon] m/s^2, từ chối bay nếu σ_f lớn hơn
  double vib_sigma_flight = 0.8;    // [uoc_luong] chờ đo P1
  double lpf_corr_factor = 13;      // [uoc_luong] LPF 5 Hz ở 200 Hz
  double f_bias_max_age_s = 60;     // [chon]
  double f_valid_min_g = 0.3;       // [chon]

  // Tạm (§21.2): mất ToF khi bay, chờ đo P1-P3, chưa chấm PASS
  int tether_mode = 0;              // [chon] 1 = đang buộc dây (cho phép ARM khi chưa đo hover)
  double hover_tether = 0;          // [do_thuc_te] chờ P3; 0 = chưa đo
  double fallback_brake_k = 0.3;    // [chon]
  double fallback_v_target = -0.2;  // [chon] m/s
  double manual_r_min = 0.93;       // [chon] goal AT4
  double manual_r_max = 0.95;       // [chon] goal AT4
  double manual_deadband = 0.1;     // [chon]
  double blind_r_max = 0.91;        // [chon]
  double alt_manual_tilt_max_deg = 10;  // [chon] goal AT4
  double tof_regain_low_h_m = 0.20; // [chon] goal TC6
  double hover_ref_tau_s = 0.5;     // [chon]
  int hover_ref_init_window = 100;  // [chon] mẫu
  int hover_ref_init_min_n = 10;    // [chon] mẫu
  double hover_ref_settle_s = 1.5;  // [chon]
  double hover_ref_cap_ratio = 1.02;  // [chon]
  double esc_lag_tau_s = 0.040;     // [uoc_luong] trễ bậc 1 của motor
  double climb_guard_v = 0.2;       // [chon]
  double climb_guard_s = 0.2;       // [chon]
  double climb_guard_step = 0.05;   // [chon]
  double climb_guard_floor = 0.1;   // [chon]
  double touchdown_acc_tol = 0.5;   // [uoc_luong] m/s^2
  double touchdown_gyro_tol = 0.3;  // [chon] rad/s
  double touchdown_pre_s = 0.2;     // [chon]
  int touchdown_pre_window_n = 40;  // [chon] mẫu
  double touchdown_abort_acc = 1.0; // [chon] m/s^2
  int touchdown_abort_window_n = 20;  // [chon] mẫu
  double touchdown_ramp_per_s = 1.0;  // [chon]
  double touchdown_c_ratio = 0.7;   // [chon] §15.10 thay 0.85 của §13.7
  double touchdown_tmin_r_factor = 0.85;  // [chon]
  double touchdown_lpf_hz = 5;      // [chon]
  double regain_collective_max_ratio = 1.3;  // [chon]
  double tof_regain_s = 0.3;        // [chon]
  int tof_regain_frames_low = 3;    // [chon] khung
  double accel_bias_learn_min_s = 2;  // [chon]
  double unlearned_r_margin = 0.02; // [chon]
  double hover_learn_s = 3;         // [chon]
  double hover_learn_vz_tol = 0.2;  // [chon] m/s

  struct DoubleField { const char* name; double* value; };
  struct IntField { const char* name; int* value; };
  struct IntListField { const char* name; int* values; std::size_t count; };

  // Bảng tên → biến, dùng để đọc config/flight.conf.
  std::vector<DoubleField> double_fields() {
    return {
        {"loop_rate_hz", &loop_rate_hz}, {"imu_timeout_s", &imu_timeout_s},
        {"imu_dt_min_s", &imu_dt_min_s}, {"imu_dt_max_s", &imu_dt_max_s},
        {"gyro_max_rad_s", &gyro_max_rad_s}, {"accel_max_m_s2", &accel_max_m_s2},
        {"overrun_s", &overrun_s}, {"mahony_kp", &mahony_kp}, {"mahony_ki", &mahony_ki},
        {"mahony_kp_flight", &mahony_kp_flight},
        {"accel_reject_g", &accel_reject_g}, {"gyro_cal_s", &gyro_cal_s},
        {"gyro_cal_tau_s", &gyro_cal_tau_s}, {"gyro_still_rad_s", &gyro_still_rad_s},
        {"accel_still_g", &accel_still_g}, {"max_tilt_sp_deg", &max_tilt_sp_deg},
        {"max_yaw_rate_deg", &max_yaw_rate_deg}, {"max_rate_sp_deg", &max_rate_sp_deg},
        {"att_kp", &att_kp}, {"rate_rp_kp", &rate_rp_kp}, {"rate_rp_ki", &rate_rp_ki},
        {"rate_rp_kd", &rate_rp_kd}, {"rate_yaw_kp", &rate_yaw_kp}, {"rate_yaw_ki", &rate_yaw_ki},
        {"d_lpf_hz", &d_lpf_hz}, {"i_limit", &i_limit}, {"idle_thrust", &idle_thrust},
        {"hover_thrust_guess", &hover_thrust_guess},
        {"alt_tau_s", &alt_tau_s}, {"range_timeout_s", &range_timeout_s},
        {"range_max_tilt_deg", &range_max_tilt_deg}, {"range_reject_m", &range_reject_m},
        {"range_offset_m", &range_offset_m},
        {"climb_max_m_s", &climb_max_m_s}, {"descent_max_m_s", &descent_max_m_s},
        {"alt_kp", &alt_kp}, {"vz_kp", &vz_kp}, {"vz_ki", &vz_ki}, {"vz_i_limit", &vz_i_limit},
        {"alt_max_m", &alt_max_m}, {"collective_min", &collective_min},
        {"collective_max", &collective_max}, {"stick_deadband", &stick_deadband},
        {"yaw_sign", &yaw_sign}, {"arm_hold_s", &arm_hold_s},
        {"arm_tilt_max_deg", &arm_tilt_max_deg}, {"takeoff_stick", &takeoff_stick},
        {"land_h_m", &land_h_m}, {"land_vz_m_s", &land_vz_m_s}, {"land_time_s", &land_time_s},
        {"auto_disarm_s", &auto_disarm_s}, {"tilt_fault_deg", &tilt_fault_deg},
        {"tilt_fault_s", &tilt_fault_s}, {"pilot_timeout_s", &pilot_timeout_s},
        {"landing_descent_m_s", &landing_descent_m_s}, {"landing_margin_s", &landing_margin_s},
        {"landing_thrust_ratio", &landing_thrust_ratio}, {"landing_time_s", &landing_time_s},
        {"motor_rpm_max", &motor_rpm_max}, {"motor_rpm_min", &motor_rpm_min},
        {"arm_battery_min_v", &arm_battery_min_v}, {"battery_land_v", &battery_land_v},
        {"battery_land_s", &battery_land_s}, {"esc_start_timeout_s", &esc_start_timeout_s},
        {"esc_status_timeout_s", &esc_status_timeout_s},
        {"esc_nodestatus_timeout_s", &esc_nodestatus_timeout_s}, {"esc_stall_s", &esc_stall_s},
        {"esc_err_grace_s", &esc_err_grace_s}, {"esc_pct_tol", &esc_pct_tol},
        {"esc_spin_band", &esc_spin_band}, {"esc_spin_settle_s", &esc_spin_settle_s},
        {"esc_spin_stable_s", &esc_spin_stable_s}, {"esc_shutdown_s", &esc_shutdown_s},
        {"esc_shutdown_hz", &esc_shutdown_hz}, {"tof_hz", &tof_hz},
        {"tof_near_ground_m", &tof_near_ground_m}, {"tof_silence_s", &tof_silence_s},
        {"tof_reinit_s", &tof_reinit_s}, {"loop_stall_s", &loop_stall_s},
        {"slow_zone_m", &slow_zone_m}, {"touchdown_vz_m_s", &touchdown_vz_m_s},
        {"retake_alt_valid_s", &retake_alt_valid_s}, {"link_regain_s", &link_regain_s},
        {"alt_unlearned_max_m", &alt_unlearned_max_m}, {"ceiling_decel", &ceiling_decel},
        {"vz_sp_slew", &vz_sp_slew}, {"vib_max", &vib_max},
        {"vib_sigma_flight", &vib_sigma_flight}, {"lpf_corr_factor", &lpf_corr_factor},
        {"f_bias_max_age_s", &f_bias_max_age_s}, {"f_valid_min_g", &f_valid_min_g},
        {"hover_tether", &hover_tether}, {"fallback_brake_k", &fallback_brake_k},
        {"fallback_v_target", &fallback_v_target}, {"manual_r_min", &manual_r_min},
        {"manual_r_max", &manual_r_max}, {"manual_deadband", &manual_deadband},
        {"blind_r_max", &blind_r_max}, {"alt_manual_tilt_max_deg", &alt_manual_tilt_max_deg},
        {"tof_regain_low_h_m", &tof_regain_low_h_m}, {"hover_ref_tau_s", &hover_ref_tau_s},
        {"hover_ref_settle_s", &hover_ref_settle_s},
        {"hover_ref_cap_ratio", &hover_ref_cap_ratio}, {"esc_lag_tau_s", &esc_lag_tau_s},
        {"climb_guard_v", &climb_guard_v}, {"climb_guard_s", &climb_guard_s},
        {"climb_guard_step", &climb_guard_step}, {"climb_guard_floor", &climb_guard_floor},
        {"touchdown_acc_tol", &touchdown_acc_tol}, {"touchdown_gyro_tol", &touchdown_gyro_tol},
        {"touchdown_pre_s", &touchdown_pre_s}, {"touchdown_abort_acc", &touchdown_abort_acc},
        {"touchdown_ramp_per_s", &touchdown_ramp_per_s},
        {"touchdown_c_ratio", &touchdown_c_ratio},
        {"touchdown_tmin_r_factor", &touchdown_tmin_r_factor},
        {"touchdown_lpf_hz", &touchdown_lpf_hz},
        {"regain_collective_max_ratio", &regain_collective_max_ratio},
        {"tof_regain_s", &tof_regain_s}, {"accel_bias_learn_min_s", &accel_bias_learn_min_s},
        {"unlearned_r_margin", &unlearned_r_margin}, {"hover_learn_s", &hover_learn_s},
        {"hover_learn_vz_tol", &hover_learn_vz_tol},
    };
  }
  std::vector<IntField> int_fields() {
    return {
        {"imu_bad_limit", &imu_bad_limit}, {"overrun_limit", &overrun_limit},
        {"imu_axis_x", &imu_axis_x}, {"imu_axis_y", &imu_axis_y}, {"imu_axis_z", &imu_axis_z},
        {"axis_yaw", &axis_yaw}, {"axis_climb", &axis_climb}, {"axis_roll", &axis_roll},
        {"axis_pitch", &axis_pitch}, {"button_arm_a", &button_arm_a},
        {"button_arm_b", &button_arm_b}, {"button_kill", &button_kill},
        {"can_rx_max_per_cycle", &can_rx_max_per_cycle}, {"local_node", &local_node},
        {"tof_min_valid", &tof_min_valid}, {"tof_ground_frames", &tof_ground_frames},
        {"use_hover_ref_ff", &use_hover_ref_ff}, {"tether_mode", &tether_mode},
        {"hover_ref_init_window", &hover_ref_init_window},
        {"hover_ref_init_min_n", &hover_ref_init_min_n},
        {"touchdown_pre_window_n", &touchdown_pre_window_n},
        {"touchdown_abort_window_n", &touchdown_abort_window_n},
        {"tof_regain_frames_low", &tof_regain_frames_low},
    };
  }
  std::vector<IntListField> int_list_fields() {
    return {{"esc_nodes", esc_nodes.data(), esc_nodes.size()}};
  }
};

}  // namespace drone

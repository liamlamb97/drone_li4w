#pragma once
// NƠI DUY NHẤT chứa giá trị mặc định của tham số.
// config/flight.conf chỉ ghi đè. Nguồn gốc: xem bảng mục 6 trong
// docs/design/controller_architecture.html.
//   [chon]      = chọn theo thiết kế
//   [uoc_luong] = ước lượng, chưa đo
//   [chua_biet] = đoán ban đầu, phải chỉnh trong Gazebo / trên drone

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
  int imu_axis_x = 1;
  int imu_axis_y = -2;
  int imu_axis_z = -3;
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
  double yaw_sign = 1;              // đã ghi 2026-11-20: axis0 phải = +
  int axis_yaw = 0;                 // cần trái ngang (đã ghi)
  int axis_climb = 1;               // cần trái dọc, lên = âm (đã ghi)
  int axis_roll = 2;                // cần phải ngang, trái = âm (đã ghi)
  int axis_pitch = 3;               // cần phải dọc, lên = âm (đã ghi)
  int button_arm_a = 8;             // L2 (đã ghi)
  int button_arm_b = 9;             // R2 (đã ghi)
  int button_kill = 6;              // L1, đã ghi 2026-11-20 (bấm 3 lần → button6)

  // --- State machine và an toàn
  double arm_hold_s = 1.0;          // [chon]
  double arm_tilt_max_deg = 10;     // [chon]
  double takeoff_stick = 0.5;       // [chon] cần trái lên quá mức này khi ARMED = cất cánh
  double land_h_m = 0.10;           // [chon] dưới độ cao này ...
  double land_vz_m_s = 0.2;         // [chon] ... và |v_z| nhỏ hơn ...
  double land_time_s = 1.0;         // [chon] ... suốt chừng này = đã đáp
  double auto_disarm_s = 5.0;       // [chon] ARMED mà không cất cánh chừng này = tự disarm
  double tilt_fault_deg = 60;       // [chon] Phần 1
  double tilt_fault_s = 0.1;        // [chon] Phần 1
  double pilot_timeout_s = 0.5;     // [chon] Phần 1
  double landing_descent_m_s = 0.5;    // [chon] LANDING có độ cao: hạ đều
  double landing_margin_s = 3.0;    // [chon] LANDING có độ cao: quá h/descent + chừng này thì tắt
  // Chỉ dùng khi LANDING mà mất độ cao: hạ hở vòng.
  double landing_thrust_ratio = 0.85;  // [uoc_luong] × ga hover
  double landing_time_s = 5.0;      // [uoc_luong]

  struct DoubleField { const char* name; double* value; };
  struct IntField { const char* name; int* value; };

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
    };
  }
  std::vector<IntField> int_fields() {
    return {
        {"imu_bad_limit", &imu_bad_limit}, {"overrun_limit", &overrun_limit},
        {"imu_axis_x", &imu_axis_x}, {"imu_axis_y", &imu_axis_y}, {"imu_axis_z", &imu_axis_z},
        {"axis_yaw", &axis_yaw}, {"axis_climb", &axis_climb}, {"axis_roll", &axis_roll},
        {"axis_pitch", &axis_pitch}, {"button_arm_a", &button_arm_a},
        {"button_arm_b", &button_arm_b}, {"button_kill", &button_kill},
    };
  }
};

}  // namespace drone

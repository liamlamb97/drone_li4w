---
tags: [drone_li4w, arch]
---
# thrust_to_rpm + SafeCommand::rpm

Đường đổi lực đẩy → RPM duy nhất, gọi trong SafetyGate. Sim và ESC CAN chỉ đọc rpm(). Công thức là ĐỀ XUẤT, người dùng duyệt khi làm 6e.

Đáp ứng: [[RB5]] [[AT1]] [[TC2]] [[TC3]]

File: src/core/motor_rpm.{hpp,cpp}, src/core/safety_gate.{hpp,cpp}

Chi tiết: [[architecture]] §2.2, §4.6

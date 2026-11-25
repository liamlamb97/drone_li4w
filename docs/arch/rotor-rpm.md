---
tags: [drone_li4w, arch]
---
# RPM rotor thật (JointStatePublisher)

Đọc vận tốc khớp rotor qua joint-state-publisher, nhân lại rotorVelocitySlowdownSim (10) rồi đổi ra vòng/phút. Thay topic motor_speed vốn không tồn tại (M3).

Đáp ứng: [[TC3]] [[TC4]]

File: sim/tools/gen_model.py, src/hal/gz/gz_world.cpp

Chi tiết: [[architecture]] §2.5

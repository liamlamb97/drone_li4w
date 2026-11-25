---
tags: [drone_li4w, arch]
---
# Trễ ESC (MulticopterMotorModel)

Trễ bậc 1 của vòng FOC: timeConstantUp = timeConstantDown = esc.tau_s, lọc ở 1 kHz trong plugin có sẵn. TC3 chấm bằng t63 trực tiếp (gồm trễ thuần), hồi quy chỉ để chẩn đoán (F15).

Đáp ứng: [[TC3]] [[RB1]] [[RB4]]

File: sim/models/quad_x450/params.yaml, sim/tools/gen_model.py

Chi tiết: [[architecture]] §2.5, §4.4

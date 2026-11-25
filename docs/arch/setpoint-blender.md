---
tags: [drone_li4w, arch]
---
# SetpointBlender

Chuyển góc đặt khi đổi chế độ. Cần ở giữa: góc đặt giữ trong ±3.5° quanh góc cũ suốt 1 s. Mọi trường hợp: thay đổi ≤ 30°/s (≤ 3° mỗi 0.1 s) tới khi bám kịp, luôn trong nón 30°.

Đáp ứng: [[TC9]] [[AT2]] [[RB3]]

File: src/core/setpoint_blender.{hpp,cpp}, tests/unit/test_setpoint_blender.cpp

Chi tiết: [[architecture]] §2.9b, §7.3

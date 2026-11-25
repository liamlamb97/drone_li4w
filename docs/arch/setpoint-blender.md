---
tags: [drone_li4w, arch]
---
# SetpointBlender

Chuyển góc đặt khi đổi chế độ. Chỉ khi bấm R1 và cần ở giữa (quiet = centred && mode_event ∈ {PilotToPosHold, PilotToAngle}, F20): góc đặt giữ trong ±3.5° quanh góc cũ suốt 1 s. Lui vì lỗi flow: không có dải yên, chỉ slew 30°/s (26.5° → 0 trong ≈ 0.88 s; cần ngược hết 56.5° trong ≈ 1.9 s, R13). Mọi trường hợp: thay đổi ≤ 30°/s (≤ 3° mỗi 0.1 s) tới khi bám kịp, luôn trong nón 30°.

Đáp ứng: [[TC9]] [[AT2]] [[AT3]] [[RB3]]

File: src/core/setpoint_blender.{hpp,cpp}, tests/unit/test_setpoint_blender.cpp

Chi tiết: [[architecture]] §2.9b, §7.3

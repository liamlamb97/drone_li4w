---
tags: [drone_li4w, arch]
---
# BodyDrag (plugin gz-sim)

Lực cản thân F = −½ρ·CdA·|v|·v, tính mỗi bước vật lý 1 kHz trong PreUpdate. Thay cho wrench từ HAL (M1 đo thấy cộng dồn).

Đáp ứng: [[TC4]] [[RB1]] [[RB4]]

File: sim/plugins/body_drag/BodyDrag.cc, sim/plugins/CMakeLists.txt, CMakeLists.txt (add_subdirectory trước -Werror)

Chi tiết: [[architecture]] §2.4, §4.5

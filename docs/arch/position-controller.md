---
tags: [drone_li4w, arch]
---
# PositionController

P vị trí → PI vận tốc → gia tốc → roll/pitch đặt, với ba pha Move/Brake/Hold, reset không giật, ngừng tích I (freeze_i) khi SetpointBlender đang cắt góc, kẹp nghiêng.

Đáp ứng: [[TC5]] [[TC6]] [[TC7]] [[TC9]] [[AT2]] [[RB3]]

File: src/core/position_controller.{hpp,cpp}

Chi tiết: [[architecture]] §2.9, §4.3

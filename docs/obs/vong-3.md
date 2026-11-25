---
tags: [drone_li4w, fail]
---
# Vòng 3: Cổng 2 không đạt, dừng hỏi người dùng

Vòng trước: [[vong-1]], vòng 2 (xem [[loop-log]]).

- [[AT3]] trượt lần thứ hai với cùng nguyên nhân: kịch bản vẫn chấm ngưỡng 0.215 s, trong khi ngưỡng đúng là 0.2 s. Theo luật bế tắc, phải dừng để hỏi người dùng.
- [[TC9]] / [[AT3]]: khi mất flow, SetpointBlender giữ nguyên góc phanh thêm 1 s rồi mới lui về giữ góc.
- [[TC5]]: tính lại ngân sách sai số được 0.31 m, lớn hơn ngưỡng 0.3 m.
- Chi tiết F19–F23 ở [[arch-review]].

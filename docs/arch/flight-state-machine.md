---
tags: [drone_li4w, arch]
---
# FlightStateMachine + FlightMode

FlightMode Angle/PosHold là trạng thái con của FLYING. R1 chỉ có tác dụng ở FLYING. Rời FLYING thì về Angle. Mất hoặc khoá flow thì về Angle (≤ 0.2 s), không tự quay lại. Định nghĩa "giật" khi đổi chế độ (TC9) chờ người dùng (F13).

Đáp ứng: [[TC1]] [[TC9]] [[AT1]] [[AT3]] [[AT4]]

File: src/core/flight_state_machine.{hpp,cpp}

Chi tiết: [[architecture]] §2.11, §3.3

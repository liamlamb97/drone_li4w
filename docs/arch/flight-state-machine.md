---
tags: [drone_li4w, arch]
---
# FlightStateMachine + FlightMode

FlightMode Angle/PosHold là trạng thái con của FLYING. R1 chỉ có tác dụng ở FLYING. Rời FLYING thì về Angle. Mất hoặc khoá flow thì về Angle (≤ 0.2 s), không tự quay lại. Đổi chế độ đi qua SetpointBlender (TC9, F13). Luật chế độ loại trừ nhau (F22): btn_prev_ cập nhật trước, luật 2 (FlowLost/FlowLocked) thắng và return trước luật 3 (sườn R1). R1 khi chưa hiệu chuẩn flow: từ chối với lý do riêng (F23). R1 khi nav bị khoá: lý do theo nav_lock_why (rác, mất flow quá 1 s khi bay, F25; flow nhảy bất thường, mất flow khi bay thấp, §14e). FlowLocked thường gặp với Jump.

Đáp ứng: [[TC1]] [[TC9]] [[AT1]] [[AT3]] [[AT4]]

File: src/core/flight_state_machine.{hpp,cpp}

Chi tiết: [[architecture]] §2.11, §3.3

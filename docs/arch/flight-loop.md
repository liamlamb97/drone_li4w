---
tags: [drone_li4w, arch]
---
# FlightLoop

Chu kỳ 200 Hz: thêm Nav.predict (báo in_flight cho khoá im lặng, F25) và Nav.correct (báo on_ground_still = trên đất, gyro_cal_.ready() và gyro yên, F23, F24; và armed), chọn góc đặt theo chế độ, đưa qua SetpointBlender khi đổi chế độ với quiet chỉ khi bấm R1 (TC9, F13, F20), kẹp nghiêng cuối cùng.

Đáp ứng: [[TC5]] [[TC9]] [[AT2]] [[AT3]] [[RB2]] [[RB3]]

File: src/core/flight_loop.{hpp,cpp}

Chi tiết: [[architecture]] §2.12

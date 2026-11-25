---
tags:
  - drone_li4w
  - xong
  - kiemchung
---

# Unit test

GoogleTest, `ctest --test-dir build`. 83/83 PASS trên laptop (chạy lại 2026-11-24) và trên Pi.

File ở `tests/unit/`: test_math, test_config, test_estimator, test_altitude, test_rate_controller, test_mixer, test_pilot_mapper, test_flight_state_machine, test_safety_gate, test_flight_loop, test_bno055.

Mỗi file test một khối: [[Estimator Mahony]], [[Ước lượng độ cao]], [[Điều khiển độ cao]], [[Rate PID]], [[Mixer Quad X]], [[Pilot mapper]], [[State machine]], [[Safety gate]], [[Flight loop]], [[BNO055 UART]], [[Params]].

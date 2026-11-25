---
tags: [drone_li4w, arch]
---
# Kịch bản Gazebo + bộ chấm

CSV 13 cột (r1, flow_fault). 18 kịch bản mới (có flow_garbage_from_arm, flow_loss_brake, flow_silence_garbage, flow_blip; §14e thêm flow_garbage_low, flow_gap_garbage_low, flow_garbage_liftoff), sửa hover/kill. flow_garbage nay khoá Jump ở mẫu rác đầu; flow_blip đòi h ≥ 0.8 m. Mọi kịch bản mới chấm không khoá oan (nav_lock_why không là 3, 4 trước lỗi flow). Kịch bản mới có dùng flow mở đầu bằng đứng yên tới 22.5 s: gyro hiệu chuẩn 2 s rồi flow 20 s (F24; T_PRE = 20 s, mốc dời 20 s). flow_loss và flow_lowq: R1 sau khi flow có lại bị từ chối vì đã khoá im lặng (F25). AT3 chấm ≤ 0.2 s ở mọi dòng (F19); TC5 có điều kiện trước |v_true(t_sw)| ≤ 0.1 m/s và nav_cal = 1, 3 hạt giống ở phần 5 (F23); TC3 chấm t63 trực tiếp; TC6 điều kiện trước v ∈ [1.5, 1.7] m/s; mode_switch đo hai điều kiện giật của TC9 (1 s cần ở giữa, 0.1 s khi đang gạt). Mọi kịch bản kiểm thêm truth_lag và số bản ghi bị bỏ.

Đáp ứng: [[TC1]] [[TC2]] [[TC3]] [[TC4]] [[TC5]] [[TC6]] [[TC7]] [[TC8]] [[TC9]] [[AT1]] [[AT2]] [[AT3]] [[AT4]]

File: tests/sim/run_scenarios.py, tests/sim/scenarios/*.csv, src/hal/fake/scripted_pilot.{hpp,cpp}

Chi tiết: [[architecture]] §2.14, §7, §8

---
tags:
  - drone_li4w
  - xong
  - kiemchung
---

# Đo jitter trên Pi

`drone_pi jitter --seconds 60`, ngày 2026-11-24, [[BNO055 UART]] trên [[Raspberry Pi 4]].

| Điều kiện | chu kỳ p99.9 | max | > 10 ms |
|---|---|---|---|
| rảnh | 5.64 ms | 6.34 ms | 0 |
| tải 3 nhân | 8.34 ms | 11.45 ms | 3 |
| tải 3 nhân, `--rt` | 5.56 ms | 6.29 ms | 0 |

Kết luận: bay thật phải chạy `--rt`. Log ở `logs/pi_jitter_*.csv` trên Pi.

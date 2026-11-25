---
tags:
  - drone_li4w
  - xong
  - baihoc
---

# Lỗi EE 07 của BNO055

- **Triệu chứng:** ~12% lần đọc trả EE 07 (BUS_OVER_RUN), khởi động hỏng 5/15 lần.
- **Nguyên nhân gốc:** Các byte yêu cầu đến liền nhau làm bộ nhận của chip tràn.
- **Cách sửa:** Gửi mỗi byte cách nhau 200 µs (`write_paced`): 0 lỗi, ~3.6 ms mỗi lần đọc. `tcdrain` cũng hết lỗi nhưng tốn ~8 ms mỗi byte.
- **Bài học:** Thử từng giả thuyết bằng script nhỏ trước khi sửa driver.

Liên quan: [[BNO055 UART]], [[6b BNO055 qua UART]], [[Bài học]].

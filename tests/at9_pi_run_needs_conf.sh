#!/usr/bin/env bash
# AT9: `drone_pi run` / `alt` BẮT BUỘC pi.conf đủ khóa. Thiếu → thoát mã 2, chưa mở IMU, ToF, tay cầm hay CAN.
# Dùng: at9_pi_run_needs_conf.sh <drone_pi> <thư_mục_gốc_repo>
# Không bao giờ chạm CAN thật: các lần chạy đều dừng trước khi mở bus (cấu hình sai hoặc cổng IMU không tồn tại).
set -uo pipefail
PI="$1"; ROOT="$2"
FLIGHT="$ROOT/config/flight.conf"; GOOD="$ROOT/config/pi.conf"; BAD="$ROOT/tests/fixtures/pi_missing_keys.conf"
TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
fail=0
check() { echo "FAIL: $*"; fail=1; }

# 1. pi.conf thiếu khóa → mã 2, lỗi nêu tên khóa, không đụng tới cổng nào (cổng/can đều không tồn tại).
for cmd in run alt; do
  "$PI" "$cmd" --config "$FLIGHT" --pi-config "$BAD" --port /dev/khong_co --can khong_co0 >"$TMP/o" 2>"$TMP/e"; rc=$?
  [ "$rc" -eq 2 ] || check "$cmd với pi.conf thiếu khóa: mã thoát $rc, cần 2"
  grep -q 'thiếu khóa bắt buộc' "$TMP/e" || check "$cmd: lỗi không nói 'thiếu khóa bắt buộc': $(cat "$TMP/e")"
  grep -q 'esc_nodes' "$TMP/e" || check "$cmd: lỗi không nêu khóa esc_nodes"
  grep -qiE 'can|imu|bno|/dev/' "$TMP/e" && check "$cmd: đã đụng tới phần cứng trước khi kiểm cấu hình: $(cat "$TMP/e")"
done

# 2. Không có pi.conf → mã 2.
"$PI" run --config "$FLIGHT" --pi-config "$TMP/khong_co.conf" --port /dev/khong_co --can khong_co0 >"$TMP/o" 2>"$TMP/e"; rc=$?
[ "$rc" -eq 2 ] || check "thiếu file pi.conf: mã thoát $rc, cần 2"

# 3. Đối chứng: pi.conf đủ khóa qua được bước cấu hình (KHÔNG mã 2, KHÔNG 'thiếu khóa'); dừng ở IMU không tồn tại.
"$PI" run --config "$FLIGHT" --pi-config "$GOOD" --port /dev/khong_co --can khong_co0 >"$TMP/o" 2>"$TMP/e"; rc=$?
[ "$rc" -eq 1 ] || check "đối chứng: mã thoát $rc, cần 1 (dừng ở cổng IMU)"
grep -q 'thiếu khóa' "$TMP/e" && check "đối chứng: config/pi.conf bị báo thiếu khóa: $(cat "$TMP/e")"

[ "$fail" -eq 0 ] && echo "at9_pi_run_needs_conf: đạt"
exit "$fail"

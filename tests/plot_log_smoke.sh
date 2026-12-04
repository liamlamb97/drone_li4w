#!/usr/bin/env bash
# TC8: tools/plot_log.py vẽ được log của chu trình bay thật (có cột ESC / reason).
# Log mẫu do test TC1_PowerOn.FullCycleOnFakeBus ghi (FakeEscBus), rồi plot_log.py phải ra PNG khác rỗng.
# Dùng: plot_log_smoke.sh <unit_tests> <thư_mục_gốc_repo> <thư_mục_làm_việc>
set -uo pipefail
UT="$1"; ROOT="$2"; OUT="$3"
mkdir -p "$OUT"; rm -f "$OUT/sample.csv" "$OUT/sample.png"
if ! python3 -c 'import matplotlib' 2>/dev/null; then echo "bỏ qua: python3 không có matplotlib"; exit 77; fi
DRONE_SAMPLE_LOG="$OUT/sample.csv" "$UT" --gtest_filter='TC1_PowerOn.FullCycleOnFakeBus' >"$OUT/gen.log" 2>&1 \
  || { echo "FAIL: không sinh được log mẫu"; tail -20 "$OUT/gen.log"; exit 1; }
[ -s "$OUT/sample.csv" ] || { echo "FAIL: log mẫu rỗng"; exit 1; }
grep -q '^t,.*esc_rpm1.*reason' "$OUT/sample.csv" || { echo "FAIL: log mẫu thiếu cột ESC / reason"; exit 1; }
python3 "$ROOT/tools/plot_log.py" "$OUT/sample.csv" --out "$OUT/sample.png" >"$OUT/plot.log" 2>&1 \
  || { echo "FAIL: plot_log.py lỗi"; tail -20 "$OUT/plot.log"; exit 1; }
[ -s "$OUT/sample.png" ] || { echo "FAIL: không có PNG"; exit 1; }
head -c 8 "$OUT/sample.png" | grep -q PNG || { echo "FAIL: file ra không phải PNG"; exit 1; }
echo "plot_log_smoke: đạt ($(stat -c %s "$OUT/sample.png") byte)"

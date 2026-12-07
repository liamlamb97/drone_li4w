#!/usr/bin/env bash
# BẢN NHÁP (phần 3). Phần 4 chép thành tests/verify-flight.sh sau khi đã có test.
# Một lệnh: build + chạy mọi test offline + in PASS/FAIL theo từng ID của goal-flight.md.
#   tests/verify-flight.sh            build + ctest + bảng ID                (mặc định, vài chục giây)
#   tests/verify-flight.sh --gz       thêm tầng 4: 13 + 1 kịch bản Gazebo (RB6, chậm, cần ROS jazzy + gz)
#   tests/verify-flight.sh --asan     thêm ctest dưới build-asan (ASan + UBSan)
#   tests/verify-flight.sh --tof      thêm biên dịch DRONE_WITH_VL53L8CX (cần $VL53L8CX_ULD_DIR hoặc build-tof)
# Mã thoát: 0 nếu mọi ID CHỐT đều PASS; 1 nếu có ID chốt FAIL / không có test; ID "TẠM" chỉ báo, không tính.
set -uo pipefail
cd "$(dirname "$0")/.."
GZ=0 ASAN=0 TOF=0
for a in "$@"; do case "$a" in --gz) GZ=1;; --asan) ASAN=1;; --tof) TOF=1;; *) echo "tham số lạ: $a"; exit 2;; esac; done

BUILD=build
cmake -S . -B "$BUILD" -DDRONE_WITH_GZ=ON -DDRONE_TESTS=ON >/dev/null || { echo "FAIL  cmake"; exit 1; }
cmake --build "$BUILD" -j"$(nproc)" 2>&1 | tail -n 3
[ "${PIPESTATUS[0]}" -eq 0 ] || { echo "FAIL  build"; exit 1; }

# ID -> biểu thức chính quy cho `ctest -R` (tên test = <Suite>.<Case>, test mới đặt Suite = <ID>_<chủ đề>).
declare -A RE=(
  [TC1]='^TC1_'
  [TC2]='^TC2_|^Fsm\.ArmDenied|^Fsm\.ArmNeedsFullHold|^Loop\.ArmRefusedUntilGyro'
  [TC3]='^TC3_'
  [TC4]='^TC4_|^MotorRpm\.|^SafetyGate\.'
  [TC5]='^TC5_|^AltitudeController\.|^AltitudeEstimator\.'
  [TC6]='^TC6_'
  [TC8]='^TC8_'
  [AT1]='^AT1_'
  [AT2]='^AT2_'
  [AT3]='^AT3_'
  [AT5]='^AT5_'
  [AT6]='^AT6_|^Fsm\.ImuFaultWhileFlying|^Fsm\.TiltFaultNeedsDuration'
  [AT7]='^AT7_'
  [AT8]='^AT8_'
  [AT9]='^AT9_'
  [RB1]='^RB1_'
  [RB2]='^RB2_|^DroneCan\.'
  [RB3]='^RB3_|^TofZones\.'
  [RB4]='^RB4_'
  [RB5]='^RB5_|^Mixer\.'
  [RB7]='^RB7_'
)
# ID tạm (§21.2): chạy, báo, KHÔNG chấm PASS.
declare -A TMP=( [AT4]='AT4_*' [TC6b]='TC6b_*' )  # bộ lọc gtest (chạy thẳng unit_tests, gồm cả test DISABLED trong ctest)

FAILS=0
run_id() {  # $1=ID $2=regex $3=tạm(0/1)
  local n; n=$(ctest --test-dir "$BUILD" -N -R "$2" | sed -n 's/^Total Tests: //p')
  if [ "${n:-0}" -eq 0 ]; then
    [ "$3" = 1 ] && printf '%-6s TẠM-THIẾU  0 test\n' "$1" || { printf '%-6s FAIL  không có test nào khớp %s\n' "$1" "$2"; FAILS=$((FAILS+1)); }
    return
  fi
  if ctest --test-dir "$BUILD" -R "$2" -j"$(nproc)" >"$BUILD/verify_$1.log" 2>&1; then
    [ "$3" = 1 ] && printf '%-6s TẠM-PASS %3d test (chưa chấm)\n' "$1" "$n" || printf '%-6s PASS  %3d test\n' "$1" "$n"
  else
    [ "$3" = 1 ] && printf '%-6s TẠM-FAIL %3d test (chưa chấm), log %s\n' "$1" "$n" "$BUILD/verify_$1.log" \
                 || { printf '%-6s FAIL  %3d test, log %s\n' "$1" "$n" "$BUILD/verify_$1.log"; FAILS=$((FAILS+1)); }
  fi
}

run_tmp() {  # $1=ID $2=bộ lọc gtest: ID tạm (§21.2), chạy thẳng unit_tests, KHÔNG tính vào mã thoát
  local n; n=$("$BUILD/unit_tests" --gtest_list_tests --gtest_filter="$2" | grep -c '^  ')
  if "$BUILD/unit_tests" --gtest_filter="$2" >"$BUILD/verify_$1.log" 2>&1; then
    printf '%-6s TẠM-PASS %3d test (chưa chấm)\n' "$1" "$n"
  else
    printf '%-6s TẠM-FAIL %3d test (chưa chấm), log %s; chưa đạt:\n' "$1" "$n" "$BUILD/verify_$1.log"
    grep '^\[  FAILED  \] .*\.' "$BUILD/verify_$1.log" | sort -u | grep -v ' ms)' | sed 's/^/         /'
  fi
}

echo "== Tầng 1: toàn bộ ctest (test AT4 / TC6b chưa đạt số liệu bị DISABLED, chấm riêng ở tầng 2)"
if ctest --test-dir "$BUILD" -j"$(nproc)" >"$BUILD/verify_all.log" 2>&1; then
  tail -n 3 "$BUILD/verify_all.log" | sed -n 's/^.*tests passed.*/&/p'
  echo "PASS  ALL ctest"
else echo "FAIL  ALL ctest, log $BUILD/verify_all.log"; FAILS=$((FAILS+1)); fi

echo "== Tầng 2: theo ID (goal-flight.md)"
for id in TC1 TC2 TC3 TC4 TC5 TC6 TC8 AT1 AT2 AT3 AT5 AT6 AT7 AT8 AT9 RB1 RB2 RB3 RB4 RB5 RB7; do run_id "$id" "${RE[$id]}" 0; done
for id in AT4 TC6b; do run_tmp "$id" "${TMP[$id]}"; done
# TC7 = mọi AT chốt (trừ AT4) đều có test và PASS: tổng hợp từ các dòng trên.
# TC9: tài liệu có đủ thẻ bài với điều kiện đi tiếp / hủy ngay.
if [ -f Drone/flight-test-cards.md ] && [ "$(grep -c '^### Thẻ ' Drone/flight-test-cards.md)" -ge 5 ] \
   && [ "$(grep -c 'Đi tiếp khi' Drone/flight-test-cards.md)" -ge 5 ] && [ "$(grep -c 'HỦY NGAY khi' Drone/flight-test-cards.md)" -ge 5 ]; then
  echo "TC9    PASS  thẻ bài (chờ người dùng duyệt)"; else echo "TC9    FAIL  thiếu Drone/flight-test-cards.md hoặc thiếu thẻ"; FAILS=$((FAILS+1)); fi
echo "RB6    (tầng 1: unit test + build drone_sim đã PASS ở trên; 13 kịch bản: --gz)"

if [ "$ASAN" = 1 ]; then
  echo "== ASan + UBSan"
  cmake -S . -B build-asan -DDRONE_SANITIZE=ON -DDRONE_WITH_GZ=OFF >/dev/null && cmake --build build-asan -j"$(nproc)" >/dev/null \
    && ctest --test-dir build-asan -j"$(nproc)" >build-asan/verify_all.log 2>&1 && echo "PASS  ASAN" || { echo "FAIL  ASAN, log build-asan/verify_all.log"; FAILS=$((FAILS+1)); }
fi
if [ "$TOF" = 1 ]; then
  echo "== ToF VL53L8CX (chỉ biên dịch)"
  ULD="${VL53L8CX_ULD_DIR:-$HOME/vendor/stm32duino-VL53L8CX/src}"
  cmake -S . -B build-tof -DDRONE_WITH_GZ=OFF -DDRONE_WITH_VL53L8CX=ON -DVL53L8CX_ULD_DIR="$ULD" >/dev/null \
    && cmake --build build-tof -j"$(nproc)" --target drone_pi >/dev/null && echo "PASS  TOF build" || { echo "FAIL  TOF build"; FAILS=$((FAILS+1)); }
fi
if [ "$GZ" = 1 ]; then
  echo "== Tầng 4: kịch bản Gazebo (RB6, TC5, TC6 có ToF)"
  # run_scenarios.py in "PASS/FAIL <tên>"; range_loss và blind_landing là TẠM (hành vi AT4).
  tests/sim/run_scenarios.sh | tee "$BUILD/verify_gz.log" | sed -E 's/^(PASS|FAIL)  (range_loss|blind_landing)/TẠM-\1 \2/'
  if grep -E '^FAIL  ' "$BUILD/verify_gz.log" | grep -vqE 'range_loss|blind_landing'; then echo "RB6    FAIL"; FAILS=$((FAILS+1)); else echo "RB6    PASS (12 chốt; range_loss + blind_landing tạm)"; fi
fi
echo; [ "$FAILS" -eq 0 ] && echo "TỔNG: PASS (ID tạm AT4, TC6b không tính)" || echo "TỔNG: FAIL ($FAILS mục)"
exit $(( FAILS > 0 ))

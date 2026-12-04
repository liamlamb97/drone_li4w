#!/usr/bin/env bash
# AT1 lớp 2: mã hóa CAN chỉ nằm sau cổng. Ngoài danh sách cho phép, không file nào trong src/ và tools/
# được chứa "hal_can/" hay tên hàm dựng khung / socket CAN. Dùng: lint_can_gate.sh [thư_mục_gốc]
set -uo pipefail
ROOT="${1:-$(dirname "$0")/..}"
cd "$ROOT" || exit 2
PATTERN='hal_can/|raw_command_frame|arming_status_frame|stop_command_frame|encode_raw_command|dronecan::encode|SocketCan|AF_CAN|PF_CAN|linux/can\.h'
# Được phép: can_motor_sink.cpp (cổng), esc_tool + joy_motor_test (thư viện bàn drone_bench).
ALLOWED='^(\./)?(src/hal/linux/can_motor_sink\.cpp|src/app/main_esc_tool\.cpp|src/app/joy_motor_test\.[ch]pp)$'
bad=0
while IFS= read -r f; do
  if [[ ! "$f" =~ $ALLOWED ]] && grep -nE "$PATTERN" "$f" >/dev/null; then
    echo "LINT_CAN_GATE vi phạm: $f"; grep -nE "$PATTERN" "$f" | head -3; bad=1
  fi
done < <(find src tools -type f \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' -o -name '*.c' \) 2>/dev/null | sort)
[ "$bad" -eq 0 ] && echo "lint_can_gate: sạch" || exit 1

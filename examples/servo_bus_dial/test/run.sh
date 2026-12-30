#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
bus=../../../components/mosaico_module_motion_ctrl
work=$(mktemp -d)
trap 'rm -f "$work/test"; rmdir "$work"' EXIT
flags=(-std=c11 -Wall -Wextra -Werror -O2 -I"$bus/include" -I../main)
if [[ ${SANITIZE:-0} == 1 ]]; then
    flags+=(-fsanitize=address,undefined -fno-omit-frame-pointer -no-pie)
fi
for test in "$bus/test/frames_test.c" ./*_test.c; do
    "${CC:-cc}" "${flags[@]}" "$test" ../main/session.c "$bus/servo_bus/servo_ff.c" "$bus/servo_bus/servo_hd1910.c" -lm -o "$work/test"
    "$work/test"
done

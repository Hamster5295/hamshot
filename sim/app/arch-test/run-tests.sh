#!/usr/bin/env bash
set -u

EMU=$1
ELF_DIR=$2
BIN_DIR=$3
OBJCOPY=${CROSS_COMPILE:-riscv64-unknown-elf-}objcopy

mkdir -p "$BIN_DIR"

pass=0
fail=0

while IFS= read -r -d '' elf; do
  rel=${elf#"$ELF_DIR"/}
  bin="$BIN_DIR/${rel//\//_}.bin"
  "$OBJCOPY" -O binary "$elf" "$bin"

  output=$("$EMU" -b"$bin" 2>&1)
  status=$?
  if [ $status -eq 0 ] && grep -q "TEST PASSED" <<<"$output"; then
    pass=$((pass + 1))
    printf "[PASS] %s\n" "$rel"
  else
    fail=$((fail + 1))
    printf "[FAIL] %s\n%s\n" "$rel" "$(tail -5 <<<"$output")" >&2
  fi
done < <(find "$ELF_DIR" -name '*.elf' -print0 | sort -z)

echo "arch-test: $pass passed, $fail failed"
[ $fail -eq 0 ]

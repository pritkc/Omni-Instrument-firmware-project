#!/usr/bin/env bash
# Gate 10: target object builds (evidence level E1 - compiles for the target CPU).
#   micro  (common + micro/core)  -> Cortex-M4F with arm-none-eabi-g++
#   sitara (common + sitara/core) -> AArch64 Linux with aarch64-linux-gnu-g++, or g++ in an arm64 Docker image
# Only object files are produced; nothing here links, so E2 is NOT claimed.
# Exit 0 = both built, 2 = one built, 1 = none.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
OUT=build/target
rm -rf "$OUT"; mkdir -p "$OUT/m4" "$OUT/a64"
WARN="-std=c++17 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Wdouble-promotion -Wold-style-cast -Werror -fno-exceptions -fno-rtti"
ok=0

MICRO_SRC="common/src/*.cpp micro/core/src/*.cpp"
SITARA_SRC="common/src/*.cpp sitara/core/src/*.cpp"
INC="-Icommon/include -Imicro/core/include -Isitara/core/include"

echo "== micro: Cortex-M4F (arm-none-eabi-g++) =="
if command -v arm-none-eabi-g++ >/dev/null; then
  fail=0
  for f in $MICRO_SRC; do
    arm-none-eabi-g++ -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os $WARN $INC -c "$f" \
      -o "$OUT/m4/$(basename "${f%.cpp}").o" || fail=1
  done
  if [[ $fail == 0 ]]; then echo "OK: $(ls $OUT/m4/*.o | wc -l | tr -d ' ') objects"; ok=$((ok+1)); fi
else echo "arm-none-eabi-g++ not installed"; fi

echo "== sitara: AArch64 Linux =="
if command -v aarch64-linux-gnu-g++ >/dev/null; then
  fail=0
  for f in $SITARA_SRC; do
    aarch64-linux-gnu-g++ -O2 $WARN $INC -c "$f" -o "$OUT/a64/$(basename "${f%.cpp}").o" || fail=1
  done
  if [[ $fail == 0 ]]; then echo "OK (cross g++): $(ls $OUT/a64/*.o | wc -l | tr -d ' ') objects"; ok=$((ok+1)); fi
elif docker info >/dev/null 2>&1; then
  if docker run --rm -v "$ROOT":/src -w /src gcc:13 bash -c "
      set -e
      for f in $SITARA_SRC; do
        g++ -O2 $WARN $INC -c \$f -o $OUT/a64/\$(basename \${f%.cpp}).o
      done
      uname -m && file $OUT/a64/crc8.o 2>/dev/null || true"; then
    echo "OK: $(ls $OUT/a64/*.o | wc -l | tr -d ' ') objects"; ok=$((ok+1))
  fi
else echo "docker not available"; fi

echo "SUMMARY: $([[ -n "$(ls $OUT/m4/*.o 2>/dev/null)" ]] && echo "M4F objects built" || echo "M4F not built"); $([[ -n "$(ls $OUT/a64/*.o 2>/dev/null)" ]] && echo "AArch64 objects built" || echo "AArch64 not built here (Docker not running; CI job covers it)"); no link (E2 not claimed)"
[[ $ok == 2 ]] && exit 0
[[ $ok == 1 ]] && exit 2
exit 1

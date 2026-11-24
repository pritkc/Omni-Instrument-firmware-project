#!/usr/bin/env bash
# Gate 11: libFuzzer on the CAN frame decoder. Needs a clang with libFuzzer
# (Homebrew LLVM on macOS, clang on Linux). Usage: tools/fuzz.sh [seconds]
# Exit 0 = ran the whole time with no crash; 1 = crash/property violation;
# 3 = no libFuzzer-capable compiler (reported as NOT RUN, never PASS).
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SECS="${1:-30}"
CLANGXX="${OMNI_LLVM_BIN:-/opt/homebrew/opt/llvm/bin}/clang++"
[[ -x "$CLANGXX" ]] || CLANGXX="$(command -v clang++ || true)"
[[ -n "$CLANGXX" ]] || { echo "no clang++ found"; exit 3; }
OUT="$ROOT/build/fuzz"; mkdir -p "$OUT/corpus" "$OUT/crashes"
cp -n "$ROOT"/tests/fuzz/corpus/* "$OUT/corpus/" 2>/dev/null || true

"$CLANGXX" -std=c++17 -g -O1 -fsanitize=fuzzer,address,undefined -fno-sanitize-recover=undefined \
  -I"$ROOT/common/include" "$ROOT/tests/fuzz/fuzz_frame_decoder.cpp" \
  "$ROOT"/common/src/{crc8,protocol,rx_channel}.cpp -o "$OUT/fuzz_frame_decoder" \
  || { echo "could not build the fuzzer (is libFuzzer installed?)"; exit 3; }

"$OUT/fuzz_frame_decoder" -max_total_time="$SECS" -artifact_prefix="$OUT/crashes/" "$OUT/corpus" 2>&1 | tail -5
rc=${PIPESTATUS[0]}
[[ $rc == 0 ]] && echo "fuzz: $SECS s, no crash" || echo "fuzz: FAILED (rc=$rc), see build/fuzz/crashes"
exit $((rc == 0 ? 0 : 1))

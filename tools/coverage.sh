#!/usr/bin/env bash
# Gate 6: llvm-cov line + branch coverage of the logic libraries (not tests, sim or
# third-party). Prints the numbers. Exit 0 only at 100% line AND branch; exit 2 when
# below (the gate then reports PARTIAL with the figures, never PASS).
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export OMNI_LLVM_BIN="${OMNI_LLVM_BIN:-/opt/homebrew/opt/llvm/bin}" # Homebrew default; the Dockerfile sets its own
LLVM="$OMNI_LLVM_BIN"
cmake --preset coverage >/dev/null && cmake --build --preset coverage >/dev/null || exit 1
rm -rf build/coverage/profiles
ctest --preset coverage >/dev/null || exit 1
"$LLVM/llvm-profdata" merge -sparse build/coverage/profiles/*.profraw -o build/coverage/all.profdata || exit 1
if [[ -n "${OMNI_COVERAGE_HTML:-}" ]]; then # optional browsable report, e.g. for the CI artifact
  "$LLVM/llvm-cov" show build/coverage/tests/unit_tests -object build/coverage/tests/sil_tests \
    -instr-profile=build/coverage/all.profdata -format=html -show-branches=count \
    -ignore-filename-regex='(_deps|/tests/|/sim/|/usr/)' -output-dir="$OMNI_COVERAGE_HTML" || exit 1
fi
"$LLVM/llvm-cov" export build/coverage/tests/unit_tests -object build/coverage/tests/sil_tests \
  -instr-profile=build/coverage/all.profdata -summary-only \
  -ignore-filename-regex='(_deps|/tests/|/sim/|/usr/)' 2>/dev/null |
python3 -c '
import json, os, sys
t = json.load(sys.stdin)["data"][0]["totals"]
if os.environ.get("OMNI_COVERAGE_SUMMARY"):  # totals as JSON, e.g. for the site
    json.dump({k: t[k] for k in ("lines", "branches")}, open(os.environ["OMNI_COVERAGE_SUMMARY"], "w"))
line, br = t["lines"]["percent"], t["branches"]["percent"]
print("line coverage   %.2f%% (%d/%d)" % (line, t["lines"]["covered"], t["lines"]["count"]))
print("branch coverage %.2f%% (%d/%d)" % (br, t["branches"]["covered"], t["branches"]["count"]))
print("SUMMARY: line %.1f%%, branch %.1f%% (target 100%%)" % (line, br))
sys.exit(0 if line >= 99.999 and br >= 99.999 else 2)
'

#!/usr/bin/env bash
# Gate 9: clang-tidy + cppcheck over the first-party logic libraries.
# Pass = zero findings from both. Findings that are justified are suppressed
# explicitly in .clang-tidy / the cppcheck command below, with a reason.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
LLVM="${OMNI_LLVM_BIN:-/opt/homebrew/opt/llvm/bin}"
cmake --preset dev >/dev/null || exit 1
FILES=$(find common/src micro/core/src sitara/core/src -name '*.cpp' | sort)
rc=0
echo "== clang-tidy =="
# shellcheck disable=SC2086
"$LLVM/clang-tidy" -p build/dev --quiet $FILES 2>&1 | grep -E "warning:|error:" | sort -u > build/gate-logs/tidy_findings.txt
cat build/gate-logs/tidy_findings.txt
[[ -s build/gate-logs/tidy_findings.txt ]] && rc=1
echo "== cppcheck =="
cppcheck --std=c++17 --enable=warning,performance,portability --inline-suppr --error-exitcode=1 \
  --suppress=missingIncludeSystem -I common/include -I micro/core/include -I sitara/core/include \
  --quiet $FILES || rc=1
exit $rc

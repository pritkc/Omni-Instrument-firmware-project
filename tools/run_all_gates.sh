#!/usr/bin/env bash
# Runs every gate from the validation plan and prints a summary.
# A gate that is not built yet prints NOT IMPLEMENTED; a partly built gate
# prints PARTIAL. Neither ever counts as PASS.
#
# Usage: tools/run_all_gates.sh
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
LOG_DIR="$ROOT/build/gate-logs"
mkdir -p "$LOG_DIR"

SIL_MANIFEST="tests/sil/scenarios.txt"

declare -a NAMES=() RESULTS=()
must_failed=0

record() { # name result tier
  NAMES+=("$1"); RESULTS+=("$2")
  if [[ "$3" == "Must" && "$2" != "PASS" ]]; then must_failed=1; fi
}

run_gate() { # name tier logfile command...
  local name="$1" tier="$2" log="$LOG_DIR/$3"; shift 3
  if "$@" >"$log" 2>&1; then
    record "$name" PASS "$tier"
  else
    record "$name" "FAIL (see ${log#"$ROOT"/})" "$tier"
  fi
}

not_impl() { record "$1" "NOT IMPLEMENTED" "$2"; }

# --- Gate 1: strict compile ------------------------------------------------
run_gate "G1  strict compile (dev)" Must g1_build.log \
  bash -c 'cmake --preset dev && cmake --build --preset dev'
g1_ok=$([[ "${RESULTS[0]}" == PASS ]] && echo 1 || echo 0)

# --- Gate 2: unit tests (an empty selection is a failure) -------------------
if [[ $g1_ok == 1 ]]; then
  run_gate "G2  unit tests" Must g2_unit.log \
    ctest --preset dev --no-tests=error -R '^unit\.'
else
  record "G2  unit tests" "SKIPPED (G1 failed)" Must
fi

# --- Gate 3: SIL fault scenarios -------------------------------------------
# PASS only if every scenario ID in the manifest is registered as a test and
# all registered SIL tests pass. Fewer registered than required -> PARTIAL.
g3() {
  local log="$LOG_DIR/g3_sil.log"
  if [[ ! -f "$SIL_MANIFEST" ]]; then
    record "G3  SIL scenarios" "FAIL (manifest $SIL_MANIFEST missing)" Must; return
  fi
  local required
  required="$(grep -oE '^SIL_[0-9]{3}' "$SIL_MANIFEST" | sort -u)"
  local n_req
  n_req="$(grep -c . <<<"$required")"
  if [[ $g1_ok != 1 ]]; then
    record "G3  SIL scenarios" "SKIPPED (G1 failed)" Must; return
  fi
  local registered
  registered="$(ctest --preset dev -N -R '^sil\.' 2>/dev/null | grep -oE 'SIL_[0-9]{3}_' | sed 's/_$//' | sort -u)"
  local missing n_have
  missing="$(comm -23 <(echo "$required") <(echo "$registered"))"
  n_have=$(( n_req - $(grep -c . <<<"$missing") ))
  if [[ $n_have -eq 0 ]]; then
    record "G3  SIL scenarios" "NOT IMPLEMENTED (0/$n_req)" Must; return
  fi
  if ! ctest --preset dev --no-tests=error -R '^sil\.' >"$log" 2>&1; then
    record "G3  SIL scenarios" "FAIL (see ${log#"$ROOT"/})" Must; return
  fi
  if [[ -n "$missing" ]]; then
    echo "Missing scenarios:" >>"$log"; echo "$missing" >>"$log"
    record "G3  SIL scenarios" "PARTIAL ($n_have/$n_req, see ${log#"$ROOT"/})" Must; return
  fi
  record "G3  SIL scenarios" PASS Must
}
g3

# --- Gate 4: supplied header unchanged -------------------------------------
run_gate "G4  brief files unchanged (SHA-256)" Must g4_hash.log tools/check_header_hash.sh

# --- Gates 5-11 (Should / Could) -------------------------------------------
if [[ -x tools/trace.py ]]; then
  run_gate "G5  requirement trace" Should g5_trace.log python3 tools/trace.py
else
  not_impl "G5  requirement trace" Should
fi
# G6: 100% line + branch of the logic libraries. Below 100% is PARTIAL with the figures.
run_graded() { # name tier logfile script  (exit 0 PASS, 2 PARTIAL, else FAIL)
  local name="$1" tier="$2" log="$LOG_DIR/$3"; shift 3
  "$@" >"$log" 2>&1; local rc=$?
  if [[ $rc == 0 ]]; then record "$name" PASS "$tier"
  elif [[ $rc == 2 ]]; then record "$name" "PARTIAL ($(grep '^SUMMARY:' "$log" | tail -1 | cut -c10-))" "$tier"
  else record "$name" "FAIL (see ${log#"$ROOT"/})" "$tier"; fi
}
run_graded "G6  coverage 100% line+branch" Should g6_coverage.log tools/coverage.sh
# G7: the whole suite under ASan + UBSan.
run_gate "G7  ASan + UBSan" Should g7_asan.log \
  bash -c 'cmake --preset asan && cmake --build --preset asan && ctest --preset asan --no-tests=error'
record "G8  TSan" "NOT APPLICABLE (no threaded code ships)" Should
run_gate "G9  clang-tidy + cppcheck" Should g9_static.log tools/static_analysis.sh
run_graded "G10 target object build (E1)" Should g10_target.log tools/target_build.sh
# G11: libFuzzer on the frame decoder (30 s). Exit 3 = no libFuzzer-capable clang here.
tools/fuzz.sh 30 >"$LOG_DIR/g11_fuzz.log" 2>&1; rc=$?
if [[ $rc == 0 ]]; then record "G11 fuzz decoder (30 s)" PASS Could
elif [[ $rc == 3 ]]; then record "G11 fuzz decoder" "NOT RUN (no libFuzzer-capable clang)" Could
else record "G11 fuzz decoder" "FAIL (see ${LOG_DIR#"$ROOT"/}/g11_fuzz.log)" Could; fi


# --- Summary ----------------------------------------------------------------
echo
echo "================ Gate summary ================"
for i in "${!NAMES[@]}"; do
  printf '%-40s %s\n' "${NAMES[$i]}" "${RESULTS[$i]}"
done
echo "=============================================="
echo "Logs: ${LOG_DIR#"$ROOT"/}/"
if [[ $must_failed == 1 ]]; then
  echo "RESULT: Must-tier gates NOT all green."
  exit 1
fi
echo "RESULT: all Must-tier gates green."

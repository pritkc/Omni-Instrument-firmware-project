#!/usr/bin/env bash
# Gate 4: the supplied brief files must stay byte-identical (spec §5.1).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# path  expected-sha256
EXPECTED=(
  "brief/CurrentMismatchMonitor.hpp 4fe25d4f7287c52f39310b99167acdc14a34a1a7c0cf4eeb8bb80fc2fa268cd5"
  "brief/Firmware_Project_V1_Updated.pdf a419e8ed66b80b0e0298d8f66f7f4ffe593e4539012e9da4006684792630d720"
)

sha256() {
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum "$1" | awk '{print $1}'
  else
    shasum -a 256 "$1" | awk '{print $1}'
  fi
}

status=0
for entry in "${EXPECTED[@]}"; do
  path="${entry%% *}"
  want="${entry##* }"
  if [[ ! -f "$ROOT/$path" ]]; then
    echo "MISSING  $path"
    status=1
    continue
  fi
  got="$(sha256 "$ROOT/$path")"
  if [[ "$got" == "$want" ]]; then
    echo "OK       $path"
  else
    echo "CHANGED  $path (got $got)"
    status=1
  fi
done
exit "$status"

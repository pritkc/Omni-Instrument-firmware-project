#!/usr/bin/env python3
"""Fail if the numbers quoted in the docs drift from the code.

Checks test counts (ctest -N on build/dev), requirement counts (spec section 9 and
tools/trace.py) and the SIL scenario count against every figure the README and
docs/ quote. Run after building the dev preset.
"""
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import trace  # noqa: E402  (tools/trace.py)


def ctest_count(regex):
    out = subprocess.run(["ctest", "--test-dir", str(ROOT / "build" / "dev"), "-N", "-R", regex],
                         capture_output=True, text=True, check=True).stdout
    return int(re.search(r"Total Tests: (\d+)", out).group(1))


unit, sil = ctest_count(r"^unit\."), ctest_count(r"^sil\.")
scenarios = len(re.findall(r"^SIL_\d{3}", (ROOT / "tests/sil/scenarios.txt").read_text(), re.M))
reqs = trace.spec_requirements()
covered = sum(1 for r in reqs if trace.tests_by_requirement().get(r))
actual = {"unit": unit, "sil": sil, "total": unit + sil, "reqs": len(reqs), "covered": covered}

# (pattern, which number its first group must equal)
PATTERNS = [
    (r"(\d+) unit tests", "unit"),
    (r"(\d+) unit \+ \d+ SIL", "unit"),
    (r"\d+ unit \+ (\d+) SIL", "sil"),
    (r"(\d+) software-in-the-loop \(SIL\)", "sil"),
    (r"(\d+) SIL (?:fault )?scenarios", "sil"),
    (r"all (\d+) tests", "total"),
    (r"(\d+) numbered requirements", "reqs"),
    (r"(\d+) of \d+ requirements", "covered"),
    (r"\d+ of (\d+) requirements", "reqs"),
    (r"(\d+) requirements, \d+ with", "reqs"),
    (r"\d+ requirements, (\d+) with", "covered"),
]

errors = []
if scenarios != sil:
    errors.append(f"tests/sil/scenarios.txt lists {scenarios} scenarios but ctest has {sil} SIL tests")
for path in [ROOT / "README.md", *sorted((ROOT / "docs").glob("*.md"))]:
    text = path.read_text()
    for pattern, key in PATTERNS:
        for m in re.finditer(pattern, text):
            if int(m.group(1)) != actual[key]:
                line = text.count("\n", 0, m.start()) + 1
                errors.append(f"{path.relative_to(ROOT)}:{line}: '{m.group(0)}' but actual {key} = {actual[key]}")

print("actual:", ", ".join(f"{k}={v}" for k, v in actual.items()))
for e in errors:
    print("MISMATCH", e)
sys.exit(1 if errors else 0)

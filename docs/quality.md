# Quality gates and CI

For: checking how the claims in the README are verified and reproducing any of them.

## Run everything

```bash
tools/run_all_gates.sh
```

Same toolchain as CI, on any machine with Docker (the named volume keeps container builds out of the host `build/`):

```bash
docker build -t omni-fw . && docker run --rm -v "$PWD":/src -v omni-build:/src/build omni-fw
```

The [`Dockerfile`](../Dockerfile) pins Ubuntu 24.04 with GCC 13, Clang/LLVM 18, cppcheck, `arm-none-eabi-g++` and `aarch64-linux-gnu-g++`. [`.devcontainer/`](../.devcontainer/devcontainer.json) opens the same image in VS Code.

## Gates

| Gate | Checks | Pass means | Script | CI job |
|---|---|---|---|---|
| G1 | strict build: `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Wold-style-cast -Werror`, no exceptions or RTTI in firmware libraries | zero warnings, GCC and Clang | `cmake --build --preset dev` | host |
| G2 | unit tests | 158 pass | `ctest -R '^unit\.'` | host |
| G3 | SIL scenarios | every ID in [`scenarios.txt`](../tests/sil/scenarios.txt) is registered and passes | in `run_all_gates.sh` | host |
| G4 | supplied brief files | SHA-256 unchanged | [`check_header_hash.sh`](../tools/check_header_hash.sh) | - |
| G5 | requirement trace | every requirement except REQ-THR-001 (threaded runner only) has a test; [matrix](requirement_matrix.md) | [`trace.py`](../tools/trace.py) | host, analysis |
| G6 | coverage of `common/`, `micro/core/`, `sitara/core/` | 100 % line and branch | [`coverage.sh`](../tools/coverage.sh) | coverage |
| G7 | ASan + UBSan on the full suite | no reports | `--preset asan` | sanitizers |
| G8 | ThreadSanitizer | not applicable: no threaded code ships | - | - |
| G9 | clang-tidy + cppcheck | zero findings; each disabled check has a reason in [`.clang-tidy`](../.clang-tidy) | [`static_analysis.sh`](../tools/static_analysis.sh) | analysis |
| G10 | target objects | Cortex-M4F and AArch64 compile with the G1 flags (no link) | [`target_build.sh`](../tools/target_build.sh) | targets |
| G11 | libFuzzer on the frame decoder | 30 s, no crash; properties: never accepts a bad CRC, rejects single-bit flips, unpack/pack round-trips | [`fuzz.sh`](../tools/fuzz.sh) | fuzz |

[`check_counts.py`](../tools/check_counts.py) also fails CI if a figure quoted in the README or `docs/` (test counts, requirement counts) differs from the code.

## CI

Every push runs [`ci.yml`](../.github/workflows/ci.yml). Jobs run in parallel; the whole workflow takes about 1.5 minutes.

| Job | Runs | Artifact |
|---|---|---|
| host (g++, clang++) | G1, G2, G3, G5; regenerates the requirement matrix and the SIL plots; checks doc figures; writes a job summary | `test-evidence`: JUnit XML, `requirement_matrix.md`, SIL plots |
| sanitizers | G7 | - |
| analysis | G9, G5 | - |
| coverage | G6 | `coverage-html` (browsable report), `coverage-summary` (totals for the site) |
| fuzz | G11 | - |
| targets | G10 | - |
| site | after every job above passes: builds the static site from the docs and the test, coverage and requirement data | `site` |
| deploy | publishes the site to Cloudflare Pages behind a password; runs only when the repository variable `CLOUDFLARE_PROJECT` is set | - |

## Site

```bash
python3 -m venv build/venv && build/venv/bin/pip install -r site/requirements.txt
build/venv/bin/python site/build.py --out build/site --junit build/dev/results.xml
```

[`site/build.py`](../site/build.py) renders `README.md` and `docs/` and adds an Evidence page from the JUnit results, `scenarios.txt`, the requirement trace and (optionally) the coverage totals. All figures are also written to `site-data.json`. Every file the docs link to is also shown as a source page, so code links work without repository access. Nothing from `brief/` is copied into the site. On Cloudflare, [`functions/_middleware.js`](../site/functions/_middleware.js) shows a password-only login page (the `SITE_PASSWORD` secret of the Pages project) and keeps visitors in with a signed cookie for 7 days; changing the password signs everyone out.

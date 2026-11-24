# Validation plan: SIL and HIL

> Brief, question 4: the infrastructure to validate all firmware, what the testers look like (HIL and SIL architecture), the hardware to buy/set up and the software to write.

The SIL half is built ([`tests/sil/`](../tests/sil/), runs in CI); the HIL half is a proposal. Symbols (S4, F5, A10, Q-2, …) are explained in the [glossary](glossary.md).

## 1. Test levels

| Level | Runs | Answers |
|---|---|---|
| Unit + SIL | every commit, in CI | Does the code do what the spec says, given the models of drive, sensors and bus? |
| HIL | nightly, and blocking for release | Do the real drive, sensors, bus and timing match those models? |
| Dyno | release | Real loads, temperature, EMC |

SIL cannot validate the models it is built on (the 2-cycle reference-to-feedback delay, `R1 = |i_q|/√2`, the CAN transport contract). HIL measures them (§3).

## 2. SIL (built, in this repository)

```
 ┌──────────────────────── host / CI, deterministic time ──────────────────────────┐
 │  Sitara core ◄── InMemoryCanBus ──► micro core        (the real production code) │
 │       │            ▲ fault injection: drop / duplicate / corrupt / delay /       │
 │  FakeAlgorithm ──► MotorModel         rewrite payload / inject frame             │
 │       ▲  drive faults: feedback offset, ignores reference/disable, dead speed loop│
 │  SilRig (1 ms tick, restartable Sitara, sensor faults, 2³² ms wrap offset)       │
 └───────────────────────────────────────────────────────────────────────────────────┘
```

* Same code as the target: the Sitara and micro cores are compiled unchanged; only time and I/O are faked. There is no wall-clock, so every scenario is reproducible and fast (the whole suite runs in seconds).
* Transport contract enforced exactly: `InMemoryCanBus` discards, counts and never delivers a late age-carrying frame.
* Scenario list: [`tests/sil/scenarios.txt`](../tests/sil/scenarios.txt) lists SIL_001 … SIL_038 and is the only list. The SIL gate (G3) passes only if every ID is registered as a test and all pass; otherwise it reports `PARTIAL` or `NOT IMPLEMENTED`.
* What they check: observable outcomes with timing, for example SIL_003 (Target Handler silent → controlled ramp ≤ R_F), SIL_010/011 (divergence → lamp → F6), SIL_029 (full-scale fault ramp ≤ 100 ms with no F11 and no false divergence), SIL_030 (drive ignores the ramp → F11 within ~250 ms), SIL_033 (disable not confirmed → F14 → process data stopped → SAFE_STOP), SIL_035 (a 30 ms-late frame is never accepted as fresh), SIL_019-021/025/026/036 (reset handshake), SIL_024 (clock wrap).
* Also in CI: unit tests per module (boundary cases in spec §5.5), a requirement-trace script (every REQ referenced), ASan/UBSan, clang-tidy, cppcheck, coverage (100 % lines and branches of the logic libraries), and target object builds (Cortex-M4F, AArch64). A libFuzzer harness on the frame decoder (`tests/fuzz/`, `tools/fuzz.sh`) checks "never accepts a bad CRC", single-bit-flip rejection, canonical unpack/pack and the receiver rules on arbitrary bytes.

### What the scenarios show

Traces from three scenarios, plotted from the real run (one CSV row per simulated ms):

![SIL_029 full-scale fault ramp](img/sil_029_fault_ramp.svg)

300 A reaches zero 99 ms after F4 and the drive output is disabled; the micro's monitor stays Healthy throughout, so the fault ramp does not cause a false divergence.

![SIL_010 current divergence](img/sil_010_divergence.svg)

The micro's sensor starts reading half. The monitor goes Suspect on the first aligned comparison and Fault 118 ms after injection (bound: 100-130 ms); the lamp comes on in the same cycle and the Sitara raises F6 and requests a disable in the same ms.

![SIL_033 disable not confirmed](img/sil_033_disable_not_confirmed.svg)

F1 forces an immediate zero reference and disable request. The drive does not report "output disabled", so F14 fires at +11 ms, EtherCAT process data stops and the drive's own watchdog disables the output.

Regenerate:

```bash
mkdir -p build/sil-trace
OMNI_SIL_TRACE_DIR=$PWD/build/sil-trace ctest --preset dev -R 'SIL_0(10|29|33)'
python3 tools/plot_sil.py build/sil-trace docs/img
```

Requirement → test → result: [`requirement_matrix.md`](requirement_matrix.md) (53 requirements, 52 with passing tests; the remaining one applies only to a threaded runner). CI regenerates it from the ctest JUnit output on every push and uploads it with the plots as the `test-evidence` artifact.

[Checked by](requirement_matrix.md): REQ-AGE-004

## 3. HIL (proposed)

### Architecture

```
  HIL simulator (real-time plant emulator)               Devices under test (real firmware)
  ┌───────────────────────────────────────┐             ┌──────────────────────────┐
  │ motor + inverter model (i_d/i_q, speed)│◄─EtherCAT──►│ Sitara board (Linux, RT) │
  │ EtherCAT drive simulator (status word, │             │   state machine + algo   │
  │   enable/disable timing, watchdog)     │             └───────────┬──────────────┘
  │ I2C current-sensor + speed-pulse        │──I2C / GPIO─►┌─────────┴──────────────┐
  │   emulation (noise, NACKs, drift)       │             │ STM32G474 board (micro)  │──► lamp
  │ fault-injection relays                  │◄───CAN──────►│                          │
  └──────────────┬──────────────────────────┘             └──────────────────────────┘
       USB-CAN logger + injector, Saleae (lamp, CAN, I2C, cycle GPIO), relay board, Raspberry Pi runner
```

### Rig: what to buy and set up

| Block | Build | Injects / measures |
|---|---|---|
| Sitara DUT | the production Sitara board (part and kernel per Q-8), PREEMPT_RT image, deployed over SSH | WCET and jitter, EtherCAT master timing |
| Micro DUT | NUCLEO-G474RE until the production board exists; flashed over SWD (ST-Link or probe-rs) at the start of every run | real FDCAN, I2C, watchdog |
| Drive | the real EtherCAT drive on a small motor or locked rotor; for fault cases, an EtherCAT slave evaluation board (LAN9252-class) running a drive model | status word, disable timing, process-data watchdog, "drive ignores disable/reference" (Q-6, Q-10) |
| Sensor emulator | RP2040 board as the I2C target at the sensor's address, PIO for speed pulses, commanded by the runner over USB | value, noise, offset/scale, NACK, clock stretching, stuck SDA, acquisition stop |
| CAN | two USB-CAN adapters on SocketCAN: a passive logger with hardware timestamps, and an injector; a third pair in gateway mode for delay tests | corrupt, wrong-ID, duplicate, delayed frames; error frames and bus-off; extra bus load |
| Power | USB relay board on each DUT supply, plus a programmable supply on the micro | power cycles, brown-out, peer restart |
| Timing | Saleae logic analyzer on lamp GPIO, CAN TX/RX, I2C, and a Sitara GPIO toggled every control cycle | lamp latency, CAN stamp → wire time (A10), cycle jitter |
| Runner | Raspberry Pi 5 per bench running pytest; results pushed to CI | orchestration and reporting |

### Software to write

| Component | What it does |
|---|---|
| pytest fixtures | flash both DUTs, power-cycle via relays, open the CAN logger/injector (`python-can`), connect the sensor emulator, start a Saleae capture per test |
| Scenario reuse | each HIL test is named after its SIL ID and asserts the same bound, read from `scenarios.txt`; a test that passes in SIL and fails on HIL points at a wrong model, not at the logic |
| Timing checks | parse each Saleae capture (Logic 2 automation API) and assert the bounds in the fault-injection matrix below, e.g. lamp ≤ 130 ms after injection |
| Plant model | motor/drive dynamics from the real motor parameters (Q-4) for closed-loop runs on the drive simulator |
| Reporting | JUnit XML per run fed to the same `tools/trace.py`, so SIL and HIL share one requirement matrix; HIL runs nightly and gates releases |

### Fault-injection matrix

| Fault | Expected response and bound | SIL | HIL method | Measured with |
|---|---|---|---|---|
| Corrupt CRC, wrong ID, duplicate, counter gap | dropped and counted by reason; no state change | SIL_014-017 | injector node | CAN logger; drop counters in `0x030` |
| Frame delayed 30 ms, or sample age > 20 ms | never accepted as fresh; micro data invalid → Fault within 50 ms | SIL_013, 035 | gateway adds delay | CAN logger timestamps; `0x030` flags |
| Peer restart | counter resync; a reused reset request ID is evaluated as new | SIL_018, 026 | relay power-cycles the Sitara | CAN logger; reset result in `0x030` |
| 4 bus-offs in 10 s | F12, controlled ramp | SIL_034 | injector forces error frames | CAN logger; state in `0x020` |
| Micro not monitoring > 150 ms | F7, controlled ramp | SIL_038 | hold the micro in reset | state in `0x020` |
| Sensor reads wrong (scale) | micro Fault + lamp in 100-130 ms; Sitara F6 | SIL_010, 011 | sensor emulator scale | Saleae: injection trigger → lamp GPIO |
| Sensor stops while ring holds history | data invalid → Fault within 50 ms | SIL_032 | emulator NACKs or holds SDA low | Saleae: I2C + lamp GPIO |
| Algorithm fault bit | immediate disable, 1 cycle | SIL_004-006 | fault hook in a debug algorithm build | Saleae: cycle GPIO; drive status word |
| Drive current ≠ reference | CMM fault → F5 immediate disable after 100 ms | SIL_007-009 | drive model feedback offset | drive model log; state in `0x020` |
| Drive ignores the fault ramp | F11 within 250 ms | SIL_030 | drive model holds current | drive model log; state in `0x020` |
| Drive ignores the disable | F14 at 10 ms, process data stopped, SAFE_STOP | SIL_033 | drive model ignores disable | EtherCAT capture; drive model log |
| Target Handler silent | F4, ramp ≤ 100 ms (also in speed mode) | SIL_003, 037 | runner stops sending commands | drive model current trace |
| Current in STANDBY | F11 | SIL_022 | drive model injects current | state in `0x020` |
| Counter wrap at 2³² ms | timers stay correct | SIL_024 | SIL only | - |
| Sitara hangs while EtherCAT continues | micro lamp ≈ 100 ms; nothing stops the motor (STO proposed) | not modelled | `SIGSTOP` the state-machine thread, keep the EtherCAT master running | Saleae: lamp GPIO; motor current |

### Simulation models and how HIL checks them

SIL passes only if these models are right. Each row says what the model assumes and how a wrong assumption would show up on the rig.

| Model (`sim/`) | Assumes | Wrong on hardware would show as | HIL check | Question |
|---|---|---|---|---|
| `MotorModel`: drive current | current = reference delayed exactly 2 cycles (D); no loop dynamics | CMM false alarms (F5) on every current step if the real loop is slower | reference→feedback step response | Q-3 |
| `MotorModel`: speed | first-order: 20 rpm/s per A, friction 0.2/s | F13 deadline too tight or too loose in speed-mode stops | Off from full speed, measure decel | Q-4 |
| `FakeAlgorithm`: speed loop | P-only, 0.5 A/rpm, slewed at 500 A/s | different ramp shapes; same pass bounds | speed steps on the real algorithm | - |
| `FakeAlgorithm`: fault-stop override | a TORQUE + `FAULT_STOP` command is accepted in any cycle and the speed loop has no authority (A17) | controlled ramps in speed mode fall back to immediate disable | F4 in speed mode on the real algorithm | Q-11 |
| `FakeAlgorithm`: process-data watchdog | output off in the cycle process data stops (A13) | F14 "output off" time grows by the real watchdog timeout | stop process data, scope current | Q-6 |
| `R1 = \|i_q\|/√2` (code and plant) | no field weakening, amplitude-invariant Park, steady state in 1 ms | micro divergence under load or field weakening | drive current vs a reference probe | Q-1 |
| Micro sensors | ideal averaged RMS current and speed at 1 kHz, no noise or drift | noise and drift eat the tolerance; I2C NACKs read as invalid data | sensor emulator + EMC run with the motor on | Q-5 |
| `InMemoryCanBus` | every age-carrying frame is delivered within 2 ms of its stamp or dropped (A10) | a late `0x110` on Linux accepted as fresh | timestamped capture at both ends | Q-2 |
| Control period | exactly 1 ms, no jitter (A1, A2) | F10 overruns; timing bounds shift | `cyclictest` + cycle GPIO on Saleae | Q-2 |

HIL-only checks beyond the matrix: lamp OR-logic and its unpowered state (Q-9), brown-out and watchdog reset, real bus-off recovery on both nodes.

### Runner: one test end to end

Each bench is a Raspberry Pi provisioned from one script (pyinfra): Python env, `python-can`, Saleae Logic 2, probe-rs, udev rules for the adapters. A run flashes both boards from the CI artifacts of the commit under test, then runs pytest and uploads JUnit XML. A proposed sample, written against fixtures that do not exist yet:

```python
# hil/tests/test_sil_010_divergence.py: same ID, same bound as SIL_010
import pytest

@pytest.mark.req("REQ-DIV-003", "REQ-DIV-005")
def test_sil_010_current_divergence(rig):
    rig.power_cycle()                                  # relay board, both DUTs
    rig.target_handler.run_torque(amps=50)             # python-can on the Target Handler side
    rig.wait_state("RUNNING", timeout_s=2)
    rig.wait_steady(seconds=1)

    with rig.saleae.capture(channels=["lamp", "inject"]) as cap:
        rig.sensor.set_scale(0.5)                      # emulator: micro now reads half
        rig.saleae.pulse("inject")                     # timing reference
        rig.wait_state("FAULT", timeout_s=1)

    lamp_ms = cap.delay("inject", "lamp", edge="rising")
    assert 100 <= lamp_ms <= 130                       # bound from scenarios.txt
    assert rig.can.last("0x020").fault_bits & F6
    assert rig.can.count("0x011") >= 1
```

### Sensor emulator interface

The RP2040 answers at the sensor's I2C address with scripted values, and the runner drives it over USB serial:

| Command | Effect on the micro |
|---|---|
| `value <amps> <rpm>` | normal readings |
| `scale <k>` / `offset <a>` | wrong but plausible readings: divergence |
| `noise <rms>` / `drift <a/s>` | tolerance margin under realistic error |
| `nack <n>` / `stretch <us>` | failed or slow acquisitions: invalid data after 5 ms |
| `hold_sda` | stuck bus: acquisition stops while the ring still holds history (SIL_032) |
| `pulses <hz>` | speed input through PIO |

## 4. Release process

1. Every commit: build with strict warnings, unit + SIL, sanitizers, static analysis, trace, target objects (CI).
2. Nightly: HIL regression of the full SIL scenario set plus the HIL-only tests; timing dashboards.
3. Release: dyno/vehicle run, thermal and EMC, an independent review of the requirement matrix, and sign-off of the open questions that remain (spec §11).

# Divergence monitor and physical concerns

> Brief, question 3: on the micro, set the Fault Indicator Lamp when the commutator's reported speed/current diverge from the micro's own measurements; the coding practices and methods used; the physical concerns of the design and how to audit them.

Spec: §2 (signals), §3 (age), §6 (micro monitor). Symbols: [glossary](glossary.md). Code: [`DivergenceMonitor.cpp`](../micro/core/src/DivergenceMonitor.cpp), [`SampleRing.cpp`](../micro/core/src/SampleRing.cpp), [`MicroApp.cpp`](../micro/core/src/MicroApp.cpp).

## 1. How the lamp gets set when reported ≠ actual

```mermaid
stateDiagram-v2
    [*] --> Healthy
    Healthy --> Suspect: divergent or invalid sample
    Suspect --> Healthy: valid and agreeing
    Suspect --> Fault: invalid >= 50 ms, or abnormal >= 100 ms
    Fault --> Healthy: reset handshake after >= 500 ms valid agreement
    note right of Fault: lamp on same cycle, 0x011 every 10 ms
```

The micro owns the check, independently of the Sitara (it does not depend on the Sitara's acknowledgement). Two instances, current (M1 vs R1) and speed (M2 vs R2), run every 10 ms:

1. Take the latest accepted reported sample and its effective age (spec §3). Reject anything stale, with an invalid age, or older than 20 ms.
2. Compare with the micro's own sample from that age ago, from a 32-entry ring (1 kHz → 32 ms), not with its latest sample. This removes the false alarms a plain compare would raise during every ramp.
3. Validity needs both an aligned historical sample *and* a sensor acquisition ≤ 5 ms ago, checked separately: old data left in the ring after the sensor stops does not count.
4. Tolerance: `abs + rel × min(|R|, |M|) + slew allowance`, capped (current 2 A + 10 % + 2 A, cap 10 A; speed 50 rpm + 5 % + 20 rpm, cap 500 rpm). The smaller magnitude is used so a wrong value cannot widen its own tolerance; the allowances are constants, never calculated from live measurements.
5. Timers: Healthy → Suspect on a divergent *or* invalid sample; invalid for 50 ms, or abnormal (divergent or invalid) for 100 ms → Fault. Alternating bad samples still fault within 100 ms.
6. Fault is latched. On entry the lamp is switched on in the same cycle, `0x030` flags are set and `0x011` repeats every 10 ms. It clears only through the reset handshake after ≥ 500 ms of valid agreement.
7. The lamp also comes on when any monitor faults, when the Sitara link is lost (no `0x200` for 300 ms) or degraded (> 20 bad frames/s, or an RX queue overflow, even while good frames still arrive), and until the first valid comparison after boot. Reported values count as valid only when the drive flags in `0x110` say drive status OK.
8. Monitor ready (`0x030` bit 6) is set only with fresh sensors, a valid agreeing comparison on both monitors, both Healthy and the link not degraded. The Sitara will not run without it, so a dead monitor can never look like a healthy one.

During a Sitara fault ramp (3000 A/s, faster than normal slew) the micro widens its current allowance to 12 A (cap 20 A) *only* while an accepted `0x020`/`0x010` from the last 32 ms reports FAULT/SAFE_STOP (SIL_029/031). Residual risk: a faulty Sitara stuck reporting FAULT keeps the wider tolerance; the monitor still trips above 20 A.

Start-up rule (to be confirmed): until a monitor has had its first valid comparison, invalid samples keep it Healthy instead of latching a fault, so a micro that boots before the Sitara does not fault in 50 ms. The lamp stays on and *ready* stays false meanwhile (spec §6.2).

### I2C sensor failures

The monitor side is built and tested; the driver side is design (no HAL ships).

* What the monitor does (built, SIL_032): a sample with sensor status not OK is never compared. If no acquisition has succeeded for > 5 ms, every comparison is invalid; invalid for 50 ms latches Fault and the lamp. So a sensor outage becomes a latched fault in ≈ 55-65 ms (5 ms freshness + 50 ms + the 10 ms task), even while the ring still holds older valid samples.
* That sets the driver's recovery budget: anything that restores the bus must deliver a good sample within ≈ 50 ms of the first failed read, or the fault latches (which is the safe outcome).
* NACK or arbitration loss: mark that sample not OK and try again in the next 1 ms slot. No retry loop inside the slot, so the 1 ms schedule and the watchdog rule hold.
* Clock stretching: bounded to 1 ms with the G474 I2C peripheral's SMBus timeout (`TIMEOUTR`); expiry counts as a failed read.
* Bus stuck (a target holding SDA low): switch SCL to GPIO, clock up to 9 pulses until SDA releases, send STOP, reset and re-initialise the peripheral. At most 3 attempts per outage, then stop trying and let the fault latch.
* NACK, timeout and bus-clear counts are kept as diagnostics, so EMC problems on the bench show up as numbers before they show up as faults.

[Checked by](requirement_matrix.md): REQ-DIV-001, 002, 003, 004, 005, 006, 007, 008 · REQ-AGE-002, 003 · REQ-CAN-007 · REQ-SM-013

## 2. Software practices and methods

The rules that matter for this monitor:

* Invalid or missing data is never counted as agreement. Stale frames, bad ages and a sensor not read for > 5 ms all count towards the 50 ms invalid-data fault.
* Tolerances are constants plus a term on the smaller magnitude; nothing is derived from live data.
* The lamp is on from boot until the first valid agreeing comparison, and on whenever the Sitara link is lost.
* Logic takes time and I/O from the caller, so the same code runs in SIL with simulated time, including across the 2³² ms counter wrap.
* The watchdog is refreshed only when every task finished inside its period (spec §6.4).

Language rules (static allocation, no exceptions or RTTI, `-Wconversion -Werror` and the rest) are set once in [`CMakeLists.txt`](../CMakeLists.txt) and [`.clang-tidy`](../.clang-tidy).

## 3. Physical concerns and how to audit them

Items marked *proposed* are changes to the supplied design.

| Concern | Audit | Mitigation |
|---|---|---|
| The lamp only indicates; the micro has no independent stop path | FMEA, design review | *Proposed:* a Safe-Torque-Off / enable line from the micro if the drive has one (Q-6) |
| P2 (stopping process data) runs on the Sitara, so a hung Sitara that keeps sending process data cannot be stopped | FMEA; HIL: "Sitara hangs while still sending process data" | STO line (above); until then this gap is a documented risk (spec §7.2) |
| Wider micro tolerance (12 A / cap 20 A) while the Sitara reports FAULT | review; SIL_029, SIL_031 | constants only; still trips above 20 A |
| Both processors drive one lamp | schematic review | driver with OR logic; define the unpowered state (Q-9) |
| I2C next to high-current wiring (noise, NACKs) | scope with the motor running; EMC test; count NACKs | shielding and routing; *conditional* recommendation of isolated SPI (Q-5) |
| Timing skew between reported and measured values | measure end-to-end latency on HIL; check the age contract | sample alignment + a fixed allowance (§3 rule 7); A7/A10 measured |
| Different physical quantities (drive dq current vs measured phase RMS) | review drive documentation | one explicit conversion function; open question Q-1 |
| I2C sensor as an averaged value (a 1 kHz read cannot follow the phase waveform) | check the sensor datasheet's averaging | require an averaged/RMS output (A6) |
| Drive's disable behaviour unknown (status word, decay time) | HIL: disable timing, current decay | F14 supervision; A15/A16 measured (Q-10) |
| Linux scheduling jitter on the Sitara (the 1 ms loop is not hard real-time) | `cyclictest` under load; GPIO toggle on a scope; WCET and period-overrun counters on target | PREEMPT_RT, isolated core, SCHED_FIFO; period overruns counted and bounded on HIL (see Q1) |
| Sensor drift or offset over temperature and age | zero-current offset check at start-up and in service; compare against the drive's own feedback on HIL | offset calibration at start-up; a persistent offset shows as a divergence fault; scheduled recalibration |

The SIL plant encodes the same assumptions as the code, so a wrong assumption passes SIL. Each model and its HIL check: [Validation, simulation models](Q4_validation_plan.md#simulation-models-and-how-hil-checks-them).

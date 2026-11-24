# State machine and software architecture

> Brief, question 1: a state machine that takes torque *or* speed commands from the Target Handler, passes them to the control algorithm, checks its faults and forwards its messages to the micro over CAN; review the supplied header; write Sitara and micro code; choose a micro.

Symbols (S4, F5, A10, Q-2, …) are explained in the [glossary](glossary.md).

## 1. What was built

| Part | Where | Role |
|---|---|---|
| Sitara state machine | `sitara/core/StateMachine`, `FaultManager` | Takes Target Handler commands, passes either a torque or a speed command to the control algorithm, checks the algorithm's fault bits, applies the fault-response table. |
| Sitara application cycle | `sitara/core/SitaraApp`, `CommsRouter` | One 1 ms cycle: receive, align and run the CMM, state machine, algorithm, transmit. |
| Current Mismatch Monitor | `common/CurrentMismatchMonitor` | The supplied class, Sitara side (public interface unchanged, see [`header_review.md`](header_review.md)). |
| Micro monitor | `micro/core/MicroApp`, `DivergenceMonitor`, `SampleRing` | Independent check of drive-reported vs micro-measured current and speed; drives the lamp. |
| CAN protocol | `common/protocol`, `rx_channel`, `age`, `tx_queue` | Frames, integrity, receiver rules, age contract ([CAN protocol](Q2_can_protocol.md)). |
| Simulation | `sim/`, `tests/sil/` | In-memory CAN bus, fake algorithm, motor model, 38 SIL scenarios. |

## 2. Architecture

```
 Target Handler (100 ms)                     Sitara (Linux, 4 x 400 MHz)
        │ TargetCommand (6 B)    ┌──────────────────────────────────────────────┐
        └──────────────────────► │ StateMachine ──AlgoCommand (6 B)──► Control  │ ◄── EtherCAT ──► Drive
                                 │   ▲  │ faults, S4/S5/S6          Algorithm   │
                                 │   │  └─► FaultManager (F1-F14)               │
                                 │ CurrentMismatchMonitor (S4 aligned vs S5)    │
                                 │ CommsRouter / SitaraApp  (CAN task)          │
                                 └───────────────┬──────────────────────────────┘
                                                 │ CAN 500 kbit/s
                                 ┌───────────────┴──────────────────────────────┐
   I2C current ──────────────────► MicroApp: SampleRing, DivergenceMonitor x2    │──► Fault lamp (OR logic)
   speed measurement ────────────► 0x030 status / 0x130 actuals / 0x011 e-stop   │
                                 └──────────────────────────────────────────────┘
```

* Portable core, thin platform layer. All logic is plain C++17 with no heap, exceptions or RTTI (`-fno-exceptions -fno-rtti`). The caller supplies time and I/O; the same code runs on the host in the SIL tests and on target. Platform glue (SocketCAN runner, FDCAN, HAL, startup) is not part of this submission.
* Dependency direction: `common` ← `micro/core`, `sitara/core` ← `sim` ← tests. The micro never depends on Sitara code; they share only the protocol.
* No wall-clock anywhere (`uint32_t` ms supplied by the caller, wrap-safe by unsigned subtraction).

[Checked by](requirement_matrix.md): REQ-CMM-012

## 3. Control path (what the brief asks for)

1. Target Handler → state machine every 100 ms: `TargetCommand{mode, seq, current_cA, speed_rpm}`. Invalid commands (unknown mode, out of range) are rejected and counted, the last valid command is kept, and the timeout is *not* refreshed (F9). 300 ms without a valid command raises F4.
2. State machine → algorithm: `AlgoCommand{mode, flags, current_cA, speed_rpm}`, a torque (current) *or* a speed command, rate-limited (500 A/s, 5000 rpm/s; A8, A9) and clamped. The mode is chosen only in STANDBY; a Torque↔Speed request while running is rejected and counted, not acted on. All API structs are ≤ 6 bytes, `static_assert`-checked (the brief's "< 8 bytes").
3. Algorithm → state machine: actual current/speed + commutator state + flags, and the three fault bits (heartbeat, current-measurement, speed-measurement), checked every cycle (F1-F3).
4. Forward to the micro over CAN: the drive's actuals (`0x110`), the commanded target (`0x100`), fault/state (`0x020`), heartbeat (`0x200`). The micro reports back status (`0x030`), its own measurements (`0x130`), heartbeat and emergency (`0x011`).

### States

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> STANDBY: drive OP + micro monitor ready
    INIT --> FAULT: not ready in 2 s
    STANDBY --> RUNNING: valid Torque/Speed cmd + monitor ready
    RUNNING --> STOPPING: Off
    STOPPING --> STANDBY: stop complete
    RUNNING --> FAULT: F1-F14 (ramp / disable)
    STOPPING --> FAULT: F13 etc.
    FAULT --> STANDBY: faults clear >= 500 ms + reset
    FAULT --> SAFE_STOP: 3 faults in 10 s, F8, F14
    RUNNING --> SAFE_STOP: F8, F14
    SAFE_STOP --> [*]: restart only
```

`INIT → STANDBY → RUNNING ⇄ STOPPING → STANDBY`, with `FAULT` (recoverable) and `SAFE_STOP` (latched, restart only). INIT/STANDBY→RUNNING need the micro to report *monitor ready* (a valid, agreeing comparison and fresh sensors), so the system can never run without its independent monitor. Three FAULT entries in 10 s escalate to SAFE_STOP.

### Fault response (spec §7.2)

Each of F1-F14 has a response, a time bound and a recovery rule. The protective response starts on detection and never waits for an acknowledgement. Severity order: SAFE_STOP > immediate disable > controlled ramp. A controlled ramp uses a *fault-stop override* so that, even in speed mode, the current is ramped to zero at R_F = 3000 A/s (≤ 100 ms from full scale) and the speed loop cannot fight it (assumption A17 / Q-11). A disable that the drive does not confirm within 10 ms raises F14: process data is stopped so the drive's own watchdog acts, then SAFE_STOP.

### Extra functionality beyond the minimum

CMM with acknowledge/reset/shutdown latch; micro divergence monitor with sample alignment; unexpected-current envelope (F11); normal-stop state with a stop deadline (F13); disable-confirmation supervision (F14); escalation to SAFE_STOP; idempotent reset handshake; link supervision (heartbeats, receive timeouts, drop-rate and bus-off limits).

[Checked by](requirement_matrix.md): REQ-SM-002, 003, 004, 005, 006, 007, 012, 013, 014 · REQ-API-001

## 4. Choice of micro and its budget

STM32G474 (Cortex-M4F) at 120 MHz, as the brief budgets. Chosen for FDCAN with a hardware TX-queue mode (priority by ID and per-buffer cancel, which the transport-delay contract needs), I2C and timers for the sensors, and an independent watchdog. If a safety integrity level is required (Q-7), the upgrade is a lockstep safety MCU; the portable core moves unchanged.

| Resource (Cortex-M4F, `-Os`) | Used | G474 has |
|---|---|---|
| Code: protocol, CRC, receiver rules, ring, monitors, app | ≈ 4.3 kB | 512 kB flash |
| RAM: whole `MicroApp` object (2 monitors, one 32-sample current + speed ring of 520 B, 32-frame RX queue) | ≈ 1.7 kB | 128 kB |
| CPU: 1 ms sensor read, 10 ms decode of ≈ 4 frames + 2 comparisons | estimated < 1 % (to be measured with the DWT cycle counter) | 120 MHz |

Sizes are from `arm-none-eabi-size` and `sizeof` on the target build; drivers and startup code are not included.

## 5. Worst-case fault-to-safe timing

Derived from the design constants (spec §1, §7.2); each step is the bound in the code. "Request" means the zero reference / disable has been sent; "off" adds the drive's confirmation (≤ 10 ms, A16) and current decay (≤ 20 ms, A15).

| Fault | Detection | Response issued | Output off | HIL measurement |
|---|---|---|---|---|
| Algorithm fault bit (F1, F2) | same 1 ms cycle | immediate disable, + 1 cycle | ≈ 32 ms | debug-build fault hook → drive status word; cycle GPIO on Saleae |
| Drive not following its reference (F5, CMM) | 2-cycle alignment + 100 ms debounce | immediate disable, + 1 cycle | ≈ 133 ms | drive-model feedback offset → disable in drive-model log |
| Reported ≠ measured on the micro (F6) | ≤ 23 ms until the first divergent comparison (10 ms TX period + 1 ms A7 + 2 ms wire + 10 ms task), then 100 ms; lamp on at ≈ 123 ms | `0x011` → Sitara, immediate disable at ≈ 127 ms | ≈ 157 ms | sensor-emulator scale step → lamp GPIO and disable on Saleae |
| Micro status lost (F7) | 50 ms RX timeout | controlled ramp, ≤ 100 ms | ≈ 180 ms | hold micro in reset → drive current trace |
| Target Handler silent (F4) | 300 ms (3 missed 100 ms commands) | controlled ramp, ≤ 100 ms | ≈ 430 ms | runner stops commands → drive current trace |
| Drive ignores a disable (F14) | 10 ms after the request | stop EtherCAT process data (P2), SAFE_STOP | drive watchdog timeout (unknown, Q-6) | drive model ignores disable → EtherCAT capture |
| Sitara hangs while still sending process data | micro: `0x110` stale 50 ms + 50 ms invalid → lamp at ≈ 100 ms | none: no independent stop path | not stopped (STO proposed, Q-6) | `SIGSTOP` the state-machine thread → lamp GPIO, motor current |

```mermaid
gantt
    title Micro-detected divergence (F6), worst case
    dateFormat x
    axisFormat %L ms
    section Micro
    data reaches the comparison      :a1, 0, 23ms
    abnormal held 100 ms             :a2, after a1, 100ms
    lamp on                          :milestone, after a2, 0ms
    section Sitara
    0x011 received, disable issued   :b1, after a2, 4ms
    drive confirms disable           :b2, after b1, 10ms
    current decays below 2 A         :b3, after b2, 20ms
```

The last row is the main residual risk: the lamp only indicates. See [Monitor §3](Q3_monitor_and_physical.md#3-physical-concerns-and-how-to-audit-them).

## 6. Design decisions

| Decision | Chosen | Rejected | Why |
|---|---|---|---|
| Where the supplied CMM runs | Sitara | micro | The CMM needs the algorithm's current reference every 1 ms. Sending it to the micro adds 1,000 frames/s (≈ 26 % bus load) and still trusts Sitara data. The micro keeps its own, sensor-based check instead. |
| Time alignment across nodes | sample age on each frame, local monotonic clocks | clock synchronisation | No sync protocol and no shared-time failure mode. Cost: the transport-delay contract (late frames dropped). |
| End-to-end integrity | CRC-8 SAE J1850 over ID + payload + 8-bit counter | CRC-16, or none | CAN's CRC-15 already covers the wire; the E2E check targets software faults (wrong ID, stale buffer, RAM corruption). Same pattern as AUTOSAR E2E Profile 1. CRC-16 would cost a payload byte for no new fault class. |
| Physical layer | classic CAN 2.0A, 500 kbit/s | CAN FD | 6-byte payloads fit; load is ≈ 14 %. The G474 FDCAN can move to FD later without code changes above the driver. |
| Micro monitor period | 10 ms | 1 ms | Reported data arrives every 10 ms and the fault bound is 100 ms; a 1 ms compare would only re-check the same frame. Sensors are still sampled at 1 kHz into the ring. |
| Fault response per fault | controlled ramp when the control path is healthy (F3 torque mode, F4, F7, F10, F12); immediate disable when feedback or control is suspect (F1, F2, F5, F6, F11, F13) | one response for all | A ramp avoids an uncontrolled current step when it is safe to keep control; a disable is the only safe choice when the loop cannot be trusted. |
| Lamp ownership | OR-logic driver, either processor can switch it on | one owner | Neither processor can switch off a lamp the other holds on. |
| Sitara cross-thread data | triple buffer (latest value), bounded SPSC ring (events) | mutex | Bounded read time and no priority inversion for the RT control thread. Design only; no threaded runner ships. |

## 7. Real-time design on the Sitara (design, not shipped)

* Control cycle 1 ms (A1) on a pinned core under PREEMPT_RT; WCET and jitter must be measured (`cyclictest`, instrumented WCET; Q-2). F10 (three consecutive overruns) has a controlled ramp and is unit-tested at the state-machine level.
* CAN task separate from the control thread. Latest-value data crosses threads through a triple buffer, events through a bounded SPSC ring (spec §8.2). If that threaded runner is delivered, ThreadSanitizer becomes required; it is not part of this submission, so G8 reports "not applicable".
* An R5F/PRU core is an option only if jitter measurements demand it.

## 8. Open questions that change this design

Q-2 (real control period, WCET, CAN latencies), Q-3 (drive feedback latency / current-loop response), Q-6 (STO input and process-data watchdog), Q-7 (required safety integrity level), Q-8 (exact Sitara part and kernel), Q-10 (status word and disable timing), Q-11 (can the algorithm take a torque-mode, speed-controller-free reference every cycle?). Full list: spec §11.

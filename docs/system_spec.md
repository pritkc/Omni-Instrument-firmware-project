# System Specification: Motor Control State Machine, CAN Link and Monitors

For: reference. The four answer documents (state machine, CAN protocol, monitor, validation) answer the brief; this file holds the exact rules they cite, and the tests check against its requirement IDs.

| To check | Read |
|---|---|
| a number the brief does not give | §1 assumptions A1-A17 |
| what a signal means (S4, R1, M1) | §2 |
| how sample age keeps comparisons aligned | §3 |
| a CAN frame, receiver rule or the reset handshake | §4 |
| the supplied CMM's behaviour | §5 |
| the micro monitor | §6 |
| states, fault table F1-F14, stop paths P1-P3 | §7 |
| API structs, threading design | §8 |
| requirement IDs | §9 |
| open questions for the company | §11 |

This document defines the behaviour that the Sitara and micro-controller firmware implement and that the tests check.

Numbers the brief does not give are design values, to be confirmed against the real drive, sensors and plant. The hardware-dependent ones are assumptions A1-A17 (§1); the tuning constants (timeouts, tolerances, counts) are stated where they are used, and each is one named constant in code. Open questions are in §11.

## 1. Scope and assumptions

| ID | Assumption | Value | Basis / how it gets confirmed |
|---|---|---|---|
| A1 | Control-algorithm period | 1 ms | The brief gives a *typical execution time* of 100 µs, not a period. 1 ms ≈ 10 % load on one core. WCET must be measured on target. |
| A2 | EtherCAT cycle, synchronised with A1 | 1 ms | Typical for this class of drive. |
| A3 | CAN physical layer | Classic CAN 2.0A, 11-bit IDs, 500 kbit/s, 120 Ω termination at each end | Bus load ≈ 14 % (§4.6). |
| A4 | Current range | ±300 A; wire resolution 0.01 A | Must be confirmed against the motor and drive rating. |
| A5 | Speed range | ±30,000 rpm; wire resolution 1 rpm | Must be confirmed against the motor. |
| A6 | Micro sensors | Current: RMS phase current from an I2C sensor, 1 ms averaging window, read at 1 kHz. Speed: signed rpm from pulse timing, 1 ms window, 1 kHz | An I2C sensor read at 1 kHz cannot follow the phase waveform, so the sensor must provide an averaged/RMS value. |
| A7 | Drive feedback latency | ≤ 1 EtherCAT cycle from drive sample to Sitara receipt | From the drive documentation; measured on HIL. |
| A8 | Maximum current slew | 500 A/s | The lower of: the state machine's torque-mode command rate limit, the algorithm's configured current slew limit (speed mode), and the physical limit V_bus / L. |
| A9 | Maximum speed slew | 5,000 rpm/s | The state machine's speed-ramp limit and the mechanical limit. |
| A10 | CAN transmit-path delay (after the age is stamped until the frame is on the wire) | ≤ 2 ms | Bounded by the TX scheduling in §4.5. |
| A11 | Lamp hardware | A lamp driver with OR logic. Either processor can switch the lamp on; neither can switch it off while the other holds it on. | The diagram shows both processors connected to the lamp. Driving it directly from two push-pull outputs would make them fight. |
| A12 | Independent stop path | Not present in the supplied design. A Safe Torque Off / enable input from the micro to the drive is a *proposed hardware change*, and only applies if the drive has a supported input for it. | The commutator interface is fixed. |
| A13 | Drive process-data watchdog | The drive disables its output when EtherCAT process data stops. It does not check that a requested action happened while process data keeps flowing. | Standard EtherCAT SyncManager-watchdog behaviour, but it must be confirmed for this drive, including its timeout (Q-6). |
| A14 | Fault-ramp rate R_F | 3,000 A/s. Every controlled fault ramp (§7.2) uses this rate, so a ramp from full scale (300 A) completes in 100 ms. It is separate from the normal command slew A8. | Must be within the physical limit V_bus / L (Q-4). |
| A15 | Current decay after a drive disable | Current falls below 2 A within 20 ms of the drive confirming that its output is disabled | Depends on the motor and the drive's disable behaviour; measured on HIL (Q-10). |
| A16 | Disable-confirmation time | The drive's status word reports "output disabled" within 10 ms of a disable request | From the drive documentation; measured on HIL (Q-10). |
| A17 | Fault-stop authority | The algorithm accepts a TORQUE-mode command with the `FAULT_STOP` flag in any cycle, from any mode, and while it is active its speed controller has no authority over the current reference | The algorithm is existing code; must be confirmed with its owners (Q-11). Otherwise controlled ramps fall back to immediate disable (§7.2). |

Clocks: each processor uses a monotonic millisecond counter (`uint32_t`). Elapsed time is always `now − start` in unsigned arithmetic, which stays correct when the counter wraps after 2³² ms (≈ 49.7 days). The two clocks are not synchronised. Timing across the link uses sample *ages* (§3), not absolute timestamps.

## 2. Signal contracts

Each signal has a defined physical meaning, unit, sign, source, filtering, sample time and validity rule. Signals that look similar are not assumed to be equivalent.

### 2.1 Sitara signals

| ID | Signal | Meaning | Unit / sign | Source and timing | Validity |
|---|---|---|---|---|---|
| S1 | Target mode | Off / Torque / Speed | enum | Target Handler, every 100 ms; held between updates | must be a known enum value |
| S2 | Target current | Commanded torque-producing current (q-axis) | A, + = forward torque | Target Handler, Torque mode only (0 in other modes) | finite, \|x\| ≤ A4 |
| S3 | Target speed | Commanded speed | rpm, + = forward | Target Handler, Speed mode only | finite, \|x\| ≤ A5 |
| S4 | Algorithm current reference | The q-axis current reference the algorithm sends to the drive this cycle | A, same sign as S2 | Algorithm output, every A1 cycle | finite, \|x\| ≤ A4 |
| S5 | Drive-reported current | The drive's measured q-axis current feedback | A, same sign as S2 | EtherCAT input; sampled by the drive ≤ A7 before receipt | finite, \|x\| ≤ A4, drive status OK |
| S6 | Drive-reported speed | The drive's measured speed | rpm, same sign as S3 | EtherCAT input | finite, \|x\| ≤ A5 |
| S7 | Algorithm fault bits | bit0 heartbeat fault, bit1 current-measurement fault, bit2 speed-measurement fault | bit field | Algorithm output, every cycle | undefined bits must be 0 |

Alignment rule for S4 vs S5: the reference sent in cycle *k* shows up in the drive's feedback some cycles later (EtherCAT round trip plus the drive's current-loop response). The Sitara passes `control_algorithm_current_amps = S4(k − D)` together with `motor_reported_current_amps = S5(k)`, where D = 2 cycles. The caller does this alignment.

This is an assumed reference-to-feedback response model: a pure delay of D cycles with the current loop settled inside it. It is what the simulation's plant model implements, so the SIL tests show that the code applies the model correctly. They do not show that a reference delayed by D cycles is the same quantity, at the same instant, as the drive's feedback. The real drive adapter must validate the model on HIL (Q-3); if the loop response is slower than D, the 2.0 A threshold will see the difference as a mismatch. In code, D lives in one named constant used only by the alignment step.

### 2.2 Micro signals

| ID | Signal | Meaning | Unit / sign | Source and timing | Validity |
|---|---|---|---|---|---|
| M1 | Measured current | RMS phase current | A, unsigned | Micro I2C sensor (A6). Timestamp = midpoint of the averaging window, on the micro clock | sensor status OK, last successful acquisition ≤ 5 ms ago (checked separately from sample history, §6.1), ≤ A4 |
| M2 | Measured speed | Shaft speed | rpm, signed | Micro speed input (A6) | as for M1 |
| R1 | Reported current | Drive feedback converted by the Sitara into the same quantity as M1 (RMS phase current) | A, unsigned | Sent by the Sitara in `0x110`, with its age | §3 age rules |
| R2 | Reported speed | Same as S6 | rpm, signed | `0x110` | §3 age rules |

The conversion from dq current to RMS phase current depends on the drive's dq scaling convention. That is an open question (§11, Q-1).

Simulation assumption for R1 (not a general conversion): the implementation does not derive a general q-axis-to-RMS conversion from a single scalar. In the simulation only, it assumes:

1. no field weakening, so i_d = 0;
2. the amplitude-invariant Park transform, so a phase-current peak equals |i_q|;
3. steady state within the micro's 1 ms averaging window.

Under these assumptions, `R1 = |S5| / √2`. This is the only conversion in the code. It sits in one named function (`phaseRmsFromQAxis()`), which documents these three assumptions and has its own tests. The simulated plant uses the same assumptions, so the SIL tests cannot detect a wrong conversion. A real adapter needs, at minimum, i_d as well as i_q and the drive's scaling convention (Q-1); with field weakening, `R1 = √(i_d² + i_q²) / √2` under the same transform.

## 3. Sample-age contract

1. What age means: the time between when a value was *sampled* and when it is *used*.
2. Encoding on CAN: one `uint8` byte, in 1 ms units. 0–250 = age in ms when the frame was handed to the transmit queue. 251–254 = reserved, treated as invalid. 255 = unknown, treated as invalid.
3. Who stamps it: the sender stamps the age when it queues the frame. For `0x110`, the Sitara's stamp is the time since EtherCAT receipt plus the A7 allowance.
4. Receiver side: the receiver records its own clock time when the frame arrives, in the RX interrupt. When the value is used:

   `effective_age = stamped_age + A10 + (now − rx_time)`.
   - A10 covers the transmit path, which the sender cannot measure.
   - `now − rx_time` is measured exactly.
   - This formula cannot detect extra delay before reception. Time a frame spends in a transmit queue after it was stamped is invisible to the receiver: a frame stamped 1 ms that waits 30 ms and is used on arrival computes as `1 + 2 + 0 = 3 ms`. Freshness therefore depends on the transport-delay contract (rule 8), not on this formula.
5. Maximum age: `effective_age > 20 ms` → invalid data. Invalid data is never compared and never earns "healthy" credit. It counts towards the invalid-data timeout (§6.2). It never widens a tolerance.
6. Sample alignment (micro): the micro keeps a 32-entry ring buffer of its own M1/M2 samples (1 kHz, so 32 ms of history). It compares R1/R2 with its own sample taken `effective_age` ago, not with its latest sample.
7. Residual timing uncertainty: `effective_age` uses upper bounds (A7, A10), so the true age lies within `[effective_age − U, effective_age]`. After alignment, the remaining uncertainty is drive sampling (≤ 1 ms, A7) + transmit path (≤ 2 ms, A10) + micro sample spacing (1 ms), so U = 4 ms. That gives a fixed tolerance allowance of `A8 × U = 2.0 A` and `A9 × U = 20 rpm`. These allowances are constants. They are not calculated from live measurements, so a faulty sensor cannot widen its own tolerance.
8. Transport-delay contract. Every frame that carries an age (`0x110`, `0x130`) must finish transmission within A10 (2 ms) of being stamped, including time in software queues, driver and controller buffers, and any retransmissions. A frame that cannot meet this must be discarded by the transport, never delivered late. A missing frame is safe (the 50 ms RX timeout and drop limits handle it); a late frame with an understated age is not.
   - Micro (STM32G4 FDCAN), enforced: the 1 ms task requests cancellation (`TXBCR`) of any age-carrying TX buffer still pending 1 ms after stamping. A frame already on the wire at that point completes within ≈ 0.27 ms, so completion stays ≤ 2 ms; cancellation also stops further automatic retransmissions.
   - Sitara (Linux SocketCAN), not enforceable in the current design: once a frame leaves user space there is no per-frame deadline or cancellation. The runner reduces the window (age stamped immediately before `write()`, application queue drops anything older than the deadline, minimal `txqueuelen` on the interface), but delay inside the driver and controller is not bounded by the software. For `0x110`, the frame the micro's comparison depends on, A10 is therefore an explicit assumption until the real adapter enforces it (for example a CAN controller with TX timestamping and cancellation) or HIL measurement bounds it (Q-2).
   - Simulation: `InMemoryCanBus` implements the contract exactly. A frame whose delivery would complete later than A10 after its stamp is discarded and counted; it is never delivered late. The SIL tests therefore check the code's behaviour given the contract; they do not show that a real Linux transport meets it.

## 4. CAN protocol (Sitara ⇄ micro)

### 4.1 Frame format (every frame)

```
 byte:   0     1     2     3     4     5   |    6     |   7
       └──── payload, little-endian ────┘ | counter  | CRC-8
```

- DLC is always 8. A frame with any other length is rejected.
- Packing: every field is encoded explicitly in little-endian, byte by byte (shift and mask). Structs are never copied onto the wire.
- Counter: one per (ID, sender). +1 on every transmitted frame of that ID, wrapping 255 → 0. It restarts at 0 after a boot.
- CRC-8: SAE J1850 (poly 0x1D, init 0xFF, final XOR 0xFF). It is calculated over `[ID low byte, ID high byte, payload[0..5], counter]`. The ID is part of the CRC input but is not repeated in the payload, so a frame sent under the wrong ID fails the check.
- One sender per ID. No ID is ever transmitted by both nodes.

### 4.2 Message catalogue

| ID | Name | Sender → receiver | Rate | Payload bytes 0–5 | RX timeout |
|---|---|---|---|---|---|
| `0x010` | Emergency stop request | Sitara → micro | event, repeated every 10 ms while active | 0 reason, 1 SM state, 2–5 reserved | — |
| `0x011` | Emergency stop request | Micro → Sitara | event, repeated every 10 ms while active | 0 reason, 1 fault flags (as `0x030` byte 0), 2–5 reserved | — |
| `0x020` | Sitara fault status | Sitara → micro | 10 ms + immediately on change | 0 algorithm fault bits (S7), 1 SM state, 2 CMM state, 3–4 SM fault bits (u16, §7.2), 5 active fault-response code | 50 ms |
| `0x030` | Micro status | Micro → Sitara | 10 ms | 0 flags (bit0 lamp on, bit1 current divergence fault, bit2 speed divergence fault, bit3 reported data invalid, bit4 sensor invalid, bit5 Sitara link lost or degraded (§6.3), bit6 monitor ready (§6.5), bit7 reserved), 1 current monitor state, 2 speed monitor state, 3 last reset request ID, 4 last reset result (§4.4), 5 Sitara boot ID that the stored reset result belongs to (§4.4) | 50 ms |
| `0x100` | Commanded target | Sitara → micro | 10 ms | 0 mode, 1 flags, 2–3 target current i16 (0.01 A), 4–5 target speed i16 (rpm) | 50 ms |
| `0x110` | Drive-reported actuals | Sitara → micro | 10 ms | 0–1 R1 current u16 (0.01 A, RMS), 2–3 R2 speed i16 (rpm), 4 commutator state (bits 0–3) + drive flags (bits 4–7), 5 sample age (§3) | 50 ms |
| `0x130` | Micro-measured actuals | Micro → Sitara | 10 ms | 0–1 M1 u16 (0.01 A), 2–3 M2 i16 (rpm), 4 sensor status, 5 sample age | 50 ms |
| `0x200` | Heartbeat | Sitara → micro | 100 ms | 0–3 uptime ms u32, 4 boot ID, 5 SW version | 300 ms |
| `0x201` | Heartbeat | Micro → Sitara | 100 ms | same as `0x200` | 300 ms |
| `0x300` | Reset request | Sitara → micro | every 10 ms while outstanding | 0 request ID (1–255), 1 target mask (bit0 current monitor, bit1 speed monitor; bits 2–7 must be 0; this is a command parameter, checked by §4.4, not §4.3), 2 Sitara boot ID, 3–5 reserved | — |

Boot ID: a value that changes on every boot (e.g. an incrementing value kept in non-volatile or battery-backed storage). A change in the peer's boot ID means the peer restarted.

### 4.3 Receiver rules

Checks run in this order. A frame that fails any check is dropped and counted by reason.

1. Wrong DLC → drop.
2. CRC wrong → drop.
3. Counter check. Let `delta = (counter − last_counter) mod 256`:
   - Not synchronised (first frame, after an RX timeout, or after a peer restart) → accept, and synchronise to this counter.
   - `delta = 0` → duplicate → drop.
   - `1 ≤ delta ≤ 10` → accept. Count `delta − 1` frames as lost.
   - Otherwise → treat as old or out-of-order → drop. If 3 consecutive frames are dropped this way but count up consistently with each other, re-synchronise to them. This covers a peer restart that happens without an RX timeout.
4. Transport-level payload validation: enum values in range, reserved bytes and bits zero, numeric values within A4/A5 → otherwise drop. This step checks only that the frame is well formed. It does not judge command parameters: for `0x300` it checks request ID ≠ 0 and bytes 3–5 = 0, but it passes the target mask through unchanged, so a well-formed request with a bad mask reaches §4.4 and gets an observable `REJECTED_INVALID` instead of disappearing.
5. Only accepted frames refresh that ID's RX timeout. If no accepted frame arrives within the timeout → stale → the data is invalid (§6, §7).
6. Drop counters are reported for diagnostics. More than 20 drops per second on any ID → "link degraded" fault.

### 4.4 Reset handshake (idempotent, result observable)

1. To reset micro monitors, the Sitara chooses a new request ID and sends `0x300` (with its own boot ID in byte 2) every 10 ms until `0x030` shows that request ID and that boot ID with a final result. It stops after 500 ms and reports "reset failed".
2. Two kinds of bad request, two different outcomes:
   - Transport-invalid (wrong DLC, bad CRC, counter rejection, request ID 0, reserved bytes 3–5 non-zero): dropped by §4.3 and counted. No result is sent. The Sitara sees no answer and retries, then times out.
   - Well-formed but invalid parameters (target mask 0, or any of mask bits 2–7 set): REJECTED_INVALID, stored and reported like any other result.
3. The micro stores one record: `(boot ID, request ID, result)`. A request is new if its boot ID or its request ID differs from the stored record. The micro handles each new request exactly once:
   - APPLIED (1): every targeted monitor met its recovery condition (§6.2), and the micro reset it.
   - REJECTED_NOT_HEALTHY (2): at least one targeted monitor has not met its recovery condition. Nothing is reset (all or nothing).
   - REJECTED_INVALID (3): see rule 2.
4. A request whose boot ID and request ID both match the stored record is a duplicate. The micro sends back the stored result and does not evaluate the request again.
5. APPLIED means the reset has actually been carried out. It never means only that the request arrived.
6. Request-ID reuse: within one boot, the Sitara takes IDs from a counter 1 → 255 → 1 (never 0). Consecutive requests therefore always differ, which is all rule 3 needs, because only the last record is stored.
7. One peer-session rule (heartbeats and requests alike): the micro tracks the current Sitara session = the newest Sitara boot ID it has accepted from either `0x200` (byte 4) or `0x300` (byte 2).
   - A boot ID is newer if `(new − current) mod 256` is in 1–127. Only a newer boot ID starts a new session; an older or equal one never does. A frame from an older session is dropped and counted.
   - Starting a new session clears the stored record only if the record belongs to a different (older) session. A record whose boot ID equals the new session's boot ID is kept.
   - Therefore the order of `0x200` and `0x300` after a Sitara restart does not matter. `request B → heartbeat B → repeated request B`: the request starts session B and stores its result; the heartbeat sees session B already current and changes nothing; the repeat is a duplicate and gets the stored result without re-evaluation, even if the recovery conditions changed in between. A restarted Sitara that reuses request ID 1 differs by boot ID, so its first request is evaluated, never answered with a stale result.
   - On the Sitara side, a `0x030` result counts only if bytes 3 and 5 match the outstanding request ID and the Sitara's current boot ID.
8. Micro restart: a restarted micro starts with no stored record and no current session; the first Sitara boot ID it accepts (from `0x200` or `0x300`) becomes the current session, and the next request is treated as new. Its monitors start in Healthy, but the lamp stays on until the first valid comparison passes (§6.3).

### 4.5 Transmit priority and bounded latency

- Micro (STM32G4 FDCAN): the transmit buffers run in Tx-queue (priority) mode, so the lowest pending ID is always sent first. Emergency frames (`0x011`) are never stuck behind routine frames.
- Sitara (SocketCAN): emergency and status-change frames (`0x010`, `0x020` on change) go out through a separate socket with higher `SO_PRIORITY`, on a priority queueing discipline. Periodic frames carry latest-value data. If the routine transmit queue already holds 4 frames, the oldest periodic frame is dropped and replaced, so the queue cannot grow without limit.
- Latency bound (conditional). A10 (≤ 2 ms from stamping the age to the frame being on the wire) is a design target that holds only under these normal-operation conditions:
  1. no bus errors, so no retransmissions and no error frames;
  2. bus load as in §4.6 (≈ 14 %), with no other nodes on the bus;
  3. the sender's transmit task runs within 1 ms of stamping (Sitara: an RT thread under PREEMPT_RT; micro: the 1 ms scheduler, §6.4);
  4. the routine queue is bounded as above.

  Under those conditions, the wire part of the delay is: at most one frame already being transmitted (≈ 0.27 ms at 500 kbit/s), plus any higher-priority frames already queued on either node (at most the 5 periodic IDs, ≈ 1.3 ms), plus its own transmission. Software scheduling and the driver/controller queues are not bounded by this analysis. They must be measured on the target (Q-2, HIL).
- When the bound cannot be maintained: freshness depends on the transport-delay contract (§3 rule 8): frames that would be late are discarded, not delivered. The age formula does not detect late frames by itself. The resulting gaps are handled by the receiver's 50 ms timeout and the 20 drops/s limit (§4.3), which raise invalid data (micro, §6.2) or a link fault (Sitara, F7/F12). Nothing widens a tolerance to absorb lateness. Where the contract is not enforced (Sitara → `0x110` on Linux), this is a stated assumption, not a guarantee.
- Bus-off recovery is defined per platform and never assumed to be automatic:
  - Micro (STM32G4 FDCAN): on bus-off the peripheral sets `CCCR.INIT` and stops. The firmware detects it (`PSR.BO`), waits 50 ms, and clears `INIT`; the controller then waits the standard 128 × 11 recessive bits before rejoining.
  - Sitara (Linux SocketCAN): the kernel restarts a bus-off controller only if `restart-ms` is configured; the default (0) leaves it stopped. The deployment sets `restart-ms 100` on the interface, and the runner also watches the error frames (`CAN_ERR_BUSOFF`, `CAN_ERR_RESTARTED`) so it can count bus-offs itself.
  - Both: more than 3 bus-offs within 10 s → link fault (F12). Recovery from F12 still needs the link to be valid for ≥ 500 ms and a reset.
- RX software queue overflow → count it and raise "link degraded".

### 4.6 Bus load

There are 5 periodic frames per 10 ms (`0x020`, `0x030`, `0x100`, `0x110`, `0x130`) plus 2 per 100 ms, about 520 frames/s. At ≈ 130 bits per 8-byte frame (including stuffing), that is ≈ 68 kbit/s, or ≈ 14 % of 500 kbit/s. Event frames add very little load.

## 5. `CurrentMismatchMonitor` (Sitara)

### 5.1 Interface and compatibility

- The supplied header is kept unchanged at `brief/CurrentMismatchMonitor.hpp`. CI checks its SHA-256.
- The working header `common/include/CurrentMismatchMonitor.hpp` keeps the public interface identical: the same enums, input/output structs, `update()`, `getOutputs()`, constants and constructor. Code written against the supplied header therefore compiles unchanged against the working header (source compatibility).
- Only the private section changes (§5.4). That changes the object's size and layout, so callers must be rebuilt against the working header; binary compatibility is not provided. Each private change is listed in `docs/header_review.md`.

### 5.2 Input contract

| Input                               | Meaning (§2.1)                                                                                                                                                                                                                                                                                                                                                                                                                                                 |
| ----------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `target_current_amps`               | S2                                                                                                                                                                                                                                                                                                                                                                                                                                                             |
| `control_algorithm_current_amps`    | S4, delayed by D cycles (alignment rule)                                                                                                                                                                                                                                                                                                                                                                                                                       |
| `motor_reported_current_amps`       | S5                                                                                                                                                                                                                                                                                                                                                                                                                                                             |
| `target_handler_fault_acknowledged` | The Target Handler confirms it has received the active fault. Only a false → true transition while the monitor is in `WaitingForAcknowledgement` counts. An acknowledgement that was already true when that state was entered is a stale acknowledgement and is ignored until it goes false and then true again. Because the monitor holds only one fault at a time, this transition identifies the fault being acknowledged without a fault-ID input. |
| `reset_fault_request`               | A request to clear an acknowledged, recovered fault. Level-sensitive.                                                                                                                                                                                                                                                                                                                                                                                          |
| `time_ms`                           | Monotonic ms. The caller calls `update()` once per control cycle (A1). Timing resolution equals the call period.                                                                                                                                                                                                                                                                                                                                               |

### 5.3 Conditions evaluated on every update

- invalid = any of the three current inputs is non-finite, or its magnitude is > 300 A (A4).
- disagree = not invalid, and `|control_algorithm − motor_reported| > 2.0 A` (`CURRENT_MISMATCH_THRESHOLD_AMPS`).
- abnormal = invalid or disagree.
- Both conditions are evaluated in every mode and state. Nothing gates them. `nonzeroCurrentCommanded()` is implemented, but it is not used to suppress either condition, because suppressing them would hide faults in valid operating conditions (header review H11). Detecting *unexpected* current (current flowing where none is expected) depends on the operating mode, so it belongs to the state machine (§7.3), not to this monitor.
- healthy_for = how long `abnormal` has been continuously false. It is tracked in the fault states and resets to 0 on any abnormal update.

### 5.4 Private state (working header)

The original members are kept (`fault_state_`, `state_entry_time_ms_`, `mismatch_start_time_ms_`, `mismatch_timer_active_`, `outputs_`). These are added:

- `fault_acknowledged_`
- `ack_time_ms_`
- `previous_ack_input_`
- `healthy_timer_active_`
- `healthy_start_time_ms_`

Added constants:

- `RESOLVE_DEADLINE_MS = 500`
- `RECOVERY_HEALTHY_MS = 100`
- `CURRENT_RANGE_LIMIT_AMPS = 300`

Each member has one purpose; none is reused for another.

### 5.5 Transition table

Rules are evaluated in the order listed, and only the first matching rule fires per update. Safety-related exits always come before recovery.

| # | From | Condition | To | Notes |
|---|---|---|---|---|
| 1 | Normal | abnormal held continuously ≥ 100 ms (`MISMATCH_DEBOUNCE_TIME_MS`) | CurrentMismatchDetected | The debounce timer restarts whenever abnormal goes false. |
| 2 | CurrentMismatchDetected | always (next update) | FaultReported | |
| 3 | FaultReported | always (next update) | WaitingForAcknowledgement | On entry: `fault_acknowledged_ = false`, entry time recorded, and `previous_ack_input_` captured, so an acknowledgement that is already high counts as stale. |
| 4 | WaitingForAck | not acknowledged, and `now − entry ≥ 500 ms` (`FAULT_ACK_TIMEOUT_MS`) | ShutdownLatched | Missing acknowledgement. |
| 5 | WaitingForAck | acknowledged, `now − ack_time ≥ 500 ms` (`RESOLVE_DEADLINE_MS`), and `healthy_for < 100 ms` | ShutdownLatched | Not recovered in time, or relapsed after recovering. Once the deadline has passed, the fault must stay recovered until it is reset. |
| 6 | WaitingForAck | acknowledgement rising edge (false → true), and not yet acknowledged | (stay) | Sets `fault_acknowledged_ = true` and `ack_time_ms_ = now`. Evaluated after rules 4–5, so an acknowledgement arriving in the same update as expiry does not prevent shutdown. |
| 7 | WaitingForAck | acknowledged, `reset_fault_request`, and `healthy_for ≥ 100 ms` | Normal | Clears all fault variables and outputs. |
| 8 | WaitingForAck | `reset_fault_request` while not acknowledged or not yet healthy for 100 ms | (stay) | Rejected. The request is ignored and the state machine reports it as rejected. |
| 9 | ShutdownLatched | anything | (stay) | Only constructing a new object (a restart) leaves this state. |

`reset_fault_request` has no effect in Normal, CurrentMismatchDetected, FaultReported or ShutdownLatched.

Boundary cases (each one has a test):

- Healthy for exactly 100 ms at the resolve deadline → rule 5 does not fire. The fault counts as recovered.
- Abnormal for one update after recovering, after the deadline → rule 5 fires → ShutdownLatched.
- Acknowledgement rising edge in the same update where `now − entry` reaches 500 ms → rule 4 fires first → ShutdownLatched.
- An acknowledgement already high when Waiting is entered → stale; rule 4 applies at 500 ms unless the acknowledgement goes false and then true again in time.
- The time counter wraps (2³² ms) during the debounce, the acknowledgement wait or the resolve wait → elapsed times stay correct.

### 5.6 Outputs per state

| State | `fault_indicator_lamp_on` | `current_mismatch_fault_active` | `fault_message_request` | `shutdown_command` |
|---|---|---|---|---|
| Normal | false | false | false | None |
| CurrentMismatchDetected | true | true | false | None |
| FaultReported | true | true | true (this update only) | None |
| WaitingForAcknowledgement | true | true | false | None |
| ShutdownLatched | true | true | false | RequestShutdown |

The protective response does not wait for the acknowledgement. The state machine reads `current_mismatch_fault_active` on every cycle. It starts the fault response for F5 (§7.2) in the same cycle that the monitor enters CurrentMismatchDetected. The acknowledgement, reset and shutdown latch control *recovery* and *escalation* only.

## 6. `DivergenceMonitor` (micro)

This is a separate class with no dependency on the Sitara's acknowledgement. There are two instances: current (M1 vs R1) and speed (M2 vs R2).

### 6.1 Every 10 ms cycle

1. Get the latest accepted R sample and its `effective_age` (§3).
2. valid = all of these:
   - R not stale (`0x110` accepted within 50 ms), age valid and ≤ 20 ms;
   - the drive flags in `0x110` report drive status OK (S5 validity, §2.1). Values from a drive that reports a fault are not valid feedback, even if they happen to agree;
   - the aligned M sample exists in the ring with sensor status OK (history check: is there something to compare against?);
   - the sensor's last successful acquisition was ≤ 5 ms ago, on the micro clock (freshness check: is acquisition still running?). This is checked on its own. Valid history left in the ring after acquisition stops does not satisfy it;
   - both values within A4/A5.
3. If valid, take `M_aligned` = the micro's own sample from `effective_age` ago (from the ring buffer).
4. Tolerance:

   `tol = abs_tol + rel_tol × min(|R|, |M_aligned|) + slew_allowance`, capped at `tol_max`.
   - Using the smaller of the two magnitudes means a wrong value cannot widen its own tolerance.
   - Current: abs 2.0 A, rel 10 %, slew allowance 2.0 A (A8 × U), cap 10 A.
   - Speed: abs 50 rpm, rel 5 %, slew allowance 20 rpm (A9 × U), cap 500 rpm.
   - Fault-ramp context (current only): during a Sitara fault ramp the current can change at R_F (A14), faster than A8, so the A8-based allowance is too small and every fault ramp would also raise a false divergence. The micro is in fault-ramp context when an accepted `0x020` within the last 32 ms (the ring's depth) reported SM state FAULT or SAFE_STOP, or a `0x010` was accepted in that window. In that context the current slew allowance is `R_F × U = 12 A` and the cap is 20 A. Both are constants; neither depends on the measured values. The speed parameters do not change.
   - A drive disable (as opposed to a ramp) collapses the current within A15 (20 ms). A mismatch that short is absorbed by the 100 ms abnormal timer (§6.2) and needs no extra allowance.
5. diverge = valid and `|R − M_aligned| > tol`.

Residual risk of the fault-ramp context: a faulty Sitara that keeps reporting FAULT keeps the micro's current tolerance at the wider setting. The comparison still runs and still trips above 20 A; the lamp still comes on for any divergence above that. This is recorded in the Q3 risk table.

### 6.2 States

| From | Condition | To |
|---|---|---|
| Healthy | diverge, or not valid | Suspect (timer starts) |
| Suspect | valid and not diverging | Healthy |
| Suspect | invalid continuously ≥ 50 ms | Fault (reason: data invalid) |
| Suspect | abnormal (diverging or invalid) continuously ≥ 100 ms | Fault (reason: divergence) |
| Fault | — | stays latched. Only a reset request (§4.4) can clear it |
| Fault → Healthy | reset request and valid and not diverging continuously ≥ 500 ms | Healthy, result APPLIED |

Start-up rule: until a monitor has completed its first valid, agreeing comparison (after boot or after a reset), *invalid* samples keep it in Healthy instead of starting Suspect. Without this, a micro that boots before the Sitara starts sending `0x110` would latch a data-invalid Fault within 50 ms. The lamp stays on (§6.3) and monitor-ready stays false (§6.5), so the Sitara cannot enter RUNNING; a *divergent* valid sample still starts Suspect. To be confirmed with the company.

Two timers run in Suspect:

- an invalid timer, which only counts invalid samples (limit 50 ms);
- an abnormal timer, which counts any sample that is not "valid and agreeing" (limit 100 ms).

The 100 ms timer runs whether a sample is divergent or invalid. So alternating divergent and invalid samples still produce a Fault within 100 ms, and cannot keep the monitor in Suspect indefinitely.

On entering Fault: the lamp switches on in the same cycle. `0x030` flags are set. `0x011` is sent (repeated every 10 ms while any monitor is in Fault).

### 6.3 Lamp (micro output)

The lamp output is on if any of these is true:

- any monitor is in Fault;
- the Sitara link is lost (`0x200` stale for more than 300 ms);
- the link is degraded: more than 20 drops in a second on any received ID (§4.3 rule 6), or an RX queue overflow within the last second (§4.5). This holds even while valid frames keep arriving, and clears once a full second passes without it;
- the micro has not yet completed its first valid comparison after boot.

Otherwise the micro releases its lamp request. The lamp may still be on because the Sitara is driving it (A11).

### 6.4 Scheduling and watchdog

- A cooperative 1 ms scheduler runs on a 120 MHz clock:
  - 1 ms: sensor read, by DMA.
  - 10 ms: monitors, `0x030`/`0x130` transmit.
  - 100 ms: heartbeat.
- The CAN RX interrupt only timestamps each frame and puts it in a queue. Frames are decoded in the 10 ms task.
- The independent watchdog is refreshed only when every task has completed within its period.

### 6.5 Monitor readiness (`0x030` byte 0 bit6)

Protocol validity of `0x030` only shows that the micro is alive. It does not show that it is monitoring. The micro sets monitor ready only when all of these hold in the current 10 ms cycle:

1. both sensors' last successful acquisition is ≤ 5 ms ago (§6.1);
2. both monitors (current and speed) have completed at least one valid, agreeing comparison since boot or since their last reset;
3. both monitors are in Healthy (not Suspect, not Fault);
4. the link is not degraded (§6.3).

Link lost and link degraded are both reported in `0x030` bit5. Losing ready while RUNNING raises F7 on the Sitara after 150 ms (§7.1).

The Sitara sends `0x110` from INIT onward (drive disabled: R1 = 0, R2 = actual speed), so the micro can reach ready before the drive is enabled. The Sitara uses ready as an entry condition (INIT → STANDBY, STANDBY → RUNNING) and supervises its loss while running (§7.1).

## 7. Sitara state machine

### 7.1 States

| State | Output to the algorithm | Entry / exit |
|---|---|---|
| INIT | drive disabled | → STANDBY when the drive is in EtherCAT OP, a micro heartbeat has been seen, `0x030` is valid and reports monitor ready (§6.5). → FAULT if that takes longer than 2 s. |
| STANDBY | zero current reference, drive enabled. The shaft may still be turning (e.g. after a torque-mode stop); that is allowed. | → RUNNING on a valid command with mode ≠ Off and the micro currently reporting monitor ready (§6.5). While not ready, run commands are deferred (valid, refresh the Target Handler timeout, not acted on) and counted. The operating mode (Torque or Speed) is chosen only here. |
| RUNNING (TORQUE \| SPEED) | rate-limited, clamped command (A8/A9 limits) | → STOPPING on a valid Off command (accepted at any time, §7.1.1). A Torque ↔ Speed request is rejected (§7.1.1). → FAULT or SAFE_STOP according to §7.2. |
| STOPPING (TORQUE \| SPEED) | the normal stop in §7.1.1, in the mode that was running | → STANDBY when the stop completes. → F13 if it does not complete in time. → FAULT or SAFE_STOP according to §7.2. |
| FAULT | depends on the active fault response | → STANDBY only after every active fault has cleared, recovery conditions have held ≥ 500 ms, and a reset has been applied (including the micro handshake if a micro fault was involved). |
| SAFE_STOP | drive disabled | Latched. Only a restart leaves this state. |

Escalation: 3 entries into FAULT within 10 s → SAFE_STOP.

Monitor readiness lost while RUNNING or STOPPING: a short loss is normal (a monitor goes to Suspect on one bad sample) and the micro's own path raises F6 within 100 ms if it persists. If monitor ready is false for > 150 ms and no F6 has been raised → F7 (the independent monitor is not available).

#### 7.1.1 Normal stop and mode changes

| Situation | What the state machine does |
|---|---|
| Off received in RUNNING-TORQUE | Enter STOPPING. The current reference ramps from its present value to 0 at the normal rate A8 (≤ 600 ms from full scale). When the reference reaches 0 → STANDBY. There is no speed condition: in torque mode the shaft is not under speed control and may keep turning (inertia or load), and STANDBY's zero current reference is the same command. |
| Off received in RUNNING-SPEED | Enter STOPPING. The speed reference ramps to 0 at A9. When \|S6\| < 50 rpm → STANDBY. |
| Speed does not fall in STOPPING-SPEED | Stop deadline = \|speed reference at Off\| / A9 + 1,000 ms. If \|S6\| ≥ 50 rpm at the deadline, the speed loop is not tracking → F13 (immediate disable). |
| Torque ↔ Speed request in RUNNING | Rejected. The running mode and the last valid command are kept, and the rejection is counted for diagnostics. The request is an invalid command under F9, so if the Target Handler sends nothing else valid for 300 ms, F4 ramps the drive down. It does not start a stop on its own: the Target Handler must send Off, wait for STANDBY, then send the new mode. |
| Any non-Off command in STOPPING | Deferred: it is valid (it refreshes the Target Handler timeout) but ignored. The stop continues. The Target Handler sends the new command again once STANDBY is reported. |
| Off in STANDBY, INIT, FAULT or SAFE_STOP | Accepted; no change. |

Every stop transition and rejection is observable: the state is reported in `0x020` byte 1 and to the Target Handler, and the rejection counter is part of the diagnostics.

### 7.2 Fault-response table

Actuator paths:

- P1: a command through the algorithm → EtherCAT → drive (zero reference, or a disable request). P1 has two separately timed steps:
  - P1-request: the zero reference / disable request is issued within the response time in the table (usually 1 cycle);
  - P1-confirm: the drive's status word reports its output disabled within A16 (10 ms) of the request.

  "Response time" in the table always means P1-request. It does not mean the drive output is off; that is P1-confirm.
- P2: the Sitara deliberately stops cyclic process data (the EtherCAT master leaves OP for SAFE-OP), so the drive's process-data watchdog (A13) disables the output after its own timeout (Q-6). P2 is triggered only by F14 (P1-confirm missed). The watchdog cannot be relied on in any other way: while process data keeps flowing it stays satisfied, even if the drive ignores its disable request or does not follow its reference.
  - P2 is not independent. It is carried out by the same Sitara as P1. It covers a drive that does not act on, or does not receive, a disable request. It does not cover a Sitara that has failed (crashed, hung or misbehaving while still sending process data). For that case the only path in the current design is the micro's lamp (indication only); an independent stop path needs P3.
- P3: a hardware STO/enable line. This is a proposed hardware change (A12), not available in the current design.
- L: the lamp. It only indicates a fault; it does not protect anything.

Controlled ramp (in the table) = the fault-stop override below. Ramp deadline = |I_start| / R_F + 1 cycle, at most ≈ 100 ms from full scale. Immediate = zero reference and disable request in the same cycle. Every response that ends in a disable is supervised by F14.

Fault-stop override (algorithm-adapter operation). In speed mode the algorithm's speed controller produces the current reference itself, so the state machine cannot ramp current through a normal speed command. The adapter therefore provides one dedicated operation, used for every controlled ramp in any mode:

1. Priority: it overrides every normal torque/speed command and is exempt from the STANDBY-only mode rule (§7.1.1). Mode selection rules apply to Target Handler commands, not to fault responses.
2. Authority: the adapter sends `AlgoCommand` with mode = TORQUE and `flags` bit0 = `FAULT_STOP`. In this mode the speed controller has no authority over the current reference; the reference is exactly `current_cA`. This is assumption A17.
3. Start value: `I_start` = the last valid algorithm current reference S4 (clamped to A4). If S4 is invalid in that cycle, the override is not used (rule 5).
4. Ramp: the reference moves from `I_start` to 0 at R_F, then a disable is requested (supervised by F14).
5. Fallback: if A17 does not hold for the real algorithm, or S4 is invalid, the response is immediate disable instead. The adapter reports which one it used.

Once the override has started it stays active until the disable is confirmed; later normal commands do not end it.

| ID | Fault | Detection | Response | Max response time | Path | Recovery |
|---|---|---|---|---|---|---|
| F1 | Algorithm heartbeat fault (S7 bit0) | algorithm fault bit | Immediate zero reference + disable. No ramp, because the control path is suspect. | 1 cycle | P1 (+F14) | bit clear ≥ 500 ms + reset |
| F2 | Current-measurement fault (S7 bit1) | algorithm fault bit | Immediate zero reference + disable. No ramp, because current feedback is invalid. | 1 cycle | P1 (+F14) | as F1 |
| F3 | Speed-measurement fault (S7 bit2) | algorithm fault bit | Speed mode: immediate zero torque + disable. Torque mode: controlled ramp (current feedback is still valid). | 1 cycle / ramp ≤ 100 ms | P1 (+F14) | as F1 |
| F4 | Target Handler timeout | no valid command for 300 ms (3 × 100 ms) | Controlled ramp (control path is healthy) | ramp ≤ 100 ms | P1 (+F14) | valid commands for ≥ 300 ms + reset |
| F5 | Sitara current mismatch | CMM `current_mismatch_fault_active` | Immediate zero reference + disable (the drive is not following its reference) | 1 cycle | P1 (+F14) | CMM back in Normal (§5.5) |
| F6 | Micro divergence | `0x011` received, or `0x030` bit1/bit2 set | Immediate zero reference + disable | 1 cycle after RX | P1 (+F14) | micro reset APPLIED (§4.4) |
| F7 | Micro link lost | `0x030` or `0x201` stale | Controlled ramp. No restart without the independent monitor. | ramp ≤ 100 ms | P1 (+F14) | link valid ≥ 500 ms + reset |
| F8 | CMM shutdown latched | `shutdown_command = RequestShutdown` | → SAFE_STOP | 1 cycle | P1 (+F14, +P3 if fitted) | restart only |
| F9 | Invalid command | out of range / unknown mode / Torque ↔ Speed request while RUNNING (§7.1.1) | Reject it and keep the last valid command. If no valid command arrives for 300 ms → F4. | — | — | automatic |
| F10 | Control-cycle overrun | 3 consecutive cycles past their deadline | Controlled ramp | ramp ≤ 100 ms | P1 (+F14) | overrun-free ≥ 1 s + reset |
| F11 | Unexpected current | §7.3 | Immediate disable | 1 cycle | P1 (+F14) | condition clear ≥ 500 ms + reset |
| F12 | CAN link degraded / bus-off limit | §4.3–4.5 | treated as F7 | as F7 | P1 (+F14) | as F7 |
| F13 | Stop not achieved | STOPPING-SPEED deadline passed with \|S6\| ≥ 50 rpm (§7.1.1) | Immediate disable (the speed loop is not tracking) | 1 cycle | P1 (+F14) | reset |
| F14 | Disable not confirmed | a disable was requested and the drive status word does not report output disabled within A16 (10 ms) | P2: stop cyclic process data so the drive watchdog acts, then → SAFE_STOP | 1 cycle after A16 expires; output off after the drive watchdog timeout (Q-6) | P2 (+P3 if fitted) | restart only |

If more than one fault is active, the most severe response wins: SAFE_STOP > immediate disable > controlled ramp.

### 7.3 Unexpected-current rule (needs the operating mode)

- In INIT, STANDBY, FAULT and SAFE_STOP, the current must stay inside a permitted envelope that follows the commanded ramp-down:

  `allowed(t) = 2.0 A + max(0, I_entry − R_F × max(0, t − 100 ms))`

  where `t` is the time since entering the state and `I_entry` = S5 on entry. `|S5| > allowed(t)` continuously for ≥ 50 ms → F11.
  - The first 100 ms is settling time: the full entry current is allowed. After that, the envelope falls at R_F (A14), the same rate as the fault ramp, so the limit is always above a ramp that is running on time.
  - A full-scale fault ramp (300 A) finishes 100 ms after entry; the envelope reaches 2.0 A at 200 ms. A permitted ramp therefore never triggers F11, and a current that does not follow the ramp raises F11 no later than about 250 ms after entry.
  - An immediate disable collapses the current within A15 (20 ms), far inside the envelope.
  - In INIT and STANDBY, `I_entry` is normally 0, so this reduces to the flat rule: S5 > 2.0 A for ≥ 50 ms after 100 ms of settling.
- In RUNNING-TORQUE and STOPPING-TORQUE: the CMM (§5) already covers reference vs feedback.
- In RUNNING-SPEED and STOPPING-SPEED: current is legitimately non-zero, so this rule does not apply. Protection comes from the CMM, the micro monitor and (STOPPING) F13.

## 8. Internal API and concurrency

### 8.1 Internal API structs (Sitara)

The brief requires each API message to be < 8 bytes. Each struct is ≤ 6 bytes, enforced by `static_assert(sizeof(T) <= 6)`, and uses the wire scaling.

```cpp
struct TargetCommand { uint8_t mode; uint8_t seq;   int16_t current_cA; int16_t speed_rpm; }; // TH → SM
struct AlgoCommand   { uint8_t mode; uint8_t flags; int16_t current_cA; int16_t speed_rpm; }; // SM → algorithm; flags bit0 = FAULT_STOP (§7.2), bit1 = DISABLE
struct AlgoActuals   { int16_t current_cA; int16_t speed_rpm; uint8_t commutator_state; uint8_t flags; };
struct AlgoFaults    { uint8_t bits; uint8_t reserved; };
```

These structs are never serialised to CAN directly. The encoder packs each field explicitly (§4.1).

### 8.2 Inter-thread transfer

This section applies only if a threaded Linux runner is delivered. It is not part of this submission.

| Channel kind | Used for | Contract | Implementation |
|---|---|---|---|
| Latest-value | Target command, actuals, micro status | Single writer, single reader. A read returns a coherent snapshot (all fields from the same write) in bounded time (fixed number of steps, no retry loop). Each snapshot carries a write timestamp, and the reader rejects any snapshot older than the channel's freshness limit. | Triple buffer with atomic index exchange (release on publish, acquire on read). |
| Event | Emergency, reset results, fault changes | Single producer, single consumer, capacity 16, never overwrites. If full, the new event is dropped, an overflow counter increments, and a link-degraded fault (F12) is raised. | Bounded ring with atomic head/tail (acquire/release). |

Validation: when threaded code is delivered, ThreadSanitizer stress tests and snapshot-coherence tests become required, not optional.

## 9. Requirements

Every requirement has at least one test that checks the observable outcome, not just that the code ran.

| ID | Requirement |
|---|---|
| REQ-CAN-001 | Every CAN ID has exactly one sender (§4.2). |
| REQ-CAN-002 | All fields are packed explicitly in little-endian (§4.1). |
| REQ-CAN-003 | The CRC-8 covers ID + payload + counter. A frame with the right payload but the wrong ID is rejected. |
| REQ-CAN-004 | Receiver checks follow §4.3, in the stated order. |
| REQ-CAN-005 | Only accepted frames refresh the timeout. A stale stream raises invalid data. |
| REQ-CAN-006 | Counter resync after a timeout, a peer restart, or 3 consistent frames. |
| REQ-CAN-007 | The reset handshake is idempotent; APPLIED only when actually applied; all or nothing (§4.4). |
| REQ-CAN-008 | Emergency frames have their own priority transmit path; the routine queue is bounded (§4.5). |
| REQ-CAN-009 | A transport-invalid reset request is dropped with no result; a well-formed request with an invalid target mask is answered `REJECTED_INVALID` (§4.3 rule 4, §4.4 rule 2). |
| REQ-CAN-010 | Reset requests carry the Sitara boot ID. A request is new if its boot ID or request ID differs from the stored record; a restarted Sitara reusing a request ID is evaluated, not answered with a stale result, whatever order `0x200` and `0x300` arrive in. The Sitara accepts a result only if request ID and boot ID both match (§4.4 rules 3–7). |
| REQ-CAN-011 | Bus-off recovery is explicit per platform (micro clears `CCCR.INIT` after a back-off; Linux uses `restart-ms` and counts bus-off error frames). More than 3 bus-offs in 10 s → F12 (§4.5). Portable part: the bus-off counter and F12 logic. Platform part: verified by review and HIL. |
| REQ-CAN-012 | One peer-session rule for `0x200` and `0x300` (§4.4 rule 7): only a newer boot ID starts a session; a record from the current session is never cleared by a heartbeat. `request B → heartbeat B → repeated request B` returns the original result without re-evaluation. |
| REQ-AGE-001 | Age encoding follows §3; 251–255 are invalid. |
| REQ-AGE-002 | Effective age > 20 ms → invalid. Never compared, and never widens a tolerance. |
| REQ-AGE-003 | The micro compares against its own aligned sample (§3, rule 6). |
| REQ-AGE-004 | Age-carrying frames follow the transport-delay contract (§3 rule 8): a frame that cannot complete within A10 of its stamp is discarded, never delivered late. A frame delayed 30 ms before reception is not accepted as fresh. |
| REQ-CMM-001 | The public interface is identical to the supplied header; the supplied header is byte-identical (SHA-256). |
| REQ-CMM-002 | Invalid inputs (non-finite or out of range) are abnormal in every state and mode. |
| REQ-CMM-003 | Disagreement > 2.0 A is evaluated in every state and mode, with no gating. |
| REQ-CMM-004 | 100 ms debounce. The timer restarts when the condition clears. |
| REQ-CMM-005 | Detected → Reported → Waiting, one update each. `fault_message_request` is true for exactly one update. |
| REQ-CMM-006 | Only an acknowledgement rising edge in Waiting counts. A stale acknowledgement is ignored. |
| REQ-CMM-007 | No acknowledgement within 500 ms → ShutdownLatched. |
| REQ-CMM-008 | Acknowledged but not healthy ≥ 100 ms by ack + 500 ms, or relapsed after that → ShutdownLatched. |
| REQ-CMM-009 | Reset → Normal only when acknowledged and healthy ≥ 100 ms; otherwise the request is ignored. |
| REQ-CMM-010 | ShutdownLatched is permanent until a restart. |
| REQ-CMM-011 | The transition priority in §5.5 holds, including all boundary cases. |
| REQ-CMM-012 | Elapsed times stay correct across a 2³² ms wrap. |
| REQ-DIV-001 | Separate current and speed instances; no dependency on the Sitara acknowledgement. |
| REQ-DIV-002 | The tolerance formula follows §6.1, using the smaller magnitude and the cap. |
| REQ-DIV-003 | Divergence ≥ 100 ms → Fault; invalid ≥ 50 ms → Fault; a mixture cannot remain in Suspect for ever. |
| REQ-DIV-004 | Fault is latched. It clears only on a reset request after 500 ms healthy. |
| REQ-DIV-005 | The lamp follows the conditions in §6.3. |
| REQ-DIV-006 | Sample validity needs both an aligned historical sample and a sensor acquisition ≤ 5 ms ago. If acquisition stops while the ring still holds valid history, the data becomes invalid and the monitor faults within 50 ms (§6.1). Reported data is valid only with drive status OK in `0x110`. |
| REQ-DIV-007 | The fault-ramp current allowance (12 A, cap 20 A) applies only while an accepted `0x020` or `0x010` from the last 32 ms shows FAULT/SAFE_STOP; otherwise the normal allowance applies. A fault ramp at R_F does not raise a micro divergence; the same ramp outside that context does (§6.1). |
| REQ-DIV-008 | Monitor ready (`0x030` bit6) is set only when sensors are fresh, both monitors have had a valid agreeing comparison, both are Healthy and the link is not degraded (§6.5). |
| REQ-SM-001 | The state machine starts in INIT; INIT has a 2 s timeout. |
| REQ-SM-002 | The operating mode is chosen only in STANDBY. A Torque ↔ Speed request in RUNNING is rejected, the running mode and last valid command are kept, and the rejection is counted (§7.1.1). |
| REQ-SM-003 | Commands are clamped and rate-limited (A8/A9). |
| REQ-SM-004 | Target Handler silent for 300 ms → F4. |
| REQ-SM-005 | Each fault F1–F14 produces the response in §7.2. The response (P1-request) starts on detection. |
| REQ-SM-006 | The most severe of several responses wins. |
| REQ-SM-007 | 3 FAULT entries within 10 s → SAFE_STOP; SAFE_STOP is latched. |
| REQ-SM-008 | The unexpected-current rule follows §7.3, using the permitted envelope: a fault ramp at R_F never raises F11; a current that stays above the envelope for ≥ 50 ms does. |
| REQ-SM-009 | Off in RUNNING-TORQUE ramps the current reference to 0 at A8, then → STANDBY with no speed condition. Off in RUNNING-SPEED ramps the speed reference to 0 at A9, then → STANDBY once \|S6\| < 50 rpm (§7.1.1). |
| REQ-SM-010 | In STOPPING-SPEED, speed still ≥ 50 rpm at the stop deadline → F13. Non-Off commands in STOPPING are deferred (they refresh the Target Handler timeout but do not change the command) (§7.1.1). |
| REQ-SM-011 | Every controlled fault ramp runs at R_F and finishes within \|I_entry\| / R_F (≤ 100 ms) (§7.2). |
| REQ-SM-012 | A disable request not confirmed by the drive status word within A16 → F14: cyclic process data is stopped (P2) and the state machine enters SAFE_STOP. "Request issued" and "output confirmed disabled" are reported separately (§7.2). |
| REQ-SM-013 | INIT → STANDBY and STANDBY → RUNNING require monitor ready. With valid heartbeats and status frames but no sensor samples, the system never enters RUNNING. Ready false > 150 ms in RUNNING/STOPPING with no F6 → F7 (§7.1). |
| REQ-SM-014 | Controlled ramps use the fault-stop override (§7.2): from speed mode, the current reference ramps from the last valid S4 to 0 at R_F, the speed controller cannot counteract it, and a disable is requested by the deadline. Invalid S4 or no override support → immediate disable. |
| REQ-API-001 | Every internal API struct is ≤ 6 bytes (`static_assert`). |
| REQ-SIM-001 | The S4/S5 alignment delay D and the q-axis-to-RMS conversion are each implemented in one named place, document their assumptions (§2.1, §2.2), and have their own tests. No other code converts between these quantities. |
| REQ-THR-001 | (If threaded) Snapshots are coherent with bounded reads; events are never overwritten, and overflow is counted and raised as a fault. |

## 10. Evidence levels

This submission reaches E1: logic tested on a host (E0) and compiled for both target CPUs (E1). No image is linked (E2) and nothing has run in an emulator or on hardware (E3, E4). Open items: [limitations](limitations.md).

## 11. Open questions for the company

| # | Question | Affects |
|---|---|---|
| Q-1 | What current quantity does the drive report (q-axis, phase RMS, peak), what dq scaling convention does it use, and does it also report i_d (needed under field weakening)? | R1 conversion, CMM meaning |
| Q-2 | What is the actual control/EtherCAT period? What is the measured WCET of the algorithm? What are the measured CAN transmit-path latencies on both nodes? | A1, A2, A10, F10 |
| Q-3 | What are the drive's feedback latency and current-loop response? Is a pure delay of D cycles an adequate model (§2.1)? | §2.1, CMM false alarms |
| Q-4 | What are the motor's current and speed ranges, and its V_bus and inductance? | A4, A5, A8, A14 |
| Q-5 | Which I2C sensors, with what averaging and accuracy? Would SPI be possible? | A6, tolerances |
| Q-6 | Does the drive have an STO/enable input? Does it have a process-data watchdog, what is its timeout, and does stopping process data (master leaving OP) reliably trigger it? | P2, P3, F14 |
| Q-7 | Is there a required safety integrity level (SIL/PL)? | MCU choice, diagnostics coverage |
| Q-8 | Which exact Sitara part, kernel and real-time configuration are used? | Real-time design, E1/E2 |
| Q-9 | What should the lamp show when the micro is unpowered (fail-on or fail-off)? | Lamp driver design |
| Q-10 | Does the drive's status word report "output disabled" (e.g. CiA 402 state), how quickly after a disable request, and how quickly does the current decay afterwards? | A15, A16, F14 |
| Q-11 | Can the existing algorithm take a torque-mode, speed-controller-free current reference in any cycle (fault-stop override, A17)? | Controlled ramps, §7.2 |

# Review of the supplied `CurrentMismatchMonitor.hpp`

The brief supplies this header for the CMM: a class that compares the current the algorithm asked for with the current the drive reports, and latches a fault if they disagree. Below are its gaps and how the working copy closes them. Symbols: [glossary](glossary.md).

The supplied header is kept byte-identical in `brief/` (SHA-256 checked by `tools/check_header_hash.sh`, REQ-CMM-001). The working copy `common/include/CurrentMismatchMonitor.hpp` keeps the public interface identical (enums, structs, `update()`, `getOutputs()`, constructor), so code written against the supplied header compiles unchanged. Only the private section changed, which changes the object's size and layout: callers must be rebuilt (no binary compatibility). `tests/unit/test_header_api.cpp` pins the public interface.

## Most consequential

* H2: a NaN current compares false against every threshold, so the supplied logic would silently never fault. Non-finite or > 300 A inputs now count as abnormal in every state.
* H3: the acknowledgement input is a level, so a line stuck high would acknowledge every future fault. Only a false → true edge inside `WaitingForAcknowledgement` counts.
* H6: after an acknowledgement the header has no path for "acknowledged but never recovered". Added a 500 ms resolve deadline and a 100 ms healthy requirement, else `ShutdownLatched`.

## All findings

| # | Observation | Risk | Resolution |
|---|---|---|---|
| H1 | `time_ms` is a free-running `uint32_t`; the header does not say elapsed time must be computed wrap-safe | wrong timers after 49.7 days | all elapsed times use unsigned `now − start`; tested across the 2³² wrap (REQ-CMM-012) |
| H2 | No validity contract for the three currents (NaN, ±inf, out of range) | a NaN compares false and would hide a fault | any non-finite input or `\|x\| > 300 A` is *abnormal*, in every state (REQ-CMM-002) |
| H3 | `target_handler_fault_acknowledged` is a level; a stale "true" cannot be told from a new acknowledgement | a latched-high input would acknowledge every future fault | only a false→true edge while in `WaitingForAcknowledgement` counts; an ack already high on entry is ignored (REQ-CMM-006) |
| H4 | Signals are not defined: which current is `control_algorithm_current_amps` (this cycle? the delayed one?), and is `motor_reported_current_amps` the same quantity | false alarms on every ramp, or blind spots | spec §2.1 signal contract; the caller aligns S4 with S5 by D = 2 cycles in one place (`ReferenceDelayLine`, REQ-SIM-001); D is an assumed model (Q-3) |
| H5 | Period of `update()` unstated | timer resolution unknown | documented: called once per control cycle; resolution = call period |
| H6 | Only constants `MISMATCH_DEBOUNCE_TIME_MS` and `FAULT_ACK_TIMEOUT_MS`; nothing about what happens after an acknowledgement | the state machine has no way to escalate if the fault is acknowledged but never resolved | added `RESOLVE_DEADLINE_MS` (500) and `RECOVERY_HEALTHY_MS` (100): must be healthy ≥ 100 ms by ack + 500 ms, or relapse after → `ShutdownLatched` (REQ-CMM-008) |
| H7 | The private state cannot express an acknowledgement time, previous ack input or a healthy timer | one member would have to be reused for several jobs | five new, single-purpose members: `fault_acknowledged_`, `ack_time_ms_`, `previous_ack_input_`, `healthy_timer_active_`, `healthy_start_time_ms_` |
| H8 | `fault_message_request` semantics unspecified | repeated or lost fault messages | true for exactly one update, in `FaultReported` (REQ-CMM-005) |
| H9 | `reset_fault_request` is level-sensitive and has no result | a caller cannot tell a rejected reset from a pending one | accepted only when acknowledged and healthy ≥ 100 ms; otherwise ignored, so the state is unchanged and observable (REQ-CMM-009) |
| H10 | `ShutdownLatched` has no exit | permanent by design, but the header does not say so | explicit: only constructing a new object (a restart) leaves it (REQ-CMM-010); the state machine maps it to SAFE_STOP (F8) |
| H11 | `nonzeroCurrentCommanded()` is declared | using it to skip the mismatch check when nothing is commanded would hide a drive producing unexpected current, or a stuck sensor | implemented but not used to gate anything (REQ-CMM-003). "Unexpected current" is a separate, mode-dependent rule in the state machine (§7.3, F11) |
| H12 | The monitor holds one fault at a time and no fault identity | an acknowledgement could belong to a different fault | acceptable because only the edge in `Waiting` counts, which identifies the active fault; no fault-ID input needed |
| H13 | Constants are private `static constexpr` (not configurable) | tuning needs a rebuild | kept (design values to be confirmed, spec §1); changing them is a reviewed code change |
| H14 | `float` thresholds; behaviour at the exact boundary unstated | off-by-one at exactly 2.0 A / 100 ms | defined: disagreement is strictly `> 2.0 A`; debounce is held `≥ 100 ms`; tested at the boundaries (REQ-CMM-004, REQ-CMM-011) |
| H15 | Transition priority unstated when several things happen in one update | an acknowledgement arriving in the update where the timeout expires | rules fire in order, first match only: expiry (rule 4/5) before acknowledgement (rule 6) before reset (rule 7) (REQ-CMM-011) |

## Compatibility summary

* Source compatible with the supplied header: yes (tested).
* Binary compatible: no. The private layout changed, so all callers must be rebuilt.
* Behavioural differences from a naïve reading of the supplied header are all listed above and covered by `tests/unit/test_cmm.cpp` and SIL_007-009, SIL_024.

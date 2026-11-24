# Glossary

Short IDs used in the docs and code. Full definitions are in [`system_spec.md`](system_spec.md).

## Terms

| Term | Meaning here |
|---|---|
| Micro | Separate microcontroller whose only job is to watch the system and light the fault lamp. |
| Fault responses (F1-F14) | Each detected fault has one of three responses: controlled ramp (current to zero in ≤ 100 ms), immediate disable, or SAFE_STOP. If several faults are active, the most severe wins. |
| Fault-stop override | In speed mode the algorithm's speed loop sets the current, so it could fight a ramp-down. For a fault ramp the state machine sends a torque command with a `FAULT_STOP` flag instead. This assumes the algorithm accepts it (open question Q-11); otherwise it disables immediately. |
| Monitor ready | A flag from the micro meaning "my sensors are fresh and I am actually comparing". The Sitara will not start the motor without it. |
| Reset handshake | How the Sitara asks the micro to clear a latched fault. The micro answers APPLIED or REJECTED; sending the same request twice is harmless. |
| `REQ-…`, `A-n`, `Q-n` | A requirement, an assumption (a value the brief does not give), and an open question for the company. All are in [`system_spec.md`](system_spec.md). |

## Signals (spec §2)

| Symbol | Meaning |
|---|---|
| S1, S2, S3 | Target Handler command: mode (Off / Torque / Speed), target current, target speed |
| S4 | Current reference the algorithm sends to the drive this cycle |
| S5 | Current the drive reports back (its own measurement) |
| S6 | Speed the drive reports back |
| S7 | The algorithm's 3 fault bits: heartbeat, current measurement, speed measurement |
| M1, M2 | Current and speed measured by the micro's own sensors |
| R1, R2 | Current and speed as reported by the drive, sent by the Sitara to the micro (R1 converted to RMS phase current so it matches M1) |
| D | Delay between a current reference (S4) and the drive's feedback showing it: 2 control cycles (assumed). The CMM compares S4 from D cycles ago with S5 now. |

## Faults and responses (spec §7.2)

| Symbol | Meaning |
|---|---|
| F1-F3 | Algorithm fault bits: heartbeat, current measurement, speed measurement |
| F4 | Target Handler silent for 300 ms |
| F5 | CMM: algorithm current and drive current disagree |
| F6 | Micro reports a divergence |
| F7 | Micro link lost, or micro not monitoring for > 150 ms |
| F8 | CMM shutdown latched (goes to SAFE_STOP) |
| F9 | Invalid command (rejected, last valid command kept) |
| F10 | Control cycle overran 3 times in a row |
| F11 | Current flowing when none is expected |
| F12 | CAN link degraded (too many bad frames or bus-offs) |
| F13 | Normal stop in speed mode did not slow the motor in time |
| F14 | Drive did not confirm a disable within 10 ms (goes to SAFE_STOP) |
| R_F | Fault-ramp rate: 3,000 A/s, so 300 A reaches zero in 100 ms |
| P1 | Stop path 1: zero command / disable request through the algorithm and EtherCAT |
| P2 | Stop path 2: the Sitara stops sending EtherCAT data so the drive's own watchdog switches it off (used only for F14) |
| P3 | Stop path 3: a hardware STO line from the micro to the drive (proposed, not in the supplied design) |

## Timing and evidence

| Symbol | Meaning |
|---|---|
| A1-A17 | Assumptions the brief does not give, e.g. A1 = 1 ms control period, A3 = CAN 500 kbit/s, A4/A5 = ±300 A / ±30,000 rpm, A10 = ≤ 2 ms CAN transmit delay. Table in spec §1. |
| Q-1 … Q-11 | Open questions for the company (spec §11) |
| U | Leftover timing uncertainty after age alignment: 4 ms. Sets the fixed "slew allowance" in the micro's tolerance. |
| G1-G11 | Checks run by [`tools/run_all_gates.sh`](../tools/run_all_gates.sh): G1 strict build, G3 SIL, G10 target builds, … |
| SIL_nnn | A SIL scenario, listed in [`tests/sil/scenarios.txt`](../tests/sil/scenarios.txt) |

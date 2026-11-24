# Limitations and open items

For: anyone deciding what is left before this runs on hardware. One list; the other docs link here instead of repeating caveats.

## How far the evidence goes

| Level | Meaning | Reached |
|---|---|---|
| E0 | logic builds and passes its tests on a host | yes |
| E1 | compiles for the target CPU | yes: objects for Cortex-M4F (micro) and AArch64 (Sitara) |
| E2 | a complete image links | no: no startup code, linker script or drivers |
| E3, E4 | runs in an emulator / on hardware | no: the [HIL plan](Q4_validation_plan.md#3-hil-proposed) covers this |

SIL runs the production logic against models of the drive, sensors and bus. Where those models could be wrong, and how HIL would show it: [Validation, simulation models](Q4_validation_plan.md#simulation-models-and-how-hil-checks-them).

## Open items

Size is an estimate of firmware work once the dependency is answered.

| Item | Current decision | What closes it | Depends on | Size |
|---|---|---|---|---|
| No independent stop path | The micro can only light the lamp. A Sitara that hangs while EtherCAT keeps running is not stopped (timing in [State machine §5](Q1_architecture.md#5-worst-case-fault-to-safe-timing), last row). | STO / enable line from the micro to the drive, plus a micro GPIO driver and a HIL test | Q-6 (does the drive have STO?) | hardware change; firmware ≈ 1 day |
| Linux CAN transmit deadline (A10) not enforced for `0x110` | Stated assumption. The micro enforces its side with FDCAN TX cancel; SocketCAN has no per-frame deadline. | CAN controller with TX timestamps and cancel, or a HIL measurement that bounds the delay | Q-2, Q-8 | ≈ 2 days with suitable hardware |
| Platform layer not built | Portable cores only: no SocketCAN runner, FDCAN/I2C drivers, HAL, startup or linker script. The transmit-priority policy is implemented (`TxQueue`) but not wired to a driver. | Write the thin platform layer per target | Q-8 (exact Sitara part, kernel) | ≈ 1-2 weeks |
| No threaded Sitara runner | Single-threaded 1 ms cycle. The threaded design (triple buffer, SPSC ring) is specified in spec §8.2 but not built, so ThreadSanitizer (G8) does not apply. | Build the runner, then add TSan and snapshot-coherence tests (REQ-THR-001) | none | ≈ 3 days |
| F4 recovery rule | F4 uses the generic recovery: all conditions clear for 500 ms, then a reset (`StateMachine::updateState`, `fm_.conditionsClearFor`). The spec's "valid commands for ≥ 300 ms" rule is not separate. | Replace the `conditionsClearFor` check for F4 with a valid-command timer | none | < 1 day |
| Micro reset after a Sitara-side F6 | Same generic recovery rule as above. | Dedicated rule, if the company wants one | company preference | < 1 day |
| Micro start-up rule | Until its first valid comparison, invalid samples keep a monitor Healthy instead of latching a fault, so a micro that boots before the Sitara does not fault in 50 ms. The lamp stays on and "ready" stays false meanwhile (spec §6.2). | Confirm with the company | company preference | none |
| CMM placement | The supplied CMM runs on the Sitara; the micro keeps its own sensor-based monitor. Reason: [State machine §6](Q1_architecture.md#6-design-decisions). | Confirm with the company | company preference | none |
| Hardware-dependent constants | 1 ms period, ±300 A, ±30,000 rpm, CAN 500 kbit/s, drive latency and disable timing are assumptions A1-A17 (spec §1). | Measure on HIL or read from drive and motor documentation | Q-1 … Q-11 (spec §11) | per question |

# Motor-control firmware: state machine, CAN link, independent monitor

[![ci](https://github.com/pritkc/Omni-Instrument-take-home/actions/workflows/ci.yml/badge.svg)](https://github.com/pritkc/Omni-Instrument-take-home/actions/workflows/ci.yml)

Submission for the Firmware Engineering Assessment ([brief PDF](brief/Firmware_Project_V1_Updated.pdf), [supplied header](brief/CurrentMismatchMonitor.hpp)).

## What this is

* Sitara firmware: a state machine that wraps the existing control algorithm. It decides when the motor may run, checks every command before passing it on, reacts to faults and forwards data to the micro over CAN.
* Micro firmware (STM32G474): an independent monitor. It compares what the drive reports with its own sensor readings and switches on the fault lamp if they disagree.
* A small CAN protocol between the two.
* Tests: 153 unit tests and 38 software-in-the-loop (SIL) fault scenarios, all passing.

## Build and run

```bash
cmake --preset dev && cmake --build --preset dev && ctest --preset dev   # build + all 191 tests
tools/run_all_gates.sh                                                     # every quality gate
```

Needs CMake ≥ 3.25, Ninja and a C++17 compiler; GoogleTest is fetched at a pinned commit. For the full toolchain (LLVM, cppcheck, ARM cross compilers) use Docker:

```bash
docker build -t omni-fw . && docker run --rm -v "$PWD":/src -v omni-build:/src/build omni-fw
```

## Architecture

```mermaid
flowchart LR
    TH["Target Handler<br/>100 ms"] -->|"TargetCommand 6 B"| SM
    subgraph Sitara ["Sitara (Linux)"]
        SM["StateMachine<br/>+ FaultManager F1-F14"] -->|"AlgoCommand 6 B"| ALG[Control algorithm]
        ALG -->|"actuals + 3 fault bits"| SM
        CMM[CurrentMismatchMonitor] --> SM
        CR["CommsRouter / SitaraApp<br/>CAN task"]
    end
    ALG <-->|EtherCAT| DRV[Motor drive]
    CR <-->|"CAN 500 kbit/s, counter + CRC-8"| MA
    subgraph Micro ["Micro (STM32G474)"]
        MA[MicroApp] --> DM["DivergenceMonitor x2<br/>current, speed"]
    end
    SENS[I2C current + speed sensors] --> MA
    DM --> LAMP((Fault lamp))
    SM --> LAMP
```

## Terms used in this submission

| Term | Meaning here |
|---|---|
| Sitara | The Linux processor (4 × 400 MHz) that runs the existing control algorithm. Our state machine runs here too. |
| Control algorithm (motor commutator) | Existing code we may not change. It takes a current (torque) or speed command, drives the motor through the drive over EtherCAT, and returns actual current, speed and 3 fault bits. |
| Micro | Separate microcontroller whose only job is to watch the system and light the fault lamp. |
| Target Handler | Higher-level software that sends a torque or speed target every 100 ms. |
| State machine around the algorithm | The algorithm only follows commands. The state machine adds the rules: start-up checks (INIT), idle (STANDBY), RUNNING, a normal stop (STOPPING), a recoverable FAULT, and SAFE_STOP (latched until restart). It validates and rate-limits each command and picks the fault response. |
| Fault responses (F1-F14) | Each detected fault has one of three responses: controlled ramp (current to zero in ≤ 100 ms), immediate disable, or SAFE_STOP. If several faults are active, the most severe wins. |
| Fault-stop override | In speed mode the algorithm's speed loop sets the current, so it could fight a ramp-down. For a fault ramp the state machine sends a torque command with a `FAULT_STOP` flag instead. This assumes the algorithm accepts it (open question Q-11); otherwise it disables immediately. |
| CMM (CurrentMismatchMonitor) | The class in the supplied header. On the Sitara, it compares the current the algorithm asked for with the current the drive reports and latches a fault if they differ by > 2 A for 100 ms. |
| Divergence monitor | The same idea on the micro, but using the micro's own sensors, so it does not have to trust the Sitara. |
| Sample age | Every measurement sent over CAN says how old it is (in ms). The receiver compares it with its own sample from the same moment, so a value that is still changing (a ramp) does not look like a mismatch. |
| Monitor ready | A flag from the micro meaning "my sensors are fresh and I am actually comparing". The Sitara will not start the motor without it. |
| Reset handshake | How the Sitara asks the micro to clear a latched fault. The micro answers APPLIED or REJECTED; sending the same request twice is harmless. |
| `REQ-…`, `A-n`, `Q-n` | A requirement, an assumption (a value the brief does not give), and an open question for the company. All are in [`docs/system_spec.md`](docs/system_spec.md). Other symbols (S4, R1, P2, …) are in the [glossary](docs/glossary.md). |

## The brief's asks, and where each is answered

### Q1: State machine and software architecture

Full answer: [`docs/Q1_architecture.md`](docs/Q1_architecture.md)

| Ask in the brief | Answer | Code | Tests |
|---|---|---|---|
| State machine integrating the control algorithm and CAN, accepting Target Handler commands | [Q1 §2-3](docs/Q1_architecture.md#2-architecture) (state diagram in [§3](docs/Q1_architecture.md#states)) | [`StateMachine.cpp`](sitara/core/src/StateMachine.cpp), [`SitaraApp.cpp`](sitara/core/src/SitaraApp.cpp) | SIL_001-006, 027, 028; `unit.StateMachine.*` |
| Target Handler sends torque or speed; pass it to the algorithm | [Q1 §3](docs/Q1_architecture.md#3-control-path-what-the-brief-asks-for) | [`api_types.hpp`](sitara/core/include/api_types.hpp) (`AlgoCommand.mode`) | SIL_001 (torque), SIL_028/037 (speed) |
| Algorithm returns commutator/motor states and fault statuses; check those faults | [Q1 §3](docs/Q1_architecture.md#fault-response-spec-72), spec §7.2 | F1-F3 in [`StateMachine.cpp`](sitara/core/src/StateMachine.cpp), [`FaultManager.cpp`](sitara/core/src/FaultManager.cpp) | SIL_004, 005, 006 |
| Forward the algorithm's messages to the micro over CAN | [Q1 §3](docs/Q1_architecture.md#3-control-path-what-the-brief-asks-for) step 4 | `SitaraApp::transmitPeriodic` (`0x100`, `0x110`, `0x020`, `0x200`) | SIL_001, 014-018; `unit.Senders.*` |
| API messages < 8 bytes (all three interfaces) | spec §8.1 | [`api_types.hpp`](sitara/core/include/api_types.hpp): all ≤ 6 B, `static_assert` | `unit.Protocol.REQ_API_001*` |
| Commutator interface fixed; Sitara firmware may change | only the algorithm adapter touches it; spec §8.1 | [`api_types.hpp`](sitara/core/include/api_types.hpp) | - |
| Review the supplied header | [`docs/header_review.md`](docs/header_review.md): 15 findings, public API unchanged | [`CurrentMismatchMonitor.cpp`](common/src/CurrentMismatchMonitor.cpp) | `unit.Cmm.*` (22), `unit.HeaderApi.*`, SIL_007-009, 024 |
| Write code for the Sitara and the micro | Q1 §1 | [`sitara/core/`](sitara/core/), [`micro/core/`](micro/core/) | [requirement matrix](docs/requirement_matrix.md) |
| Choose a micro (120 MHz, single core) | [Q1 §4](docs/Q1_architecture.md#4-choice-of-micro-and-its-budget): STM32G474 | compiles for Cortex-M4F (G10) | - |
| "Additional functionality encouraged" | [Q1 extras](docs/Q1_architecture.md#extra-functionality-beyond-the-minimum) | 14-fault table, STOPPING, SAFE_STOP escalation, link supervision | SIL_019-023, 028, 034 |

### Q2: Communication stack

Full answer: [`docs/Q2_can_protocol.md`](docs/Q2_can_protocol.md)

| Ask in the brief | Answer | Code | Tests |
|---|---|---|---|
| Define the CAN interface: data, integrity checks, anything else (simple J1939/CANopen alternative) | [frame](docs/Q2_can_protocol.md#2-frame-format-same-for-every-message), [messages](docs/Q2_can_protocol.md#3-messages), [integrity](docs/Q2_can_protocol.md#4-integrity-and-freshness), [reset handshake](docs/Q2_can_protocol.md#5-reset-handshake-req-can-007--010--012) | [`protocol.hpp`](common/include/protocol.hpp), [`crc8.cpp`](common/src/crc8.cpp), [`rx_channel.cpp`](common/src/rx_channel.cpp) | `unit.Protocol.*`, `unit.RxChannel*`, SIL_014-021, 025, 026, 034-036 |
| Task on the Sitara handling CAN between micro and control algorithm | [Q2 §6](docs/Q2_can_protocol.md#6-the-sitara-task-that-handles-can-between-the-micro-and-the-control-algorithm) | [`CommsRouter.cpp`](sitara/core/src/CommsRouter.cpp), [`SitaraApp.cpp`](sitara/core/src/SitaraApp.cpp), [`tx_queue.cpp`](common/src/tx_queue.cpp) | `unit.CommsRouter.*`, `unit.TxQueue.*`, SIL_001, 019-021 |
| Commutator messages go to the micro; micro sends to the Sitara | [Q2 §3](docs/Q2_can_protocol.md#3-messages) | `0x100`/`0x110` out; `0x030`/`0x130`/`0x011`/`0x201` back | `unit.Senders.*` |
| Deliverable: requirements doc or code snippet | both: Q2 doc + spec §3-4 + working code | | |

### Q3: Monitor on the micro, practices, physical concerns

Full answer: [`docs/Q3_monitor_and_physical.md`](docs/Q3_monitor_and_physical.md)

| Ask in the brief | Answer | Code | Tests |
|---|---|---|---|
| Reported vs measured speed/current diverge → set the Fault Indicator Lamp | [Q3 §1](docs/Q3_monitor_and_physical.md#1-how-the-lamp-gets-set-when-reported--actual) (state diagram) | [`DivergenceMonitor.cpp`](micro/core/src/DivergenceMonitor.cpp), [`SampleRing.cpp`](micro/core/src/SampleRing.cpp), [`MicroApp.cpp`](micro/core/src/MicroApp.cpp) | SIL_010-013, 031, 032; `unit.Divergence*`, `unit.MicroApp*` |
| Software coding practices and methods | [Q3 §2](docs/Q3_monitor_and_physical.md#2-software-practices-and-methods) | enforced by gates G1, G5, G7, G9 | - |
| Physical concerns of the design, and how to audit them | [Q3 §3](docs/Q3_monitor_and_physical.md#3-physical-concerns-and-how-to-audit-them): 14 concerns, each with an audit method and a mitigation | - | audit methods, not tests |

### Q4: Software validation

Full answer: [`docs/Q4_validation_plan.md`](docs/Q4_validation_plan.md)

| Ask in the brief | Answer | Built? |
|---|---|---|
| Infrastructure to validate all firmware | [Q4 §1](docs/Q4_validation_plan.md#1-test-levels) (unit → SIL → HIL → dyno), [§4 release](docs/Q4_validation_plan.md#4-release-process) | unit + SIL: yes |
| SIL tester: architecture and concept | [Q4 §2](docs/Q4_validation_plan.md#2-sil-built-in-this-repository) | yes: [`sim/`](sim/), [`tests/sil/`](tests/sil/), 38 scenarios in [`scenarios.txt`](tests/sil/scenarios.txt) |
| HIL tester: architecture and concept | [Q4 §3](docs/Q4_validation_plan.md#3-hil-proposed) | proposed |
| Hardware to purchase / set up | [Q4 rig table](docs/Q4_validation_plan.md#rig-what-to-buy-and-set-up) | proposed |
| Software to write and what it does | [Q4 software table](docs/Q4_validation_plan.md#software-to-write) | proposed |

### General requirements in the brief

| Ask | How it is met |
|---|---|
| "Code written as if intended to run on real hardware" | no heap, exceptions or RTTI; fixed-width types; caller-supplied time, wrap-safe timers; explicit little-endian packing; compiles for Cortex-M4F and AArch64 (G1, G10) |

## Results

* 191 tests pass: 153 unit, 38 SIL fault scenarios. 52 of 53 requirements have passing tests ([requirement matrix](docs/requirement_matrix.md)); the remaining one applies only to a threaded runner.
* 100 % line and branch coverage of the logic libraries. ASan/UBSan, clang-tidy and cppcheck are clean, and libFuzzer runs on the CAN decoder. All gates run in CI ([quality gates](docs/quality.md)).
* Worst-case fault-to-safe times, from detection to drive output off: [Q1 §5](docs/Q1_architecture.md#5-worst-case-fault-to-safe-timing).

![SIL_010 current divergence](docs/img/sil_010_divergence.svg)

More traces (fault ramp, disable not confirmed) are in [Q4 §2](docs/Q4_validation_plan.md#what-the-scenarios-show).

## Documents

| Document | Answers |
|---|---|
| [Q1 architecture](docs/Q1_architecture.md) | state machine, fault responses, micro choice and budget, timing, design decisions |
| [Q2 CAN protocol](docs/Q2_can_protocol.md) | frame, messages, integrity, reset handshake, Sitara CAN task |
| [Q3 monitor and physical concerns](docs/Q3_monitor_and_physical.md) | divergence monitor, practices, physical risks and audits |
| [Q4 validation plan](docs/Q4_validation_plan.md) | SIL (built), HIL rig, fault-injection matrix, simulation models |
| [Header review](docs/header_review.md) | 15 findings on the supplied `CurrentMismatchMonitor.hpp` |
| [Code tour](docs/code_tour.md) | reading order through the source, 12 stops |
| [Quality gates](docs/quality.md) | what each gate checks, CI jobs, Docker toolchain |
| [Limitations](docs/limitations.md) | evidence level reached, open items, what closes each |
| [System spec](docs/system_spec.md) | reference: assumptions, signals, protocol, monitors, fault table, requirements |
| [Glossary](docs/glossary.md) | S4, R1, F5, P2, A10 and other symbols |

## Repository layout

| Path | Contents |
|---|---|
| [`brief/`](brief/) | supplied PDF and header, unchanged |
| [`common/`](common/) | protocol, CRC, receiver rules, age contract, TX queue, working `CurrentMismatchMonitor` |
| [`sitara/core/`](sitara/core/) | state machine, fault manager, CAN router, application cycle |
| [`micro/core/`](micro/core/) | sample ring, divergence monitor, micro application |
| [`sim/`](sim/) | in-memory CAN bus, motor model, fake algorithm (host only) |
| [`tests/`](tests/) | unit, SIL, fuzz |
| [`tools/`](tools/) | gate scripts, requirement trace, SIL plotter, doc-figure check |

# CAN communication stack

> Brief, question 2: define a simple, bare-minimum CAN interface between micro and Sitara (data, integrity checks, anything else), and a task on the Sitara that routes CAN between the micro and the control algorithm. Deliverable: requirements doc or code snippet; this is both.

Full rules: [`system_spec.md`](system_spec.md) §3-4. Symbols: [glossary](glossary.md). Code: [`protocol.hpp`](../common/include/protocol.hpp), [`rx_channel.hpp`](../common/include/rx_channel.hpp), [`age.hpp`](../common/include/age.hpp), [`tx_queue.hpp`](../common/include/tx_queue.hpp).

## 1. Link and bus timing

Classic CAN 2.0A, 11-bit IDs, 500 kbit/s (A3). An 8-byte frame is ≈ 130 bits with worst-case stuffing, ≈ 0.26 ms on the wire. Lower ID wins arbitration, so the ID order is the priority order.

| ID | Rate | Load | Higher-priority periodic IDs that can queue ahead | Worst case stamp → on wire (normal operation) |
|---|---|---|---|---|
| `0x020` Sitara status | 100 /s | 2.6 % | none | 0.26 (blocking frame) + 0.26 = 0.5 ms |
| `0x030` micro status | 100 /s | 2.6 % | `0x020` | 0.8 ms |
| `0x100` commanded target | 100 /s | 2.6 % | `0x020`, `0x030` | 1.0 ms |
| `0x110` drive actuals (age-carrying) | 100 /s | 2.6 % | `0x020`, `0x030`, `0x100` | 1.3 ms |
| `0x130` micro actuals (age-carrying) | 100 /s | 2.6 % | `0x020`, `0x030`, `0x100`, `0x110` | 1.6 ms |
| `0x200` / `0x201` heartbeats | 10 /s each | 0.3 % each | all of the above | not age-carrying |
| Total | 520 /s | ≈ 14 % | | |

Both age-carrying frames meet the 2 ms bound (A10) in normal operation. When an emergency stop is active, `0x010`/`0x011` add up to 0.5 ms; `0x130` can then reach ≈ 2.1 ms and the micro's TX cancel discards it, which the receiver sees as a missing frame (safe), not a stale one. Software scheduling and driver queues are not in this bound and must be measured (Q-2).

## 2. Frame format (same for every message)

```
byte:   0   1   2   3   4   5  |   6     |   7
        └── payload (LE) ──────┘ counter   CRC-8
```

* DLC is always 8 (anything else is dropped).
* Fields are packed explicitly little-endian; structs are never copied onto the wire.
* Counter: one per (ID, sender), +1 per frame, wraps 255→0.
* CRC-8 (SAE J1850) over `[ID low, ID high, payload, counter]`. The ID is in the CRC but not in the payload, so the same bytes under another ID fail the check.
* One sender per ID.

[Checked by](requirement_matrix.md): REQ-CAN-001, 002, 003

## 3. Messages

| ID | From → to | Rate | Content |
|---|---|---|---|
| `0x010` / `0x011` | Sitara→micro / micro→Sitara | event, 10 ms while active | emergency stop (reason, state / fault flags) |
| `0x020` | Sitara→micro | 10 ms + on change | algorithm fault bits, SM state, CMM state, SM fault bits, active response |
| `0x030` | micro→Sitara | 10 ms | lamp, monitor faults, data/sensor invalid, link lost, monitor ready, reset result + boot ID |
| `0x100` | Sitara→micro | 10 ms | commanded mode, current, speed |
| `0x110` | Sitara→micro | 10 ms | the commutator's reported current (RMS) and speed, commutator state, flags, sample age |
| `0x130` | micro→Sitara | 10 ms | micro-measured current and speed, sensor status, sample age |
| `0x200` / `0x201` | both | 100 ms | heartbeat: uptime, boot ID, SW version |
| `0x300` | Sitara→micro | 10 ms while outstanding | reset request (request ID, target mask, Sitara boot ID) |

This covers the brief's note: the commutator's messages go to the micro (`0x110`, `0x100`), and the micro sends to the Sitara (`0x030`, `0x130`, `0x011`, `0x201`).

## 4. Integrity and freshness

Receiver rules, in order: DLC → CRC → counter → payload validation → timeout bookkeeping.

* Counter: duplicate → drop; forward gap ≤ 10 → accept and count the lost frames; anything else → old/out-of-order, dropped; three consecutive consistent old-looking frames mean a peer restart and the counter re-synchronises. After an RX timeout the counter is not trusted.
* Payload validation: enum range, reserved bytes/bits zero, A4/A5 range. This only checks the frame is well formed; it does not judge command parameters (a reset with a bad target mask is answered `REJECTED_INVALID`, not dropped).
* Only accepted frames refresh a timeout: 50 ms for status/data, 300 ms for heartbeats. More than 20 drops/s on an ID, or an RX queue overflow, raises "link degraded": F12 on the Sitara; on the micro, lamp on and monitor ready withdrawn (`0x030` bit5). More than 3 bus-offs in 10 s also raises F12 (the bus-off recovery itself is platform code and is a stated assumption).

Sample age keeps the micro's comparison aligned in time:

* Sent: `0x110` and `0x130` carry the value's age in ms (251-255 = invalid).
* Used: the receiver computes `effective_age = stamped + A10 + (now − rx_time)`, rejects anything over 20 ms (never compared, never a wider tolerance), and compares with its own sample from that long ago, from a 32-entry ring.
* Guaranteed by the transport: the formula cannot see delay before reception, so any age-carrying frame that cannot finish within A10 = 2 ms of its stamp is discarded, not delivered late. The micro enforces this with FDCAN TX cancel; on Linux it is an assumption until the adapter or HIL bounds it (Q-2).

[Checked by](requirement_matrix.md): REQ-CAN-004, 005, 006, 009, 011 · REQ-AGE-001, 002, 003, 004

## 5. Reset handshake

```mermaid
sequenceDiagram
    participant S as Sitara
    participant M as Micro
    loop every 10 ms, max 500 ms
        S->>M: 0x300 reset(request ID, mask, boot ID)
    end
    M->>M: new (boot ID, request ID)? evaluate once, store result
    M-->>S: 0x030 echoes request ID + boot ID + APPLIED / REJECTED_*
    S->>M: repeat 0x300 (lost reply)
    M-->>S: duplicate: stored result, not re-evaluated
```

The Sitara sends `0x300` every 10 ms (max. 500 ms) until `0x030` echoes both its request ID and its boot ID with a final result: `APPLIED`, `REJECTED_NOT_HEALTHY` (nothing reset, all-or-nothing) or `REJECTED_INVALID`. The handshake is idempotent and its result is observable. The micro keeps one record `(boot ID, request ID, result)`; a request matching it is a duplicate and gets the stored result without re-evaluation. Only a *newer* Sitara boot ID (from `0x200` or `0x300`, mod-256 window) starts a new session, so a restarted Sitara that reuses request ID 1 is evaluated afresh whichever of `0x200`/`0x300` arrives first.

[Checked by](requirement_matrix.md): REQ-CAN-007, 010, 012

## 6. The Sitara task that handles CAN between the micro and the control algorithm

`CommsRouter` (receive) and `SitaraApp` (transmit) run in the 1 ms cycle:

1. RX: run the receiver rules per ID; expose a `MicroView` (status fresh, heartbeat fresh, ready, divergence fault, e-stop seen).
2. The state machine consumes `MicroView` together with the algorithm's outputs; the CMM consumes the algorithm's reference (delayed by D = 2 cycles, the one place that alignment lives) and the drive's current.
3. TX: after the algorithm runs, send the periodic frames; `0x020` also goes out immediately on any change; `0x010` repeats while FAULT/SAFE_STOP.

Transmit priority: emergency/status-change frames take a separate higher-priority path; routine frames carry latest-value data, so the routine queue is bounded (4) and drops the oldest (`TxQueue`, tested). On the micro the FDCAN runs in Tx-queue (priority) mode. Not shipped: the SocketCAN runner with `SO_PRIORITY` and the FDCAN driver; the portable policy is.

If a threaded runner is delivered: latest-value data through a triple buffer (coherent snapshot, bounded read, freshness limit), events through a bounded SPSC ring that never overwrites (spec §8.2).

[Checked by](requirement_matrix.md): REQ-THR-001

## 7. Open questions

Q-1 (what current quantity the drive reports and how to convert it), Q-2 (real CAN latencies and control period), Q-3 (feedback latency), Q-6/Q-10 (drive watchdog, status word).

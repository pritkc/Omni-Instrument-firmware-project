# Code tour

For: reviewing the code in about 20 minutes. Read in this order; each step names what to look at.

## Sitara (state machine around the control algorithm)

1. [`api_types.hpp`](../sitara/core/include/api_types.hpp#L10): the three API structs (≤ 6 bytes, `static_assert`) and `IControlAlgorithm`, the only seam to the existing algorithm.
2. [`SitaraApp::cycle`](../sitara/core/src/SitaraApp.cpp#L120): one 1 ms cycle in four steps: CMM (with the 2-cycle S4 alignment), state machine, algorithm, transmit. Everything else hangs off this function.
3. [`StateMachine::step`](../sitara/core/src/StateMachine.cpp#L329), then [`evaluateConditions`](../sitara/core/src/StateMachine.cpp#L100) (which faults are active this cycle), [`updateState`](../sitara/core/src/StateMachine.cpp#L240) (transitions) and [`buildCommand`](../sitara/core/src/StateMachine.cpp#L293) (rate limits and the fault-stop override).
4. [`FaultManager.cpp`](../sitara/core/src/FaultManager.cpp#L9): the F1-F14 → response table, and the "most severe wins" rule in `response()`.
5. [`CommsRouter::onCanFrame`](../sitara/core/src/CommsRouter.cpp#L13): receive side of the CAN task; turns accepted frames into the `MicroView` the state machine reads.

## CAN protocol (shared)

6. [`protocol.hpp`](../common/include/protocol.hpp#L33): frame layout, message structs per ID, and explicit little-endian `pack`/`unpack`.
7. [`RxChannel::onFrame`](../common/src/rx_channel.cpp#L25): the receiver rules in order (DLC, CRC, counter, payload, timeout).

## Micro (independent monitor)

8. [`MicroApp::task10ms`](../micro/core/src/MicroApp.cpp#L216): decode queued frames, run both monitors on age-aligned samples, drive the lamp, send status.
9. [`DivergenceMonitor::update`](../micro/core/src/DivergenceMonitor.cpp#L27) and [`tolerance`](../micro/core/src/DivergenceMonitor.cpp#L10): Healthy → Suspect → Fault with the two timers; the tolerance uses the smaller magnitude.
10. [`SampleRing::lookup`](../micro/core/src/SampleRing.cpp#L14): returns the micro's own sample from `effective_age` ago.

## Supplied header

11. [`CurrentMismatchMonitor::update`](../common/src/CurrentMismatchMonitor.cpp#L99): the supplied class, completed; the public interface is unchanged ([review](header_review.md)).

## Tests

12. [`SilRig.hpp`](../tests/sil/SilRig.hpp): one SIL bench wiring the real Sitara and micro code to the simulated bus, drive and sensors with a 1 ms tick. Then any scenario, e.g. [`SIL_033`](../tests/sil/test_sil_state_machine.cpp#L279).

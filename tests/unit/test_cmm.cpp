// CurrentMismatchMonitor, spec §5. REQ-CMM-001..012. Each test asserts the
// observable outputs (state, lamp, fault flags, one-shot message, shutdown).

#include "CurrentMismatchMonitor.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace {

// Drives the monitor one millisecond per update. `t` is the time of the NEXT
// update, so the update that entered a state ran at `t - 1`.
class CmmRig {
public:
    explicit CmmRig(uint32_t start_ms = 0) : t(start_ms)
    {
        in.target_current_amps = 10.0F;
        in.control_algorithm_current_amps = 10.0F;
        in.motor_reported_current_amps = 10.0F;
        in.target_handler_fault_acknowledged = false;
        in.reset_fault_request = false;
        in.time_ms = start_ms;
    }

    void tick(uint32_t n = 1)
    {
        for (uint32_t i = 0; i < n; ++i) {
            in.time_ms = t;
            m.update(in);
            ++t;
        }
    }
    void mismatch(bool on) { in.motor_reported_current_amps = in.control_algorithm_current_amps + (on ? 5.0F : 0.0F); }
    FaultState state() const { return m.getOutputs().fault_state; }

    // Ticks until `s` is entered; returns the time of the update that entered it.
    uint32_t tickUntil(FaultState s, uint32_t limit = 5000)
    {
        for (uint32_t i = 0; i < limit && state() != s; ++i) {
            tick();
        }
        EXPECT_EQ(state(), s);
        return t - 1U;
    }

    // Takes the monitor into WaitingForAcknowledgement; returns the entry time.
    uint32_t enterWaiting()
    {
        mismatch(true);
        tickUntil(FaultState::CurrentMismatchDetected);
        tick();
        EXPECT_EQ(state(), FaultState::FaultReported);
        tick();
        EXPECT_EQ(state(), FaultState::WaitingForAcknowledgement);
        return t - 1U;
    }

    void pulseAck()
    {
        in.target_handler_fault_acknowledged = false;
        tick();
        in.target_handler_fault_acknowledged = true;
        tick();
    }

    CurrentMismatchMonitor m;
    CurrentMonitorInputs in{};
    uint32_t t;
};

TEST(Cmm, REQ_CMM_001_StartsNormalWithEverythingOff)
{
    CmmRig r;
    const CurrentMonitorOutputs o = r.m.getOutputs();
    EXPECT_EQ(o.fault_state, FaultState::Normal);
    EXPECT_FALSE(o.fault_indicator_lamp_on);
    EXPECT_FALSE(o.current_mismatch_fault_active);
    EXPECT_FALSE(o.fault_message_request);
    EXPECT_EQ(o.shutdown_command, ShutdownCommand::None);
}

TEST(Cmm, REQ_CMM_003_ThresholdIsStrictlyGreaterThanTwoAmps)
{
    CmmRig r;
    r.in.motor_reported_current_amps = 12.0F; // exactly 2.0 A apart: not a mismatch
    r.tick(300);
    EXPECT_EQ(r.state(), FaultState::Normal);

    r.in.motor_reported_current_amps = 12.01F;
    r.tickUntil(FaultState::CurrentMismatchDetected, 200);
}

TEST(Cmm, REQ_CMM_003_DisagreementIsEvaluatedWithNoGatingOnTheTarget)
{
    // Zero commanded current does not suppress detection (spec §5.3, H11).
    CmmRig r;
    r.in.target_current_amps = 0.0F;
    r.in.control_algorithm_current_amps = 0.0F;
    r.in.motor_reported_current_amps = 8.0F;
    r.tickUntil(FaultState::CurrentMismatchDetected, 200);
}

TEST(Cmm, REQ_CMM_004_DebounceNeedsOneHundredMillisecondsHeld)
{
    CmmRig r;
    r.mismatch(true);
    r.tick(100); // updates at t = 0..99: abnormal held for 99 ms
    EXPECT_EQ(r.state(), FaultState::Normal);
    r.tick(); // update at t = 100
    EXPECT_EQ(r.state(), FaultState::CurrentMismatchDetected);
}

TEST(Cmm, REQ_CMM_004_DebounceRestartsWhenTheConditionClears)
{
    CmmRig r;
    r.mismatch(true);
    r.tick(99);
    r.mismatch(false);
    r.tick();
    r.mismatch(true);
    r.tick(100); // a fresh 99 ms held: still below the debounce
    EXPECT_EQ(r.state(), FaultState::Normal);
    r.tick();
    EXPECT_EQ(r.state(), FaultState::CurrentMismatchDetected);
}

TEST(Cmm, REQ_CMM_005_DetectedReportedWaitingOneUpdateEachWithOneShotMessage)
{
    CmmRig r;
    r.mismatch(true);
    r.tickUntil(FaultState::CurrentMismatchDetected);
    CurrentMonitorOutputs o = r.m.getOutputs();
    EXPECT_TRUE(o.fault_indicator_lamp_on);
    EXPECT_TRUE(o.current_mismatch_fault_active);
    EXPECT_FALSE(o.fault_message_request);
    EXPECT_EQ(o.shutdown_command, ShutdownCommand::None);

    r.tick();
    o = r.m.getOutputs();
    EXPECT_EQ(o.fault_state, FaultState::FaultReported);
    EXPECT_TRUE(o.fault_message_request) << "true for exactly this update";
    EXPECT_TRUE(o.current_mismatch_fault_active);

    r.tick();
    o = r.m.getOutputs();
    EXPECT_EQ(o.fault_state, FaultState::WaitingForAcknowledgement);
    EXPECT_FALSE(o.fault_message_request);
    EXPECT_TRUE(o.fault_indicator_lamp_on);
    EXPECT_TRUE(o.current_mismatch_fault_active);
    EXPECT_EQ(o.shutdown_command, ShutdownCommand::None);
}

TEST(Cmm, REQ_CMM_002_InvalidInputsAreAbnormalInEveryState)
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    for (const float bad : {nan, inf, -inf, 300.5F, -300.5F}) {
        for (int which = 0; which < 3; ++which) {
            CmmRig r;
            float* field = which == 0   ? &r.in.target_current_amps
                           : which == 1 ? &r.in.control_algorithm_current_amps
                                        : &r.in.motor_reported_current_amps;
            *field = bad;
            // Keep algorithm and drive equal so only the invalid value can trip it.
            if (which == 1) {
                r.in.motor_reported_current_amps = bad;
            }
            r.tickUntil(FaultState::CurrentMismatchDetected, 300);
        }
    }
}

TEST(Cmm, REQ_CMM_002_ExactlyFullScaleIsValid)
{
    CmmRig r;
    r.in.target_current_amps = 300.0F;
    r.in.control_algorithm_current_amps = 300.0F;
    r.in.motor_reported_current_amps = 300.0F;
    r.tick(300);
    EXPECT_EQ(r.state(), FaultState::Normal);
}

TEST(Cmm, REQ_CMM_007_NoAcknowledgementWithinFiveHundredMillisecondsLatchesShutdown)
{
    CmmRig r;
    const uint32_t entry = r.enterWaiting();
    r.tick(499); // updates at entry+1 .. entry+499
    EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement);
    r.tick();    // entry + 500
    EXPECT_EQ(r.t - 1U, entry + 500U);
    const CurrentMonitorOutputs o = r.m.getOutputs();
    EXPECT_EQ(o.fault_state, FaultState::ShutdownLatched);
    EXPECT_EQ(o.shutdown_command, ShutdownCommand::RequestShutdown);
    EXPECT_TRUE(o.fault_indicator_lamp_on);
    EXPECT_TRUE(o.current_mismatch_fault_active);
}

TEST(Cmm, REQ_CMM_006_StaleAcknowledgementIsIgnored)
{
    CmmRig r;
    r.in.target_handler_fault_acknowledged = true; // already high before Waiting
    r.enterWaiting();
    r.mismatch(false);
    r.tick(600);
    EXPECT_EQ(r.state(), FaultState::ShutdownLatched) << "an ack that was high on entry never counts";
}

TEST(Cmm, REQ_CMM_006_AcknowledgementThatDropsAndRisesAgainCounts)
{
    CmmRig r;
    r.in.target_handler_fault_acknowledged = true;
    r.enterWaiting();
    r.mismatch(false);
    r.tick(50);
    r.pulseAck(); // false -> true edge
    r.tick(150);
    EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement);
    r.in.reset_fault_request = true;
    r.tick();
    EXPECT_EQ(r.state(), FaultState::Normal);
}

TEST(Cmm, REQ_CMM_009_ResetReturnsToNormalOnlyWhenAcknowledgedAndHealthy)
{
    CmmRig r;
    r.enterWaiting();
    r.mismatch(false);

    // Healthy but not acknowledged: the reset request is ignored.
    r.in.reset_fault_request = true;
    r.tick(50);
    EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement);
    r.in.reset_fault_request = false;

    // Acknowledged, healthy for 100 ms (not yet): ignored.
    r.pulseAck();
    r.in.reset_fault_request = true;
    r.tick();
    EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement);
    r.in.reset_fault_request = false;

    // Healthy long enough: accepted.
    r.tick(60);
    r.in.reset_fault_request = true;
    r.tick();
    const CurrentMonitorOutputs o = r.m.getOutputs();
    EXPECT_EQ(o.fault_state, FaultState::Normal);
    EXPECT_FALSE(o.fault_indicator_lamp_on);
    EXPECT_FALSE(o.current_mismatch_fault_active);
    EXPECT_FALSE(o.fault_message_request);
    EXPECT_EQ(o.shutdown_command, ShutdownCommand::None);
}

TEST(Cmm, REQ_CMM_009_ResetIsIgnoredWhileStillMismatching)
{
    CmmRig r;
    r.enterWaiting(); // mismatch stays on
    r.pulseAck();
    r.in.reset_fault_request = true;
    r.tick(100);
    EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement);
}

TEST(Cmm, REQ_CMM_009_ResetHasNoEffectInOtherStates)
{
    CmmRig r;
    r.in.reset_fault_request = true;
    r.tick(10);
    EXPECT_EQ(r.state(), FaultState::Normal);
    r.mismatch(true);
    r.tickUntil(FaultState::CurrentMismatchDetected);
    r.tick();
    EXPECT_EQ(r.state(), FaultState::FaultReported) << "a reset request cannot short-circuit the sequence";
}

TEST(Cmm, REQ_CMM_008_NotRecoveredByTheResolveDeadlineLatchesShutdown)
{
    CmmRig r;
    r.enterWaiting(); // mismatch persists
    r.pulseAck();
    const uint32_t ack_time = r.t - 1U;
    r.tick(499); // updates at ack_time + 1 .. ack_time + 499
    EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement);
    r.tick();
    EXPECT_EQ(r.t - 1U, ack_time + 500U);
    EXPECT_EQ(r.state(), FaultState::ShutdownLatched);
}

TEST(Cmm, REQ_CMM_011_HealthyForExactlyOneHundredMsAtTheDeadlineCountsAsRecovered)
{
    CmmRig r;
    r.enterWaiting();
    r.pulseAck();
    const uint32_t ack_time = r.t - 1U;
    // Abnormal through ack_time + 399, healthy from ack_time + 400.
    while (r.t < ack_time + 400U) {
        r.tick();
    }
    r.mismatch(false);
    while (r.t <= ack_time + 500U) {
        r.tick(); // last update runs at ack_time + 500: healthy for exactly 100 ms
    }
    EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement) << "rule 5 must not fire at exactly 100 ms";

    // Reset is now accepted.
    r.in.reset_fault_request = true;
    r.tick();
    EXPECT_EQ(r.state(), FaultState::Normal);
}

TEST(Cmm, REQ_CMM_011_HealthyForNinetyNineMsAtTheDeadlineLatchesShutdown)
{
    CmmRig r;
    r.enterWaiting();
    r.pulseAck();
    const uint32_t ack_time = r.t - 1U;
    while (r.t < ack_time + 401U) {
        r.tick();
    }
    r.mismatch(false); // healthy from ack_time + 401
    while (r.t <= ack_time + 500U) {
        r.tick();
    }
    EXPECT_EQ(r.state(), FaultState::ShutdownLatched);
}

TEST(Cmm, REQ_CMM_008_RelapseAfterTheDeadlineLatchesShutdown)
{
    CmmRig r;
    r.enterWaiting();
    r.mismatch(false);
    r.pulseAck();
    const uint32_t ack_time = r.t - 1U;
    while (r.t <= ack_time + 520U) {
        r.tick(); // recovered, past the deadline, no reset sent
    }
    EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement);
    r.mismatch(true); // one abnormal update
    r.tick();
    EXPECT_EQ(r.state(), FaultState::ShutdownLatched);
}

TEST(Cmm, REQ_CMM_008_RelapseBeforeTheDeadlineIsTolerated)
{
    CmmRig r;
    r.enterWaiting();
    r.mismatch(false);
    r.pulseAck();
    r.tick(100);
    r.mismatch(true);
    r.tick(5);
    r.mismatch(false);
    r.tick(250); // healthy again for well over 100 ms before the deadline
    EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement);
}

TEST(Cmm, REQ_CMM_011_AcknowledgementInTheSameUpdateAsExpiryStillShutsDown)
{
    CmmRig r;
    const uint32_t entry = r.enterWaiting();
    r.mismatch(false);
    // Ack is low until the update at entry + 500, where it rises.
    while (r.t < entry + 500U) {
        r.tick();
    }
    r.in.target_handler_fault_acknowledged = true;
    r.tick();
    EXPECT_EQ(r.t - 1U, entry + 500U);
    EXPECT_EQ(r.state(), FaultState::ShutdownLatched);
}

TEST(Cmm, REQ_CMM_010_ShutdownLatchedIsPermanentUntilANewObject)
{
    CmmRig r;
    r.enterWaiting();
    r.tickUntil(FaultState::ShutdownLatched);
    r.mismatch(false);
    r.in.target_handler_fault_acknowledged = true;
    r.in.reset_fault_request = true;
    r.tick(2000);
    CurrentMonitorOutputs o = r.m.getOutputs();
    EXPECT_EQ(o.fault_state, FaultState::ShutdownLatched);
    EXPECT_EQ(o.shutdown_command, ShutdownCommand::RequestShutdown);
    EXPECT_TRUE(o.fault_indicator_lamp_on);

    // Only constructing a new object (a restart) leaves the state.
    CurrentMismatchMonitor fresh;
    o = fresh.getOutputs();
    EXPECT_EQ(o.fault_state, FaultState::Normal);
    EXPECT_EQ(o.shutdown_command, ShutdownCommand::None);
}

// ---- REQ-CMM-012: elapsed times survive the 2^32 ms wrap ---------------------------

class CmmWrapTest : public ::testing::TestWithParam<uint32_t> {};

TEST_P(CmmWrapTest, REQ_CMM_012_DebounceAckWaitAndResolveWaitAreWrapSafe)
{
    // The counter wraps inside the debounce (offset 50), the ack wait (offset 300)
    // or the resolve wait (offset 450) of a run that starts `offset` ms before 2^32.
    const uint32_t start = 0U - GetParam();

    // (a) debounce + missing acknowledgement -> shutdown, same timing as without a wrap.
    {
        CmmRig r(start);
        r.mismatch(true);
        r.tick(100);
        EXPECT_EQ(r.state(), FaultState::Normal);
        r.tick();
        EXPECT_EQ(r.state(), FaultState::CurrentMismatchDetected);
        r.tick(2);
        EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement);
        const uint32_t entry = r.t - 1U;
        r.tick(499);
        EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement);
        r.tick();
        EXPECT_EQ(r.t - 1U, entry + 500U);
        EXPECT_EQ(r.state(), FaultState::ShutdownLatched);
    }

    // (b) acknowledged, recovered, reset -> Normal; and the deadline is exact.
    {
        CmmRig r(start);
        r.enterWaiting();
        r.mismatch(false);
        r.pulseAck();
        r.tick(150);
        r.in.reset_fault_request = true;
        r.tick();
        EXPECT_EQ(r.state(), FaultState::Normal);
    }
    {
        CmmRig r(start);
        r.enterWaiting();
        r.pulseAck();
        const uint32_t ack_time = r.t - 1U;
        while ((r.t - ack_time) < 500U) {
            r.tick();
        }
        EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement);
        r.tick();
        EXPECT_EQ(r.state(), FaultState::ShutdownLatched);
    }
}

INSTANTIATE_TEST_SUITE_P(WrapOffsets, CmmWrapTest, ::testing::Values(50U, 300U, 450U));

TEST(Cmm, REQ_CMM_006_ASecondRisingEdgeAfterAcknowledgementIsIgnored)
{
    CmmRig r;
    r.enterWaiting();
    r.mismatch(false);
    r.pulseAck();
    r.pulseAck(); // another false -> true edge: already acknowledged, nothing changes
    r.tick(120);
    EXPECT_EQ(r.state(), FaultState::WaitingForAcknowledgement);
    r.in.reset_fault_request = true;
    r.tick();
    EXPECT_EQ(r.state(), FaultState::Normal);
}

} // namespace

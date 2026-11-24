// SIL scenarios for the CurrentMismatchMonitor inside the full stack (spec §5).

#include "SilRig.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace {

using namespace omni;
using can::SmState;
using sitara::FaultId;

FaultState cmmState(const sil::SilRig& r) { return r.sitara->cmm().getOutputs().fault_state; }

// REQ-CMM-005..009: mismatch -> lamp -> ack edge -> healthy -> reset -> Normal, and the
// state machine recovers.
TEST(SilCmm, SIL_007_MismatchLampAckHealthyResetNormal)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(20.0F));
    rig.algo.setFeedbackOffsetA(5.0F); // the drive reports 5 A more than the reference

    ASSERT_TRUE(rig.runUntil([&] { return cmmState(rig) == FaultState::CurrentMismatchDetected; }, 300));
    EXPECT_TRUE(rig.sitara->cmm().getOutputs().fault_indicator_lamp_on);
    // The protective response does not wait for the acknowledgement.
    rig.run(2);
    EXPECT_EQ(rig.sitara->state(), SmState::Fault);
    EXPECT_TRUE(rig.faultLatched(FaultId::F5_CurrentMismatch));
    EXPECT_EQ(rig.sitara->lastSmOutputs().response, sitara::Response::ImmediateDisable);

    ASSERT_TRUE(rig.runUntil([&] { return cmmState(rig) == FaultState::WaitingForAcknowledgement; }, 20));
    // Acknowledgement rising edge from the Target Handler.
    rig.sitara->setTargetHandlerAck(false);
    rig.run(2);
    rig.sitara->setTargetHandlerAck(true);
    rig.run(2);
    EXPECT_EQ(cmmState(rig), FaultState::WaitingForAcknowledgement);

    rig.algo.setFeedbackOffsetA(0.0F); // healthy again
    rig.run(150);
    EXPECT_EQ(cmmState(rig), FaultState::WaitingForAcknowledgement) << "no reset requested yet";
    rig.sitara->requestReset(rig.now);
    rig.run(5);
    EXPECT_EQ(cmmState(rig), FaultState::Normal);
    EXPECT_FALSE(rig.sitara->cmm().getOutputs().fault_indicator_lamp_on);

    // Conditions clear for 500 ms + reset -> the state machine returns to STANDBY.
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Standby; }, 1500));
    EXPECT_EQ(rig.sitara->stateMachine().latchedFaults() & sitara::faultBit(FaultId::F5_CurrentMismatch), 0);
}

// REQ-CMM-006/007: a stale acknowledgement is ignored; no acknowledgement in 500 ms
// -> ShutdownLatched -> SAFE_STOP.
TEST(SilCmm, SIL_008_StaleAckIgnoredNoAckWithin500msShutdownLatched)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(20.0F));
    rig.sitara->setTargetHandlerAck(true); // already high when the fault is raised: stale
    rig.algo.setFeedbackOffsetA(5.0F);

    ASSERT_TRUE(rig.runUntil([&] { return cmmState(rig) == FaultState::WaitingForAcknowledgement; }, 400));
    const uint32_t waiting_at = rig.ticks;
    rig.algo.setFeedbackOffsetA(0.0F); // even a recovered system cannot use a stale ack
    ASSERT_TRUE(rig.runUntil([&] { return cmmState(rig) == FaultState::ShutdownLatched; }, 700));
    EXPECT_NEAR(static_cast<double>(rig.ticks - waiting_at), 500.0, 3.0);
    EXPECT_EQ(rig.sitara->cmm().getOutputs().shutdown_command, ShutdownCommand::RequestShutdown);
    rig.run(5);
    EXPECT_EQ(rig.sitara->state(), SmState::SafeStop);
    EXPECT_TRUE(rig.faultLatched(FaultId::F8_CmmShutdown));

    // Latched for good: acknowledging and resetting later changes nothing.
    rig.sitara->setTargetHandlerAck(false);
    rig.run(2);
    rig.sitara->setTargetHandlerAck(true);
    rig.sitara->requestReset(rig.now);
    rig.run(1500);
    EXPECT_EQ(cmmState(rig), FaultState::ShutdownLatched);
    EXPECT_EQ(rig.sitara->state(), SmState::SafeStop);
}

// REQ-CMM-008: a relapse after the resolve deadline -> ShutdownLatched.
TEST(SilCmm, SIL_009_RelapseAfterResolveDeadlineShutdownLatched)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(20.0F));
    rig.algo.setFeedbackOffsetA(5.0F);
    ASSERT_TRUE(rig.runUntil([&] { return cmmState(rig) == FaultState::WaitingForAcknowledgement; }, 400));
    rig.sitara->setTargetHandlerAck(false);
    rig.run(2);
    rig.sitara->setTargetHandlerAck(true);
    rig.run(1);
    const uint32_t ack_at = rig.ticks;
    rig.algo.setFeedbackOffsetA(0.0F);

    // Recovered, deadline (ack + 500 ms) passed, no reset sent.
    rig.run(520);
    EXPECT_GE(rig.ticks - ack_at, 500U);
    EXPECT_EQ(cmmState(rig), FaultState::WaitingForAcknowledgement);

    rig.algo.setFeedbackOffsetA(5.0F); // relapse
    rig.run(6);
    rig.algo.setFeedbackOffsetA(0.0F);
    rig.run(3);
    EXPECT_EQ(cmmState(rig), FaultState::ShutdownLatched);
    rig.run(5);
    EXPECT_EQ(rig.sitara->state(), SmState::SafeStop);
}

// REQ-CMM-012: the same scenario gives the same timeline when the 2^32 ms wrap falls
// inside the debounce, the acknowledgement wait or the resolve wait.
struct CmmTimeline {
    uint32_t detected = 0;
    uint32_t waiting = 0;
    uint32_t outcome = 0;
    FaultState final_state = FaultState::Normal;
};

CmmTimeline runCmmFlow(uint32_t time_offset, bool acknowledge)
{
    sil::SilRig rig(time_offset);
    CmmTimeline t;
    if (!rig.toRunningTorque(20.0F)) {
        return t;
    }
    rig.run(50);
    rig.algo.setFeedbackOffsetA(5.0F);
    const uint32_t injected = rig.ticks;
    rig.runUntil([&] { return cmmState(rig) == FaultState::CurrentMismatchDetected; }, 400);
    t.detected = rig.ticks - injected;
    rig.runUntil([&] { return cmmState(rig) == FaultState::WaitingForAcknowledgement; }, 20);
    t.waiting = rig.ticks - injected;
    if (acknowledge) {
        rig.sitara->setTargetHandlerAck(false);
        rig.run(2);
        rig.sitara->setTargetHandlerAck(true);
        rig.run(2);
        rig.algo.setFeedbackOffsetA(0.0F);
        rig.run(150);
        rig.sitara->requestReset(rig.now);
        rig.runUntil([&] { return cmmState(rig) == FaultState::Normal; }, 20);
    } else {
        rig.runUntil([&] { return cmmState(rig) == FaultState::ShutdownLatched; }, 700);
    }
    t.outcome = rig.ticks - injected;
    t.final_state = cmmState(rig);
    return t;
}

TEST(SilCmm, SIL_024_TimeWrapDuringDebounceAckWaitAndResolveWait)
{
    // Learn where the injection happens, so the wrap can be placed relative to it.
    uint32_t probe_ticks = 0;
    {
        sil::SilRig probe;
        ASSERT_TRUE(probe.toRunningTorque(20.0F));
        probe.run(50);
        probe_ticks = probe.ticks;
    }
    for (const bool acknowledge : {false, true}) {
        const CmmTimeline reference = runCmmFlow(0, acknowledge);
        ASSERT_NE(reference.detected, 0U);
        for (const uint32_t wrap_after_injection : {50U, 300U, 450U}) {
            // 2^32 is reached `wrap_after_injection` ms after the fault is injected.
            const uint32_t offset = 0U - (probe_ticks + wrap_after_injection);
            const CmmTimeline t = runCmmFlow(offset, acknowledge);
            EXPECT_EQ(t.detected, reference.detected) << "wrap +" << wrap_after_injection << " ack=" << acknowledge;
            EXPECT_EQ(t.waiting, reference.waiting) << "wrap +" << wrap_after_injection << " ack=" << acknowledge;
            EXPECT_EQ(t.outcome, reference.outcome) << "wrap +" << wrap_after_injection << " ack=" << acknowledge;
            EXPECT_EQ(t.final_state, reference.final_state) << "wrap +" << wrap_after_injection << " ack=" << acknowledge;
        }
        EXPECT_EQ(reference.final_state, acknowledge ? FaultState::Normal : FaultState::ShutdownLatched);
    }
}

} // namespace

// SIL scenarios for the CAN receiver rules, the reset handshake and the transport
// contract (spec §3, §4).

#include "SilRig.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace {

using namespace omni;
using can::DropReason;
using can::SmState;
using micro::MonitorState;
using sitara::FaultId;

constexpr uint16_t ACT = can::ID_DRIVE_ACTUALS;

// REQ-CAN-004: a CRC error is dropped and counted; one lost frame causes no false fault.
TEST(SilCan, SIL_014_CrcErrorFrameDroppedAndCounted)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(20.0F));
    const uint32_t accepted = rig.micro.channel(ACT).acceptedCount();
    rig.bus.corruptNext(sim::Node::Sitara, ACT, 1);
    rig.run(200);
    EXPECT_EQ(rig.micro.channel(ACT).dropCount(DropReason::BadCrc), 1U);
    EXPECT_GE(rig.micro.channel(ACT).acceptedCount(), accepted + 15U) << "the stream continues";
    EXPECT_EQ(rig.sitara->state(), SmState::Running);
    EXPECT_EQ(rig.micro.currentMonitor().state(), MonitorState::Healthy);
}

// REQ-CAN-003: the same frame bytes under another ID fail the CRC.
TEST(SilCan, SIL_015_FrameUnderWrongIdRejected)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.bootToStandby());
    can::DriveActuals da;
    da.current_cA = 1000;
    can::Frame f = can::encodeFrame(ACT, can::pack(da), 7); // CRC computed for 0x110
    f.id = can::ID_TARGET;                                  // ...but sent as 0x100
    rig.bus.inject(sim::Node::Micro, f, rig.now);
    rig.run(20);
    EXPECT_EQ(rig.micro.channel(can::ID_TARGET).dropCount(DropReason::BadCrc), 1U);
    EXPECT_EQ(rig.micro.channel(ACT).dropCount(DropReason::BadCrc), 0U);
}

// REQ-CAN-004: duplicates are dropped.
TEST(SilCan, SIL_016_DuplicateFrameDropped)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(20.0F));
    rig.bus.duplicateNext(sim::Node::Sitara, ACT, 1);
    rig.run(100);
    EXPECT_EQ(rig.micro.channel(ACT).dropCount(DropReason::Duplicate), 1U);
    EXPECT_EQ(rig.micro.currentMonitor().state(), MonitorState::Healthy);
}

// REQ-CAN-004: a counter gap counts the missing frames as lost.
TEST(SilCan, SIL_017_CounterGapCountedAsLostFrames)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(20.0F));
    const uint32_t before = rig.micro.channel(ACT).lostCount();
    rig.bus.dropNextId(sim::Node::Sitara, ACT, 2);
    rig.run(100);
    EXPECT_EQ(rig.micro.channel(ACT).lostCount() - before, 2U);
    EXPECT_EQ(rig.micro.channel(ACT).dropCount(DropReason::OutOfOrder), 0U) << "a gap is not an old frame";
    EXPECT_EQ(rig.sitara->state(), SmState::Running);
}

// REQ-CAN-006: after a Sitara restart the counters restart; the receivers resynchronise.
TEST(SilCan, SIL_018_PeerRestartCounterResync)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.bootToStandby());
    rig.run(3000); // counters well away from 0
    const uint32_t accepted = rig.micro.channel(ACT).acceptedCount();

    rig.restartSitara(2); // new boot ID, counters back to 0
    EXPECT_EQ(rig.sitara->state(), SmState::Init);
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Standby; }, 3000));
    rig.run(500);
    EXPECT_GE(rig.micro.channel(ACT).dropCount(DropReason::OutOfOrder), 3U) << "old-looking frames dropped...";
    EXPECT_GE(rig.micro.channel(ACT).acceptedCount(), accepted + 30U) << "...then re-synchronised";
    EXPECT_GE(rig.micro.channel(can::ID_HEARTBEAT_SITARA).acceptedCount(), 3U);
    EXPECT_FALSE(rig.micro.currentMonitor().inFault());
    EXPECT_FALSE(rig.micro.lampRequested());
    EXPECT_EQ(rig.micro.olderSessionDrops(), 0U);
}

// REQ-CAN-007: a reset is APPLIED only when it has actually been carried out.
TEST(SilCan, SIL_019_ResetApplied)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    rig.sensor_scale_current = 0.5F;
    ASSERT_TRUE(rig.runUntil([&] { return rig.micro.currentMonitor().inFault(); }, 400));
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Fault; }, 50));
    rig.sensor_scale_current = 1.0F; // the cause is gone
    rig.run(600);                    // valid and agreeing for >= 500 ms
    ASSERT_TRUE(rig.micro.currentMonitor().inFault()) << "still latched until a reset";

    rig.sitara->requestReset(rig.now);
    ASSERT_TRUE(rig.runUntil([&] { return !rig.sitara->microReset().active; }, 600));
    EXPECT_EQ(rig.sitara->microReset().result, can::RESET_APPLIED);
    EXPECT_EQ(rig.micro.currentMonitor().state(), MonitorState::Healthy) << "APPLIED means it was carried out";
    EXPECT_EQ(rig.micro.resetEvaluations(), 1U);
    EXPECT_EQ(rig.micro.lastResetResult(), can::RESET_APPLIED);

    // The Sitara recovers once the micro's flags are clear for 500 ms.
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Standby; }, 2000));
    EXPECT_EQ(rig.sitara->stateMachine().latchedFaults(), 0U);
    EXPECT_TRUE(rig.runUntil([&] { return rig.micro.monitorReady(); }, 500));
    EXPECT_FALSE(rig.micro.lampRequested());
}

// REQ-CAN-007: all or nothing - if any targeted monitor is not healthy, nothing is reset.
TEST(SilCan, SIL_020_ResetRejectedNotHealthyNothingReset)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningSpeed(2000.0F));
    rig.sensor_scale_current = 0.5F;
    rig.sensor_scale_speed = 0.5F;
    ASSERT_TRUE(rig.runUntil([&] { return rig.micro.currentMonitor().inFault() && rig.micro.speedMonitor().inFault(); }, 500));

    rig.sensor_scale_current = 1.0F; // only the current cause is gone
    rig.run(600);
    ASSERT_GT(static_cast<double>(rig.model.speedRpm()), 500.0) << "the speed divergence persists";

    rig.sitara->requestReset(rig.now);
    ASSERT_TRUE(rig.runUntil([&] { return !rig.sitara->microReset().active; }, 600));
    EXPECT_EQ(rig.sitara->microReset().result, can::RESET_REJECTED_NOT_HEALTHY);
    EXPECT_TRUE(rig.micro.currentMonitor().inFault()) << "the recovered monitor was NOT reset either";
    EXPECT_TRUE(rig.micro.speedMonitor().inFault());
    EXPECT_EQ(rig.sitara->state(), SmState::Fault);
}

// REQ-CAN-007: a repeated request returns the stored result and is not evaluated again.
TEST(SilCan, SIL_021_RepeatedResetRequestReturnsStoredResult)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.bootToStandby());
    const uint8_t boot = rig.sitara->bootId();
    rig.sitara->sendResetRequest(9, 0x03, boot, rig.now);
    rig.run(30);
    EXPECT_EQ(rig.micro.lastResetResult(), can::RESET_APPLIED);
    EXPECT_EQ(rig.micro.resetEvaluations(), 1U);

    for (int i = 0; i < 5; ++i) { // the Sitara keeps repeating every 10 ms until it sees the result
        rig.sitara->sendResetRequest(9, 0x03, boot, rig.now);
        rig.run(10);
    }
    EXPECT_EQ(rig.micro.resetEvaluations(), 1U) << "duplicates are answered, not re-evaluated";
    EXPECT_EQ(rig.micro.lastResetResult(), can::RESET_APPLIED);
    EXPECT_EQ(rig.sitara->router().lastStatus().last_reset_id, 9U);
    EXPECT_EQ(rig.sitara->router().lastStatus().last_reset_result, can::RESET_APPLIED);
}

// REQ-CAN-009: transport-invalid -> dropped, no result; bad target mask -> REJECTED_INVALID.
TEST(SilCan, SIL_025_TransportInvalidResetDroppedBadMaskRejectedInvalid)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.bootToStandby());
    const uint8_t boot = rig.sitara->bootId();

    // Reserved byte 4 non-zero: dropped, no answer.
    can::Payload bad = can::pack(can::ResetRequest{3, 0x03, boot});
    bad[4] = 1;
    rig.sitara->sendRaw(can::ID_RESET_REQUEST, bad, rig.now);
    rig.run(30);
    EXPECT_EQ(rig.micro.channel(can::ID_RESET_REQUEST).dropCount(DropReason::InvalidPayload), 1U);
    EXPECT_EQ(rig.micro.lastResetResult(), can::RESET_NONE);
    EXPECT_EQ(rig.micro.resetEvaluations(), 0U);
    // Request ID 0 is transport-invalid as well.
    rig.sitara->sendResetRequest(0, 0x03, boot, rig.now);
    rig.run(30);
    EXPECT_EQ(rig.micro.channel(can::ID_RESET_REQUEST).dropCount(DropReason::InvalidPayload), 2U);
    EXPECT_EQ(rig.micro.lastResetResult(), can::RESET_NONE);

    // Well-formed with an invalid mask: observable REJECTED_INVALID, nothing reset.
    rig.sitara->sendResetRequest(4, 0x00, boot, rig.now);
    rig.run(30);
    EXPECT_EQ(rig.micro.lastResetResult(), can::RESET_REJECTED_INVALID);
    EXPECT_EQ(rig.sitara->router().lastStatus().last_reset_id, 4U);
    rig.sitara->sendResetRequest(5, 0xFC, boot, rig.now);
    rig.run(30);
    EXPECT_EQ(rig.micro.lastResetResult(), can::RESET_REJECTED_INVALID);
    EXPECT_EQ(rig.sitara->router().lastStatus().last_reset_id, 5U);
    EXPECT_EQ(rig.micro.currentMonitor().state(), MonitorState::Healthy);
}

// REQ-CAN-010: a restarted Sitara reusing request ID 1, with 0x300 arriving before 0x200,
// is evaluated as a new request - never answered with the stale stored result.
TEST(SilCan, SIL_026_SitaraRestartReusingRequestIdIsEvaluatedAsNew)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    rig.sensor_scale_current = 0.5F;
    ASSERT_TRUE(rig.runUntil([&] { return rig.micro.currentMonitor().inFault(); }, 400));

    // Boot 1, request 1 while the monitor is not recovered -> REJECTED_NOT_HEALTHY.
    rig.sitara->sendResetRequest(1, 0x01, 1, rig.now);
    rig.run(30);
    ASSERT_EQ(rig.micro.lastResetResult(), can::RESET_REJECTED_NOT_HEALTHY);

    rig.sensor_scale_current = 1.0F;
    rig.run(600); // now recoverable

    // "Restart": boot ID 2, request ID 1 again, and no 0x200 with boot 2 has been seen yet.
    rig.sitara->sendResetRequest(1, 0x01, 2, rig.now);
    rig.run(30);
    EXPECT_EQ(rig.micro.lastResetResult(), can::RESET_APPLIED) << "evaluated as new, not the stale REJECTED result";
    EXPECT_EQ(rig.micro.resetEvaluations(), 2U);
    EXPECT_EQ(rig.sitara->router().lastStatus().sitara_boot_id, 2U);
    EXPECT_EQ(rig.micro.currentMonitor().state(), MonitorState::Healthy);

    // A request from the older boot 1 is dropped and counted; it cannot restart a session.
    const uint32_t drops_before = rig.micro.olderSessionDrops();
    rig.sitara->sendResetRequest(7, 0x01, 1, rig.now);
    rig.run(30);
    EXPECT_GT(rig.micro.olderSessionDrops(), drops_before) << "(this app still heartbeats as boot 1, also older now)";
    EXPECT_EQ(rig.micro.resetEvaluations(), 2U);
    EXPECT_EQ(rig.micro.lastResetResult(), can::RESET_APPLIED) << "the old-session request changed nothing";
}

// REQ-CAN-011: more than 3 bus-offs within 10 s -> F12 (controlled ramp).
TEST(SilCan, SIL_034_FourBusOffsWithinTenSecondsF12)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(30.0F));
    for (int i = 0; i < 3; ++i) {
        rig.sitara->onBusOff(rig.now);
        rig.run(500);
    }
    EXPECT_EQ(rig.sitara->state(), SmState::Running) << "three bus-offs are tolerated";
    EXPECT_FALSE(rig.faultLatched(FaultId::F12_LinkDegraded));

    rig.sitara->onBusOff(rig.now);
    rig.run(3);
    EXPECT_EQ(rig.sitara->state(), SmState::Fault);
    EXPECT_TRUE(rig.faultLatched(FaultId::F12_LinkDegraded));
    EXPECT_EQ(rig.sitara->lastSmOutputs().response, sitara::Response::ControlledRamp);
}

// REQ-AGE-004: an age-carrying frame delayed 30 ms is discarded by the transport, never
// accepted as fresh.
TEST(SilCan, SIL_035_AgeCarryingFrameDelayed30msNotAcceptedAsFresh)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(20.0F));
    rig.bus.setDelayMs(30);
    rig.run(60); // frames queued before the delay was set have been delivered
    const uint32_t accepted = rig.micro.channel(ACT).acceptedCount();
    rig.run(300);
    EXPECT_EQ(rig.micro.channel(ACT).acceptedCount(), accepted) << "no late frame was delivered";
    EXPECT_GT(rig.bus.discardedLate(), 20U);
    EXPECT_TRUE(rig.micro.channel(ACT).isStale(rig.now));
    // The gap is handled by the timeout, not by a wider tolerance.
    EXPECT_TRUE(rig.micro.currentMonitor().inFault());
    EXPECT_EQ(rig.micro.currentMonitor().reason(), micro::FaultReason::DataInvalid);
}

// REQ-CAN-012: request B -> heartbeat B -> repeated request B returns the original
// result without re-evaluation.
TEST(SilCan, SIL_036_RequestThenHeartbeatThenRepeatedRequestNoReEvaluation)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.bootToStandby());
    rig.sitara->setBootId(3); // "boot B"; its heartbeat (0x200, byte 4) follows the request
    rig.sitara->sendResetRequest(5, 0x01, 3, rig.now);
    rig.run(30);
    EXPECT_EQ(rig.micro.lastResetResult(), can::RESET_APPLIED);
    EXPECT_EQ(rig.micro.resetEvaluations(), 1U);

    rig.run(250); // heartbeat with boot B arrives (at least two of them)
    EXPECT_GE(rig.micro.channel(can::ID_HEARTBEAT_SITARA).acceptedCount(), 3U);
    EXPECT_EQ(rig.micro.lastResetResult(), can::RESET_APPLIED) << "a heartbeat never clears its own session's record";

    rig.sitara->sendResetRequest(5, 0x01, 3, rig.now); // the repeat
    rig.run(30);
    EXPECT_EQ(rig.micro.resetEvaluations(), 1U);
    EXPECT_EQ(rig.micro.lastResetResult(), can::RESET_APPLIED);
    EXPECT_EQ(rig.sitara->router().lastStatus().last_reset_id, 5U);
    EXPECT_EQ(rig.sitara->router().lastStatus().sitara_boot_id, 3U);
}

} // namespace

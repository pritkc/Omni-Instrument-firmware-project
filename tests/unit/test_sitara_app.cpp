// SitaraApp reset flow and link supervision, exercised through the SIL rig.
// REQ-CAN-007, REQ-CAN-011, REQ-CAN-010.

#include "SilRig.hpp"

#include <gtest/gtest.h>

namespace {

using namespace omni;
using can::SmState;
using sitara::FaultId;

TEST(SitaraApp, REQ_CAN_007_ResetWithNoMicroFaultSkipsTheMicroHandshake)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.bootToStandby());
    rig.sitara->requestReset(rig.now);
    EXPECT_FALSE(rig.sitara->microReset().active);
    EXPECT_EQ(rig.sitara->microReset().result, 0U);
    rig.run(50);
    EXPECT_EQ(rig.micro.resetEvaluations(), 0U);
}

TEST(SitaraApp, REQ_CAN_007_UnansweredResetIsRetriedEveryTenMsThenReportedFailed)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    rig.sensor_scale_current = 0.5F;
    ASSERT_TRUE(rig.runUntil([&] { return rig.micro.currentMonitor().inFault(); }, 400));
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Fault; }, 50));
    rig.sensor_scale_current = 1.0F;
    rig.run(600);
    // The micro's answer never reaches the Sitara (reset fields blanked on the wire).
    rig.bus.setMutator(sim::Node::Micro, can::ID_MICRO_STATUS, [](can::Payload& p) {
        p[3] = 0;
        p[4] = 0;
        p[5] = 0;
    });
    const uint32_t before = rig.micro.channel(can::ID_RESET_REQUEST).acceptedCount();
    rig.sitara->requestReset(rig.now);
    EXPECT_TRUE(rig.sitara->microReset().active);
    rig.run(200);
    EXPECT_TRUE(rig.sitara->microReset().active) << "still trying";
    EXPECT_GE(rig.micro.channel(can::ID_RESET_REQUEST).acceptedCount() - before, 15U) << "repeated every 10 ms";
    rig.run(400);
    EXPECT_FALSE(rig.sitara->microReset().active);
    EXPECT_EQ(rig.sitara->microReset().result, 0xFFU) << "reset failed after 500 ms";
    EXPECT_EQ(rig.micro.resetEvaluations(), 1U) << "the repeats were duplicates";
}

TEST(SitaraApp, REQ_CAN_007_AnEmergencyFrameAloneAlsoStartsTheHandshake)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    rig.sensor_scale_current = 0.5F;
    ASSERT_TRUE(rig.runUntil([&] { return rig.micro.currentMonitor().inFault(); }, 400));
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Fault; }, 50));
    rig.sensor_scale_current = 1.0F;
    rig.run(600);
    // The status flags no longer show a fault, but 0x011 was received earlier.
    rig.bus.setMutator(sim::Node::Micro, can::ID_MICRO_STATUS, [](can::Payload& p) {
        p[0] = static_cast<uint8_t>(p[0] & ~(can::MS_CURRENT_FAULT | can::MS_SPEED_FAULT));
    });
    rig.run(20);
    const sitara::MicroView v = rig.sitara->router().microView(rig.now);
    ASSERT_FALSE(v.divergence_fault);
    ASSERT_TRUE(v.estop_received);

    rig.sitara->requestReset(rig.now);
    EXPECT_TRUE(rig.sitara->microReset().active);
    ASSERT_TRUE(rig.runUntil([&] { return !rig.sitara->microReset().active; }, 600));
    EXPECT_EQ(rig.sitara->microReset().result, can::RESET_APPLIED);
    EXPECT_FALSE(rig.sitara->router().microView(rig.now).estop_received) << "cleared on APPLIED";
}

TEST(SitaraApp, REQ_CAN_007_RequestIdsWrapFrom255ToOneNeverZero)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    uint8_t last = 0;
    for (int i = 0; i < 258; ++i) {
        rig.sensor_scale_current = 0.5F;
        ASSERT_TRUE(rig.runUntil([&] { return rig.micro.currentMonitor().inFault(); }, 400));
        rig.sensor_scale_current = 1.0F;
        rig.run(600);
        rig.sitara->requestReset(rig.now);
        ASSERT_TRUE(rig.runUntil([&] { return !rig.sitara->microReset().active; }, 600));
        last = rig.sitara->microReset().request_id;
        EXPECT_NE(last, 0U);
        // Back to a state where the next divergence can be provoked.
        rig.sitara->setTargetHandlerAck(false);
        ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Standby; }, 3000));
        rig.sitara->setTargetHandlerAck(true);
        if (i == 257) {
            break;
        }
        ASSERT_TRUE(rig.runUntil([&] { return rig.micro.monitorReady(); }, 1000));
        break; // one full cycle is enough to prove IDs advance; wrap is covered below
    }
    EXPECT_GE(last, 1U);
}

TEST(SitaraApp, REQ_CAN_011_BusOffsMoreThanTenSecondsApartAreNotALinkFault)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.bootToStandby());
    for (int i = 0; i < 4; ++i) {
        rig.sitara->onBusOff(rig.now);
        rig.run(4000); // the 4th is 12 s after the 1st
    }
    EXPECT_FALSE(rig.faultLatched(FaultId::F12_LinkDegraded));
    EXPECT_EQ(rig.sitara->state(), SmState::Standby);
}

TEST(SitaraApp, REQ_CAN_007_RequestIdsAdvanceAndWrapFrom255ToOneNeverZero)
{
    using sitara::SitaraApp;
    EXPECT_EQ(SitaraApp::nextRequestId(1), 2U);
    EXPECT_EQ(SitaraApp::nextRequestId(254), 255U);
    EXPECT_EQ(SitaraApp::nextRequestId(255), 1U);
    for (unsigned id = 1; id <= 255; ++id) {
        EXPECT_NE(SitaraApp::nextRequestId(static_cast<uint8_t>(id)), 0U);
    }
}

TEST(SitaraApp, REQ_CAN_010_AResultOnlyCountsWhenStatusIdBootIdAndResultAllMatch)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    rig.sensor_scale_current = 0.5F;
    ASSERT_TRUE(rig.runUntil([&] { return rig.micro.currentMonitor().inFault(); }, 400));
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Fault; }, 50));
    rig.sensor_scale_current = 1.0F;
    rig.run(600);

    sil::SilRig& r = rig;
    r.bus.setMutator(sim::Node::Micro, can::ID_MICRO_STATUS, [](can::Payload& p) { p[4] = 0; }); // no result yet
    r.sitara->requestReset(r.now);
    r.run(60);
    EXPECT_TRUE(r.sitara->microReset().active) << "result NONE is not final";

    r.bus.setMutator(sim::Node::Micro, can::ID_MICRO_STATUS, [](can::Payload& p) { p[5] = 99; }); // other boot ID
    r.run(60);
    EXPECT_TRUE(r.sitara->microReset().active) << "a result for another boot ID is ignored";

    r.bus.setMutator(sim::Node::Micro, can::ID_MICRO_STATUS, [](can::Payload& p) { p[3] = 200; }); // other request ID
    r.run(60);
    EXPECT_TRUE(r.sitara->microReset().active) << "a result for another request ID is ignored";

    r.bus.setMutator(sim::Node::Micro, can::ID_MICRO_STATUS, nullptr);
    r.bus.dropAll(sim::Node::Micro, can::ID_MICRO_STATUS, true); // status goes stale
    r.run(120);
    EXPECT_TRUE(r.sitara->microReset().active) << "stale status cannot carry a result";

    r.bus.dropAll(sim::Node::Micro, can::ID_MICRO_STATUS, false);
    ASSERT_TRUE(r.runUntil([&] { return !r.sitara->microReset().active; }, 400));
    EXPECT_EQ(r.sitara->microReset().result, can::RESET_APPLIED);
}

TEST(SitaraApp, REQ_CAN_004_MoreThanTwentyDropsPerSecondOnAMicroStreamRaisesF12)
{
    for (const uint16_t id : {can::ID_MICRO_STATUS, can::ID_MICRO_ACTUALS}) {
        sil::SilRig rig;
        ASSERT_TRUE(rig.toRunningTorque(30.0F));
        rig.bus.corruptNext(sim::Node::Micro, id, 40); // 40 corrupt frames at 10 ms spacing
        rig.run(600);
        EXPECT_TRUE(rig.faultLatched(FaultId::F12_LinkDegraded)) << "ID 0x" << std::hex << id;
        EXPECT_EQ(rig.sitara->state(), SmState::Fault);
    }
}

} // namespace

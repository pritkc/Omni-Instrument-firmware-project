// SIL scenarios for the micro divergence monitor inside the full stack (spec §6).

#include "SilRig.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace {

using namespace omni;
using can::SmState;
using micro::MonitorState;
using sitara::FaultId;

// REQ-DIV-002/003, REQ-DIV-005: the micro current sensor disagrees with the drive.
TEST(SilMicro, SIL_010_CurrentDivergenceFaultLampThenF6)
{
    sil::SilRig rig;
    rig.traceTo("SIL_010");
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    ASSERT_FALSE(rig.micro.lampRequested());
    rig.sensor_scale_current = 0.5F; // the micro's own sensor now reads half
    const uint32_t injected = rig.ticks;

    ASSERT_TRUE(rig.runUntil([&] { return rig.micro.currentMonitor().inFault(); }, 400));
    const uint32_t took = rig.ticks - injected;
    EXPECT_GE(took, 100U);
    EXPECT_LE(took, 130U);
    EXPECT_EQ(rig.micro.currentMonitor().reason(), micro::FaultReason::Divergence);
    EXPECT_TRUE(rig.micro.lampRequested());
    EXPECT_EQ(rig.micro.speedMonitor().state(), MonitorState::Healthy);

    // The Sitara reacts to 0x011 / 0x030 with F6: immediate disable.
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Fault; }, 50));
    EXPECT_TRUE(rig.faultLatched(FaultId::F6_MicroDivergence));
    EXPECT_EQ(rig.sitara->lastSmOutputs().response, sitara::Response::ImmediateDisable);
    rig.run(10);
    EXPECT_NEAR(static_cast<double>(rig.model.iq()), 0.0, 0.01);
}

TEST(SilMicro, SIL_011_SpeedDivergenceFaultThenF6)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    rig.run(1500); // build speed (~1000 rpm)
    ASSERT_GT(static_cast<double>(rig.model.speedRpm()), 600.0);
    rig.sensor_scale_speed = 0.5F;
    const uint32_t injected = rig.ticks;

    ASSERT_TRUE(rig.runUntil([&] { return rig.micro.speedMonitor().inFault(); }, 400));
    EXPECT_LE(rig.ticks - injected, 130U);
    EXPECT_EQ(rig.micro.speedMonitor().reason(), micro::FaultReason::Divergence);
    EXPECT_TRUE(rig.micro.lampRequested());
    EXPECT_EQ(rig.micro.currentMonitor().state(), MonitorState::Healthy);
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Fault; }, 50));
    EXPECT_TRUE(rig.faultLatched(FaultId::F6_MicroDivergence));
}

// REQ-AGE-003, REQ-DIV-002: a normal ramp compared through aged samples gives no false alarm.
TEST(SilMicro, SIL_012_NormalRampWithAgedSamplesNoFalseDivergence)
{
    sil::SilRig rig;
    rig.bus.setDelayMs(2); // the largest delay the transport contract allows
    ASSERT_TRUE(rig.toRunningTorque(100.0F));

    bool micro_left_healthy = false;
    bool lamp_seen = false;
    auto watch = [&] {
        micro_left_healthy = micro_left_healthy || rig.micro.currentMonitor().state() != MonitorState::Healthy ||
                             rig.micro.speedMonitor().state() != MonitorState::Healthy;
        lamp_seen = lamp_seen || rig.micro.lampRequested();
    };
    for (int i = 0; i < 600; ++i) {
        rig.tick();
        watch();
    }
    rig.setTargetCommand({static_cast<uint8_t>(can::OpMode::Off), 4, 0, 0});
    for (int i = 0; i < 600; ++i) {
        rig.tick();
        watch();
    }
    EXPECT_EQ(rig.sitara->state(), SmState::Standby);
    EXPECT_FALSE(micro_left_healthy);
    EXPECT_FALSE(lamp_seen);
    EXPECT_EQ(rig.sitara->stateMachine().latchedFaults(), 0U);
    EXPECT_EQ(rig.bus.discardedLate(), 0U);
}

// REQ-AGE-001/002, REQ-DIV-003: an effective age over 20 ms is invalid -> Fault within 50 ms.
TEST(SilMicro, SIL_013_SampleAgeOver20msInvalidMicroFaultWithin50ms)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(20.0F));
    rig.bus.setMutator(sim::Node::Sitara, can::ID_DRIVE_ACTUALS, [](can::Payload& p) { p[5] = 25; });
    const uint32_t injected = rig.ticks;
    ASSERT_TRUE(rig.runUntil([&] { return rig.micro.currentMonitor().inFault(); }, 300));
    const uint32_t took = rig.ticks - injected;
    EXPECT_GE(took, 50U);
    EXPECT_LE(took, 75U) << "invalid for 50 ms, plus the 10 ms task phase";
    EXPECT_EQ(rig.micro.currentMonitor().reason(), micro::FaultReason::DataInvalid);
    EXPECT_EQ(rig.micro.speedMonitor().reason(), micro::FaultReason::DataInvalid);
    ASSERT_TRUE(rig.runUntil([&] { return rig.faultLatched(FaultId::F6_MicroDivergence); }, 100));
}

// REQ-DIV-007: a ramp at R_F is tolerated only inside the micro's fault-ramp context.
// Both runs see the same ramp and the same extra timing skew; only the context differs.
// Observable: the longest continuous time the current monitor spends not Healthy
// (a short blip before the context frame is processed is allowed; a sustained
// divergence is not).
uint32_t longestNotHealthyMs(bool context_visible)
{
    sil::SilRig rig;
    if (!rig.toRunningTorque(300.0F)) {
        return 0;
    }
    rig.run(200);
    // Extra timing skew on the reported data (the allowance is sized for it only in context).
    rig.bus.setMutator(sim::Node::Sitara, can::ID_DRIVE_ACTUALS,
                       [](can::Payload& p) { p[5] = static_cast<uint8_t>(p[5] + 6U); });
    if (!context_visible) {
        rig.bus.dropAll(sim::Node::Sitara, can::ID_SITARA_FAULT, true);
        rig.bus.dropAll(sim::Node::Sitara, can::ID_ESTOP_SITARA, true);
    }
    rig.stopTargetHandler();
    uint32_t streak = 0;
    uint32_t longest = 0;
    for (int i = 0; i < 700; ++i) {
        rig.tick();
        if (rig.sitara->state() == SmState::Fault && rig.micro.currentMonitor().state() != MonitorState::Healthy) {
            ++streak;
            longest = streak > longest ? streak : longest;
        } else {
            streak = 0;
        }
    }
    return longest;
}

TEST(SilMicro, SIL_031_FaultRampOutsideMicroContextIsDivergence)
{
    EXPECT_LE(longestNotHealthyMs(true), 40U) << "inside the context the ramp is within the 12 A / 20 A allowance";
    EXPECT_GE(longestNotHealthyMs(false), 60U) << "outside the context the same ramp diverges";
}

// REQ-DIV-006: the sensor stops while the ring still holds valid history -> invalid -> Fault in 50 ms.
TEST(SilMicro, SIL_032_SensorStopsWhileRingHoldsHistoryFaultWithin50ms)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(20.0F));
    // Reported age +7 ms keeps the aligned sample inside the 32 ms ring.
    rig.bus.setMutator(sim::Node::Sitara, can::ID_DRIVE_ACTUALS,
                       [](can::Payload& p) { p[5] = static_cast<uint8_t>(p[5] + 7U); });
    rig.run(100);
    ASSERT_TRUE(rig.micro.monitorReady());
    ASSERT_EQ(rig.micro.currentMonitor().state(), MonitorState::Healthy);

    rig.sensor_running = false; // acquisition stops; no new samples
    const uint32_t stopped = rig.ticks;
    rig.run(10);
    EXPECT_FALSE(rig.micro.monitorReady()) << "freshness (<= 5 ms) fails on its own";
    ASSERT_TRUE(rig.runUntil([&] { return rig.micro.currentMonitor().inFault(); }, 200));
    EXPECT_LE(rig.ticks - stopped, 75U);
    EXPECT_EQ(rig.micro.currentMonitor().reason(), micro::FaultReason::DataInvalid);
    EXPECT_TRUE(rig.micro.lampRequested());
    ASSERT_TRUE(rig.runUntil([&] { return rig.faultLatched(FaultId::F6_MicroDivergence); }, 100));
}

} // namespace

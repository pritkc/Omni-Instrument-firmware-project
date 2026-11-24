// SIL_001: start -> run -> stop in torque mode, over the real CAN protocol path
// (Sitara core <-> InMemoryCanBus <-> micro core) with the fake algorithm and
// motor model. Covers REQ-SM-001, -003, -009, -013, REQ-DIV-005, -008, REQ-CMM-002/003
// (no false alarms), REQ-CAN-004/005 (healthy streams).

#include "SilRig.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace {

using namespace omni;
using can::SmState;

double iqA(const sil::SilRig& r) { return static_cast<double>(r.model.iq()); }
double rpm(const sil::SilRig& r) { return static_cast<double>(r.model.speedRpm()); }

TEST(SilStateMachine, SIL_001_StartRunStop)
{
    sil::SilRig rig;

    // Boot: INIT -> STANDBY only once the micro reports monitor-ready (REQ-SM-013).
    EXPECT_EQ(rig.sitara->state(), SmState::Init);
    EXPECT_TRUE(rig.micro.lampRequested()) << "lamp is on until the first valid comparison (§6.3)";
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Standby; }, 500));
    EXPECT_TRUE(rig.micro.monitorReady());
    EXPECT_FALSE(rig.micro.lampRequested());
    EXPECT_NEAR(iqA(rig), 0.0, 1e-6);

    // Start: Torque 50 A. The command is rate limited at 500 A/s (REQ-SM-003).
    const sitara::TargetCommand run_cmd{static_cast<uint8_t>(can::OpMode::Torque), 1, 5000, 0};
    rig.startTargetHandler(run_cmd);
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Running; }, 300));
    const uint32_t run_start = rig.now;

    // 25 ms into the ramp the reference is ~12.5 A (500 A/s), nowhere near 50 A.
    rig.run(25);
    EXPECT_GT(iqA(rig), 5.0);
    EXPECT_LT(iqA(rig), 20.0);

    // Reaches and holds 50 A (ramp is 100 ms).
    ASSERT_TRUE(rig.runUntil([&] { return std::fabs(iqA(rig) - 50.0) < 0.01; }, 300));
    EXPECT_GE(rig.now - run_start, 90U) << "50 A cannot be reached faster than the 500 A/s slew";
    rig.run(1000);
    EXPECT_NEAR(iqA(rig), 50.0, 0.01);
    EXPECT_GT(rpm(rig), 100.0);

    // No faults anywhere while running.
    EXPECT_EQ(rig.sitara->state(), SmState::Running);
    EXPECT_EQ(rig.sitara->stateMachine().latchedFaults(), 0U);
    EXPECT_EQ(rig.sitara->cmm().getOutputs().fault_state, FaultState::Normal);
    EXPECT_EQ(rig.micro.currentMonitor().state(), micro::MonitorState::Healthy);
    EXPECT_EQ(rig.micro.speedMonitor().state(), micro::MonitorState::Healthy);
    EXPECT_FALSE(rig.micro.lampRequested());
    EXPECT_EQ(rig.sitara->stateMachine().invalidCommands(), 0U);

    // Stop: Off ramps the current reference to 0 at A8 and goes to STANDBY with
    // no speed condition (REQ-SM-009); the shaft keeps turning.
    rig.setTargetCommand({static_cast<uint8_t>(can::OpMode::Off), 2, 0, 0});
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Stopping; }, 150));
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Standby; }, 300));
    rig.run(10);
    EXPECT_NEAR(iqA(rig), 0.0, 1e-6);
    EXPECT_GT(rpm(rig), 50.0) << "torque-mode stop does not wait for the shaft to stop";

    // Still clean after the stop.
    rig.run(500);
    EXPECT_EQ(rig.sitara->state(), SmState::Standby);
    EXPECT_EQ(rig.sitara->stateMachine().latchedFaults(), 0U);
    EXPECT_EQ(rig.sitara->cmm().getOutputs().fault_state, FaultState::Normal);
    EXPECT_FALSE(rig.micro.lampRequested());
    EXPECT_TRUE(rig.micro.monitorReady());

    // Receiver rules saw healthy streams: nothing dropped on either side.
    EXPECT_EQ(rig.micro.channel(can::ID_DRIVE_ACTUALS).totalDrops(), 0U);
    EXPECT_EQ(rig.micro.channel(can::ID_HEARTBEAT_SITARA).totalDrops(), 0U);
    EXPECT_EQ(rig.sitara->router().statusChannel().totalDrops(), 0U);
    EXPECT_EQ(rig.sitara->router().heartbeatChannel().totalDrops(), 0U);
    EXPECT_EQ(rig.bus.discardedLate(), 0U);
}

} // namespace

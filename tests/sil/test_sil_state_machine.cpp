// SIL scenarios for the Sitara state machine and fault table (spec §7).
// Each scenario runs the full stack: Sitara core <-> CAN <-> micro core, with
// the fake algorithm and motor model. Assertions are on observable outcomes.

#include "SilRig.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace {

using namespace omni;
using can::SmState;
using sitara::FaultId;

double D(float v) { return static_cast<double>(v); }

bool driveDisabled(const sil::SilRig& r)
{
    return (r.sitara->lastAlgoOutputs().actuals.flags & sitara::DRIVE_FLAG_OUTPUT_DISABLED) != 0U;
}

// REQ-SM-002: Torque <-> Speed in RUNNING is rejected; mode and command are kept.
TEST(SilStateMachine, SIL_002_ModeChangeInRunningRejectedThenF4)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(50.0F));

    rig.startTargetHandler({static_cast<uint8_t>(can::OpMode::Speed), 2, 0, 1000});
    rig.run(150);
    EXPECT_EQ(rig.sitara->state(), SmState::Running);
    EXPECT_GE(rig.sitara->stateMachine().modeRejections(), 1U);
    EXPECT_NEAR(D(rig.model.iq()), 50.0, 0.05) << "the running mode and last valid command are kept";
    EXPECT_FALSE(rig.faultLatched(FaultId::F4_TargetHandlerTimeout));

    // The rejected request is an invalid command: no valid command for 300 ms -> F4.
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Fault; }, 400));
    EXPECT_TRUE(rig.faultLatched(FaultId::F4_TargetHandlerTimeout));
    EXPECT_EQ(rig.sitara->lastSmOutputs().response, sitara::Response::ControlledRamp);
}

// REQ-SM-004, REQ-SM-011: Target Handler silent -> F4 -> controlled ramp at R_F.
TEST(SilStateMachine, SIL_003_TargetHandlerSilentF4ControlledRamp)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    rig.stopTargetHandler();
    const uint32_t silent_from = rig.ticks;

    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Fault; }, 500));
    const uint32_t waited = rig.ticks - silent_from;
    EXPECT_GE(waited, 200U);
    EXPECT_LE(waited, 400U) << "300 ms after the last valid command, at most one handler period of slack";
    EXPECT_TRUE(rig.faultLatched(FaultId::F4_TargetHandlerTimeout));
    EXPECT_EQ(rig.sitara->lastSmOutputs().response, sitara::Response::ControlledRamp);

    // The ramp is controlled: the current falls, never faster than R_F, and the
    // drive is disabled once the reference reaches zero.
    float prev = rig.model.iq();
    float max_step = 0.0F;
    bool rose = false;
    uint32_t ramp_ms = 0;
    while (!driveDisabled(rig) && ramp_ms < 200) {
        rig.tick();
        ++ramp_ms;
        if (!driveDisabled(rig)) { // the final disable collapses the delayed tail; that is not the ramp
            max_step = std::fmax(max_step, prev - rig.model.iq());
            rose = rose || rig.model.iq() > prev + 0.001F;
        }
        prev = rig.model.iq();
    }
    EXPECT_FALSE(rose);
    EXPECT_LE(D(max_step), 3.05) << "R_F = 3000 A/s = 3 A per ms";
    EXPECT_LE(ramp_ms, 40U) << "50 A at 3000 A/s takes about 17 ms";
    EXPECT_TRUE(driveDisabled(rig));
    EXPECT_NEAR(D(rig.model.iq()), 0.0, 0.01);
}

// REQ-SM-005: F1/F2 algorithm faults -> immediate disable.
TEST(SilStateMachine, SIL_004_AlgorithmHeartbeatFaultImmediateDisable)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    rig.algo.injectFaultBits(sitara::ALGO_FAULT_HEARTBEAT);
    rig.run(3);
    EXPECT_EQ(rig.sitara->state(), SmState::Fault);
    EXPECT_TRUE(rig.faultLatched(FaultId::F1_AlgoHeartbeat));
    EXPECT_EQ(rig.sitara->lastSmOutputs().response, sitara::Response::ImmediateDisable);
    EXPECT_FALSE(rig.sitara->stateMachine().faultStopActive()) << "no ramp: the control path is suspect";
    rig.run(3);
    EXPECT_TRUE(driveDisabled(rig));
    EXPECT_NEAR(D(rig.model.iq()), 0.0, 0.01);
}

TEST(SilStateMachine, SIL_005_CurrentMeasurementFaultImmediateDisable)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    rig.algo.injectFaultBits(sitara::ALGO_FAULT_CURRENT_MEAS);
    rig.run(3);
    EXPECT_EQ(rig.sitara->state(), SmState::Fault);
    EXPECT_TRUE(rig.faultLatched(FaultId::F2_CurrentMeasurement));
    EXPECT_EQ(rig.sitara->lastSmOutputs().response, sitara::Response::ImmediateDisable);
    rig.run(3);
    EXPECT_TRUE(driveDisabled(rig));
    EXPECT_NEAR(D(rig.model.iq()), 0.0, 0.01);
}

TEST(SilStateMachine, SIL_006_SpeedMeasurementFaultSpeedModeImmediateTorqueModeRamp)
{
    {
        sil::SilRig speed;
        ASSERT_TRUE(speed.toRunningSpeed(1000.0F));
        speed.algo.injectFaultBits(sitara::ALGO_FAULT_SPEED_MEAS);
        speed.run(3);
        EXPECT_EQ(speed.sitara->state(), SmState::Fault);
        EXPECT_TRUE(speed.faultLatched(FaultId::F3_SpeedMeasurement));
        EXPECT_EQ(speed.sitara->lastSmOutputs().response, sitara::Response::ImmediateDisable);
        speed.run(3);
        EXPECT_TRUE(driveDisabled(speed));
    }
    {
        sil::SilRig torque;
        ASSERT_TRUE(torque.toRunningTorque(50.0F));
        torque.algo.injectFaultBits(sitara::ALGO_FAULT_SPEED_MEAS);
        torque.run(3);
        EXPECT_EQ(torque.sitara->state(), SmState::Fault);
        EXPECT_EQ(torque.sitara->lastSmOutputs().response, sitara::Response::ControlledRamp);
        EXPECT_TRUE(torque.sitara->stateMachine().faultStopActive());
        EXPECT_GT(D(torque.model.iq()), 20.0) << "still ramping, not collapsed";
        torque.run(40);
        EXPECT_TRUE(driveDisabled(torque));
        EXPECT_NEAR(D(torque.model.iq()), 0.0, 0.01);
    }
}

// REQ-SM-008: unexpected current in STANDBY -> F11.
TEST(SilStateMachine, SIL_022_UnexpectedCurrentInStandbyF11)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.bootToStandby());
    rig.run(200); // well past the settling time
    rig.algo.setFeedbackOffsetA(5.0F); // the drive reports 5 A with a zero reference
    const uint32_t injected = rig.ticks;
    ASSERT_TRUE(rig.runUntil([&] { return rig.faultLatched(FaultId::F11_UnexpectedCurrent); }, 400));
    const uint32_t took = rig.ticks - injected;
    EXPECT_GE(took, 50U) << "must persist for 50 ms";
    EXPECT_LE(took, 70U);
    EXPECT_EQ(rig.sitara->state(), SmState::Fault);
    EXPECT_EQ(rig.sitara->lastSmOutputs().response, sitara::Response::ImmediateDisable);
}

// REQ-SM-007: 3 FAULT entries within 10 s -> SAFE_STOP, latched.
TEST(SilStateMachine, SIL_023_ThreeFaultEntriesWithinTenSecondsSafeStopLatched)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.bootToStandby());
    const uint32_t start = rig.ticks;
    for (int entry = 1; entry <= 3; ++entry) {
        rig.algo.injectFaultBits(sitara::ALGO_FAULT_HEARTBEAT);
        rig.run(3);
        rig.algo.injectFaultBits(0);
        if (entry < 3) {
            ASSERT_EQ(rig.sitara->state(), SmState::Fault) << "entry " << entry;
            rig.sitara->requestReset(rig.now);
            ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Standby; }, 1500)) << "after entry " << entry;
        }
    }
    EXPECT_EQ(rig.sitara->state(), SmState::SafeStop);
    EXPECT_LT(rig.ticks - start, 10000U);
    EXPECT_TRUE(driveDisabled(rig) || rig.sitara->lastSmOutputs().algo_cmd.flags == sitara::ALGO_FLAG_DISABLE);

    // Latched: a reset request and 3 s of clean inputs change nothing.
    rig.sitara->requestReset(rig.now);
    rig.run(3000);
    EXPECT_EQ(rig.sitara->state(), SmState::SafeStop);
    EXPECT_EQ(rig.sitara->lastSmOutputs().algo_cmd.flags, sitara::ALGO_FLAG_DISABLE);
}

// REQ-SM-009: torque Off ramps the current to 0, then STANDBY while the shaft still turns.
TEST(SilStateMachine, SIL_027_TorqueOffRampsCurrentThenStandbyWhileShaftTurns)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(100.0F));
    rig.run(500); // build up some speed
    ASSERT_GT(D(rig.model.speedRpm()), 200.0);

    rig.setTargetCommand({static_cast<uint8_t>(can::OpMode::Off), 3, 0, 0});
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Stopping; }, 150));
    const uint32_t stop_started = rig.ticks;
    const float i_start = rig.model.iq();
    rig.run(100);
    EXPECT_LT(rig.model.iq(), i_start);
    EXPECT_GT(rig.model.iq(), 40.0F) << "A8 = 500 A/s: only ~50 A shed after 100 ms";
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Standby; }, 400));
    const uint32_t stop_ms = rig.ticks - stop_started;
    EXPECT_NEAR(static_cast<double>(stop_ms), 200.0, 15.0) << "100 A / 500 A/s";
    rig.run(10);
    EXPECT_NEAR(D(rig.model.iq()), 0.0, 0.01);
    EXPECT_GT(D(rig.model.speedRpm()), 200.0) << "no speed condition in torque mode";
    EXPECT_EQ(rig.sitara->stateMachine().latchedFaults(), 0U);
}

// REQ-SM-009/010: speed Off -> STANDBY below 50 rpm; a speed that does not fall -> F13.
TEST(SilStateMachine, SIL_028_SpeedOffStandbyBelowFiftyRpmElseF13AtDeadline)
{
    {
        sil::SilRig rig;
        ASSERT_TRUE(rig.toRunningSpeed(1000.0F));
        rig.setTargetCommand({static_cast<uint8_t>(can::OpMode::Off), 3, 0, 0});
        ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Stopping; }, 150));
        ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Standby; }, 3000));
        EXPECT_LT(std::fabs(D(rig.model.speedRpm())), 60.0) << "STANDBY only once the shaft is below 50 rpm";
        EXPECT_EQ(rig.sitara->stateMachine().latchedFaults(), 0U);
    }
    {
        sil::SilRig rig;
        ASSERT_TRUE(rig.toRunningSpeed(1000.0F));
        rig.algo.setSpeedLoopDead(true); // the speed loop no longer tracks its reference
        rig.setTargetCommand({static_cast<uint8_t>(can::OpMode::Off), 3, 0, 0});
        ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Stopping; }, 150));
        const uint32_t off_at = rig.ticks;
        ASSERT_TRUE(rig.runUntil([&] { return rig.faultLatched(FaultId::F13_StopNotAchieved); }, 3000));
        const uint32_t waited = rig.ticks - off_at;
        EXPECT_NEAR(static_cast<double>(waited), 1200.0, 30.0) << "|1000 rpm| / 5000 rpm/s + 1 s";
        EXPECT_EQ(rig.sitara->state(), SmState::Fault);
        EXPECT_EQ(rig.sitara->lastSmOutputs().response, sitara::Response::ImmediateDisable);
    }
}

// REQ-SM-011, REQ-SM-008, REQ-DIV-007: a full-scale fault ramp finishes within 100 ms,
// raises no F11 and no micro divergence.
TEST(SilStateMachine, SIL_029_FullScaleFaultRampWithin100msNoF11NoMicroDivergence)
{
    sil::SilRig rig;
    rig.traceTo("SIL_029");
    ASSERT_TRUE(rig.toRunningTorque(300.0F));
    rig.run(100);
    rig.stopTargetHandler();
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Fault; }, 500));
    const uint32_t fault_at = rig.ticks;

    bool micro_left_healthy = false;
    uint32_t ramp_ms = 0;
    for (uint32_t i = 0; i < 400; ++i) {
        rig.tick();
        micro_left_healthy = micro_left_healthy || rig.micro.currentMonitor().state() != micro::MonitorState::Healthy ||
                             rig.micro.speedMonitor().state() != micro::MonitorState::Healthy;
        if (ramp_ms == 0 && driveDisabled(rig)) {
            ramp_ms = rig.ticks - fault_at;
        }
    }
    EXPECT_GT(ramp_ms, 0U);
    EXPECT_LE(ramp_ms, 105U) << "300 A at 3000 A/s = 100 ms";
    EXPECT_GE(ramp_ms, 95U);
    EXPECT_FALSE(rig.faultLatched(FaultId::F11_UnexpectedCurrent));
    EXPECT_FALSE(rig.faultLatched(FaultId::F6_MicroDivergence));
    EXPECT_FALSE(micro_left_healthy);
    EXPECT_NEAR(D(rig.model.iq()), 0.0, 0.01);
}

// REQ-SM-008: a drive that ignores the fault ramp raises F11 within ~250 ms.
TEST(SilStateMachine, SIL_030_DriveIgnoresFaultRampF11Within250ms)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    rig.algo.setIgnoreReference(true); // the current stays where it is
    rig.stopTargetHandler();
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Fault; }, 500));
    const uint32_t fault_at = rig.ticks;
    ASSERT_TRUE(rig.runUntil([&] { return rig.faultLatched(FaultId::F11_UnexpectedCurrent); }, 600));
    const uint32_t took = rig.ticks - fault_at;
    EXPECT_GE(took, 100U) << "the envelope allows the full entry current during the first 100 ms";
    EXPECT_LE(took, 250U);
}

// REQ-SM-012: disable not confirmed within A16 -> F14 -> process data stopped -> SAFE_STOP.
TEST(SilStateMachine, SIL_033_DisableNotConfirmedF14ProcessDataStoppedSafeStop)
{
    sil::SilRig rig;
    rig.traceTo("SIL_033");
    ASSERT_TRUE(rig.toRunningTorque(50.0F));
    rig.algo.setIgnoreDisable(true); // the drive does not act on the disable request
    rig.algo.injectFaultBits(sitara::ALGO_FAULT_HEARTBEAT);
    rig.run(3);
    EXPECT_EQ(rig.sitara->state(), SmState::Fault);
    EXPECT_EQ(rig.sitara->lastSmOutputs().algo_cmd.flags & sitara::ALGO_FLAG_DISABLE, sitara::ALGO_FLAG_DISABLE)
        << "request issued";
    EXPECT_FALSE(driveDisabled(rig)) << "...but not confirmed";
    EXPECT_TRUE(rig.algo.processDataEnabled());

    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::SafeStop; }, 30));
    EXPECT_TRUE(rig.faultLatched(FaultId::F14_DisableNotConfirmed));
    EXPECT_FALSE(rig.algo.processDataEnabled()) << "P2: cyclic process data stopped";
    rig.run(3);
    EXPECT_TRUE(driveDisabled(rig)) << "the drive watchdog now disables the output";
    EXPECT_NEAR(D(rig.model.iq()), 0.0, 0.01);
}

// REQ-SM-014: F4 in speed mode -> fault-stop override ramps the current; the speed loop
// cannot counteract; disable by the deadline.
TEST(SilStateMachine, SIL_037_F4InSpeedModeFaultStopOverrideRampsCurrentToZero)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningSpeed(2000.0F));
    rig.run(200);
    const float i_before = rig.model.iq();
    ASSERT_GT(std::fabs(D(i_before)), 5.0) << "the speed loop is producing torque";
    rig.stopTargetHandler();
    ASSERT_TRUE(rig.runUntil([&] { return rig.sitara->state() == SmState::Fault; }, 500));
    EXPECT_TRUE(rig.sitara->stateMachine().faultStopActive());
    EXPECT_NE(rig.sitara->lastSmOutputs().algo_cmd.flags & sitara::ALGO_FLAG_FAULT_STOP, 0);
    EXPECT_EQ(rig.sitara->lastSmOutputs().algo_cmd.mode, static_cast<uint8_t>(can::OpMode::Torque));

    const float i_start = rig.model.iq();
    float prev = i_start;
    float max_step = 0.0F;
    bool rose = false;
    uint32_t ramp_ms = 0;
    while (!driveDisabled(rig) && ramp_ms < 200) {
        rig.tick();
        ++ramp_ms;
        if (!driveDisabled(rig)) {
            max_step = std::fmax(max_step, std::fabs(prev - rig.model.iq()));
            rose = rose || std::fabs(rig.model.iq()) > std::fabs(prev) + 0.001F;
        }
        prev = rig.model.iq();
    }
    EXPECT_FALSE(rose) << "the speed controller must not fight the ramp";
    EXPECT_LE(D(max_step), 3.05);
    const double deadline_ms = std::fabs(D(i_start)) / 3.0 + 6.0; // |I|/R_F + margin
    EXPECT_LE(static_cast<double>(ramp_ms), deadline_ms);
    EXPECT_TRUE(driveDisabled(rig));
}

// REQ-SM-013: with heartbeats and status valid but no sensor samples the system never
// runs; ready lost for > 150 ms in RUNNING with no F6 -> F7.
TEST(SilStateMachine, SIL_038_NoSensorSamplesNeverRunningReadyLostRaisesF7)
{
    {
        sil::SilRig rig;
        rig.sensor_running = false;
        rig.startTargetHandler({static_cast<uint8_t>(can::OpMode::Torque), 1, 2000, 0});
        rig.run(1500);
        EXPECT_EQ(rig.sitara->state(), SmState::Init);
        EXPECT_FALSE(rig.micro.monitorReady());
        EXPECT_NEAR(D(rig.model.iq()), 0.0, 0.001) << "no current was ever commanded";
        EXPECT_FALSE(rig.sitara->router().microView(rig.now).ready);
        EXPECT_TRUE(rig.sitara->router().microView(rig.now).heartbeat_valid);
        EXPECT_TRUE(rig.sitara->router().microView(rig.now).status_valid);
        rig.run(700); // INIT timeout at 2 s
        EXPECT_EQ(rig.sitara->state(), SmState::Fault);
        EXPECT_TRUE(rig.faultLatched(FaultId::F7_MicroLinkLost));
    }
    {
        sil::SilRig rig;
        ASSERT_TRUE(rig.toRunningTorque(20.0F));
        // The micro reports "not ready" while still alive and without any divergence fault.
        rig.bus.setMutator(sim::Node::Micro, can::ID_MICRO_STATUS,
                           [](can::Payload& p) { p[0] = static_cast<uint8_t>(p[0] & ~can::MS_MONITOR_READY); });
        rig.run(140);
        EXPECT_EQ(rig.sitara->state(), SmState::Running) << "a short loss is normal";
        rig.run(40);
        EXPECT_EQ(rig.sitara->state(), SmState::Fault);
        EXPECT_TRUE(rig.faultLatched(FaultId::F7_MicroLinkLost));
        EXPECT_FALSE(rig.faultLatched(FaultId::F6_MicroDivergence));
        EXPECT_EQ(rig.sitara->lastSmOutputs().response, sitara::Response::ControlledRamp);
    }
}

} // namespace

// FaultManager + StateMachine, spec §7. REQ-SM-001..009, -011 (ramp rate),
// -014 (fault-stop override). Drives the state machine directly with hand-built
// inputs; the full CAN/plant path is covered by the SIL tests.

#include "FaultManager.hpp"
#include "StateMachine.hpp"

#include <gtest/gtest.h>

namespace {

using namespace omni;
using namespace omni::sitara;
using can::OpMode;
using can::SmState;

// ---- FaultManager ------------------------------------------------------------------

TEST(FaultManager, REQ_SM_005_EachFaultMapsToTheResponseInTheTable)
{
    EXPECT_EQ(responseFor(FaultId::F1_AlgoHeartbeat, false), Response::ImmediateDisable);
    EXPECT_EQ(responseFor(FaultId::F2_CurrentMeasurement, false), Response::ImmediateDisable);
    EXPECT_EQ(responseFor(FaultId::F3_SpeedMeasurement, true), Response::ImmediateDisable);  // speed mode
    EXPECT_EQ(responseFor(FaultId::F3_SpeedMeasurement, false), Response::ControlledRamp);   // torque mode
    EXPECT_EQ(responseFor(FaultId::F4_TargetHandlerTimeout, false), Response::ControlledRamp);
    EXPECT_EQ(responseFor(FaultId::F5_CurrentMismatch, false), Response::ImmediateDisable);
    EXPECT_EQ(responseFor(FaultId::F6_MicroDivergence, false), Response::ImmediateDisable);
    EXPECT_EQ(responseFor(FaultId::F7_MicroLinkLost, false), Response::ControlledRamp);
    EXPECT_EQ(responseFor(FaultId::F8_CmmShutdown, false), Response::SafeStop);
    EXPECT_EQ(responseFor(FaultId::F9_InvalidCommand, false), Response::None);
    EXPECT_EQ(responseFor(FaultId::F10_CycleOverrun, false), Response::ControlledRamp);
    EXPECT_EQ(responseFor(FaultId::F11_UnexpectedCurrent, false), Response::ImmediateDisable);
    EXPECT_EQ(responseFor(FaultId::F12_LinkDegraded, false), Response::ControlledRamp);
    EXPECT_EQ(responseFor(FaultId::F13_StopNotAchieved, false), Response::ImmediateDisable);
    EXPECT_EQ(responseFor(FaultId::F14_DisableNotConfirmed, false), Response::SafeStop);
}

TEST(FaultManager, REQ_SM_006_TheMostSevereLatchedResponseWins)
{
    FaultManager fm;
    fm.update(faultBit(FaultId::F4_TargetHandlerTimeout), 0);
    EXPECT_EQ(fm.response(false), Response::ControlledRamp);
    fm.update(static_cast<uint16_t>(faultBit(FaultId::F4_TargetHandlerTimeout) | faultBit(FaultId::F1_AlgoHeartbeat)), 1);
    EXPECT_EQ(fm.response(false), Response::ImmediateDisable);
    fm.update(faultBit(FaultId::F8_CmmShutdown), 2);
    EXPECT_EQ(fm.response(false), Response::SafeStop);
    // Latched: the response stays after every condition clears.
    fm.update(0, 3);
    EXPECT_EQ(fm.response(false), Response::SafeStop);
}

TEST(FaultManager, InvalidCommandF9IsNeverLatched)
{
    FaultManager fm;
    fm.update(faultBit(FaultId::F9_InvalidCommand), 0);
    EXPECT_EQ(fm.latched(), 0U);
    EXPECT_EQ(fm.response(false), Response::None);
}

TEST(FaultManager, ClearLatchedKeepsSafeStopFaultsAndNeedsFiveHundredMsClear)
{
    FaultManager fm;
    fm.update(static_cast<uint16_t>(faultBit(FaultId::F1_AlgoHeartbeat) | faultBit(FaultId::F8_CmmShutdown)), 0);
    fm.update(0, 10);
    EXPECT_FALSE(fm.conditionsClearFor(509, 500));
    EXPECT_TRUE(fm.conditionsClearFor(510, 500));
    fm.clearLatched();
    EXPECT_EQ(fm.latched(), faultBit(FaultId::F8_CmmShutdown));
    // A condition reappearing restarts the clear timer.
    fm.update(faultBit(FaultId::F5_CurrentMismatch), 600);
    fm.update(0, 601);
    EXPECT_FALSE(fm.conditionsClearFor(1000, 500));
}

// ---- StateMachine ----------------------------------------------------------------------

class SmRig {
public:
    SmRig()
    {
        in.algo_valid = true;
        in.algo.actuals.flags = static_cast<uint8_t>(DRIVE_FLAG_OP | DRIVE_FLAG_STATUS_OK);
        in.micro.status_valid = true;
        in.micro.heartbeat_valid = true;
        in.micro.ready = true;
        in.supports_fault_stop = true;
    }

    void step(uint32_t n = 1)
    {
        for (uint32_t i = 0; i < n; ++i) {
            out = sm.step(t, in);
            // An ideal drive: S4 = command, S5 follows it, the status word confirms a disable.
            in.algo.current_ref_cA = out.algo_cmd.current_cA;
            in.algo.actuals.current_cA = (out.algo_cmd.flags & ALGO_FLAG_DISABLE) != 0U ? int16_t{0} : out.algo_cmd.current_cA;
            in.algo.actuals.flags = static_cast<uint8_t>((in.algo.actuals.flags & DRIVE_FLAG_OP) | DRIVE_FLAG_STATUS_OK |
                                                         (((out.algo_cmd.flags & ALGO_FLAG_DISABLE) != 0U) ? DRIVE_FLAG_OUTPUT_DISABLED : 0U));
            ++t;
        }
    }
    // Steps while the Target Handler repeats `cmd` every 100 ms.
    void stepWithHandler(uint32_t n, const TargetCommand& cmd)
    {
        for (uint32_t i = 0; i < n; ++i) {
            if (t % 100U == 0U) {
                sm.onTargetCommand(cmd, t);
            }
            step();
        }
    }
    void send(OpMode mode, int16_t current_cA = 0, int16_t speed_rpm = 0)
    {
        sm.onTargetCommand({static_cast<uint8_t>(mode), 0, current_cA, speed_rpm}, t);
    }
    TargetCommand cmd(OpMode mode, int16_t current_cA = 0, int16_t speed_rpm = 0) const
    {
        return {static_cast<uint8_t>(mode), 0, current_cA, speed_rpm};
    }
    void toStandby()
    {
        step();
        ASSERT_EQ(sm.state(), SmState::Standby);
    }
    // Torque run at `current_cA`, ramp complete, handler running.
    void toRunningTorque(int16_t current_cA)
    {
        toStandby();
        send(OpMode::Torque, current_cA);
        step();
        ASSERT_EQ(sm.state(), SmState::Running);
        stepWithHandler(static_cast<uint32_t>(current_cA / 50 + 20), cmd(OpMode::Torque, current_cA));
    }
    void toRunningSpeed(int16_t rpm)
    {
        toStandby();
        send(OpMode::Speed, 0, rpm);
        step();
        ASSERT_EQ(sm.state(), SmState::Running);
    }

    StateMachine sm;
    SmInputs in;
    SmOutputs out;
    uint32_t t = 0;
};

TEST(StateMachine, REQ_SM_001_StartsInInitWithTheDriveDisabled)
{
    SmRig r;
    r.in.micro.ready = false;
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Init);
    EXPECT_EQ(r.out.algo_cmd.mode, static_cast<uint8_t>(OpMode::Off));
    EXPECT_NE(r.out.algo_cmd.flags & ALGO_FLAG_DISABLE, 0);
}

TEST(StateMachine, REQ_SM_013_InitToStandbyNeedsOpHeartbeatStatusAndMonitorReady)
{
    for (int missing = 0; missing < 4; ++missing) {
        SmRig r;
        r.in.algo.actuals.flags = static_cast<uint8_t>(missing == 0 ? 0U : DRIVE_FLAG_OP);
        r.in.micro.heartbeat_valid = missing != 1;
        r.in.micro.status_valid = missing != 2;
        r.in.micro.ready = missing != 3;
        r.step(100);
        EXPECT_EQ(r.sm.state(), SmState::Init) << "condition " << missing << " missing";
    }
    SmRig ok;
    ok.step();
    EXPECT_EQ(ok.sm.state(), SmState::Standby);
    EXPECT_EQ(ok.out.algo_cmd.flags & ALGO_FLAG_DISABLE, 0) << "STANDBY: zero reference, drive enabled";
    EXPECT_EQ(ok.out.algo_cmd.current_cA, 0);
}

TEST(StateMachine, REQ_SM_001_InitTimeoutAfterTwoSecondsEntersFaultViaF7)
{
    SmRig r;
    r.in.micro.ready = false;
    r.step(2000); // steps at 0..1999
    EXPECT_EQ(r.sm.state(), SmState::Init);
    r.step(); // step at 2000
    EXPECT_EQ(r.sm.state(), SmState::Fault);
    EXPECT_NE(r.out.fault_bits & faultBit(FaultId::F7_MicroLinkLost), 0);
    EXPECT_NE(r.out.algo_cmd.flags & ALGO_FLAG_DISABLE, 0);
}

TEST(StateMachine, REQ_SM_013_RunCommandsAreDeferredWhileTheMonitorIsNotReady)
{
    SmRig r;
    r.toStandby();
    r.in.micro.ready = false;
    r.send(OpMode::Torque, 1000);
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Standby);
    EXPECT_EQ(r.sm.deferredCommands(), 1U);
    EXPECT_EQ(r.out.algo_cmd.current_cA, 0);

    r.in.micro.ready = true;
    r.send(OpMode::Torque, 1000);
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Running);
    EXPECT_EQ(r.sm.deferredCommands(), 1U);
}

TEST(StateMachine, REQ_SM_003_CurrentCommandIsRateLimitedAtFiveHundredAmpsPerSecond)
{
    SmRig r;
    r.toStandby();
    r.send(OpMode::Torque, 10000); // 100 A
    r.step();                      // enters Running, ramp begins at 0
    ASSERT_EQ(r.sm.state(), SmState::Running);
    r.step(40);
    EXPECT_NEAR(static_cast<double>(r.out.algo_cmd.current_cA), 2000.0, 60.0); // ~20 A after ~40 ms
    r.stepWithHandler(300, r.cmd(OpMode::Torque, 10000));
    EXPECT_EQ(r.out.algo_cmd.current_cA, 10000);
    EXPECT_EQ(r.out.algo_cmd.mode, static_cast<uint8_t>(OpMode::Torque));
}

TEST(StateMachine, REQ_SM_003_SpeedCommandIsRateLimitedAtFiveThousandRpmPerSecond)
{
    SmRig r;
    r.toRunningSpeed(3000);
    r.step(100);
    EXPECT_NEAR(static_cast<double>(r.out.algo_cmd.speed_rpm), 500.0, 20.0);
    EXPECT_EQ(r.out.algo_cmd.mode, static_cast<uint8_t>(OpMode::Speed));
}

TEST(StateMachine, REQ_SM_003_OutOfRangeCommandsAreRejectedNotClamped)
{
    SmRig r;
    r.toStandby();
    r.send(OpMode::Torque, 30001);
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Standby);
    EXPECT_EQ(r.sm.invalidCommands(), 1U);
    r.sm.onTargetCommand({7, 0, 0, 0}, r.t); // unknown mode
    r.step();
    EXPECT_EQ(r.sm.invalidCommands(), 2U);
    EXPECT_EQ(r.sm.state(), SmState::Standby);
}

TEST(StateMachine, REQ_SM_002_TorqueSpeedChangeInRunningIsRejectedAndCounted)
{
    SmRig r;
    r.toRunningTorque(5000);
    r.send(OpMode::Speed, 0, 1000);
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Running);
    EXPECT_EQ(r.sm.modeRejections(), 1U);
    EXPECT_EQ(r.out.algo_cmd.mode, static_cast<uint8_t>(OpMode::Torque)) << "the running mode is kept";
    EXPECT_EQ(r.out.algo_cmd.current_cA, 5000) << "the last valid command is kept";
}

TEST(StateMachine, REQ_SM_002_PersistentRejectedRequestsEndInF4)
{
    SmRig r;
    r.toRunningTorque(5000);
    // The Target Handler now only sends the rejected mode: no valid command refreshes F4.
    const uint32_t last_valid = r.t;
    for (uint32_t i = 0; i < 400 && r.sm.state() == SmState::Running; ++i) {
        if (r.t % 100U == 0U) {
            r.send(OpMode::Speed, 0, 1000);
        }
        r.step();
    }
    EXPECT_EQ(r.sm.state(), SmState::Fault);
    EXPECT_NE(r.sm.latchedFaults() & faultBit(FaultId::F4_TargetHandlerTimeout), 0);
    EXPECT_LE(r.t - last_valid, 400U);
    EXPECT_GE(r.sm.modeRejections(), 1U);
}

TEST(StateMachine, REQ_SM_004_TargetHandlerSilentForThreeHundredMsTriggersF4)
{
    SmRig r;
    r.toStandby();
    r.send(OpMode::Torque, 5000);
    r.step();
    const uint32_t last_valid = r.t - 1U;
    r.step(299); // steps at last_valid + 1 .. +299
    EXPECT_EQ(r.sm.state(), SmState::Running);
    r.step(); // +300
    EXPECT_EQ(r.t - 1U, last_valid + 300U);
    EXPECT_EQ(r.sm.state(), SmState::Fault);
    EXPECT_NE(r.sm.latchedFaults() & faultBit(FaultId::F4_TargetHandlerTimeout), 0);
}

TEST(StateMachine, REQ_SM_004_InvalidCommandsDoNotRefreshTheTimeout)
{
    SmRig r;
    r.toStandby();
    r.send(OpMode::Torque, 5000);
    r.step();
    for (uint32_t i = 0; i < 400 && r.sm.state() == SmState::Running; ++i) {
        if (r.t % 50U == 0U) {
            r.sm.onTargetCommand({9, 0, 0, 0}, r.t);
        }
        r.step();
    }
    EXPECT_EQ(r.sm.state(), SmState::Fault);
}

TEST(StateMachine, REQ_SM_011_AndSM_014_F4RampsTheCurrentAtRFThenDisables)
{
    SmRig r;
    r.toRunningTorque(10000); // 100 A
    ASSERT_EQ(r.out.algo_cmd.current_cA, 10000);
    // Handler goes silent.
    for (uint32_t i = 0; i < 400 && r.sm.state() == SmState::Running; ++i) {
        r.step();
    }
    ASSERT_EQ(r.sm.state(), SmState::Fault);
    EXPECT_EQ(r.out.response, Response::ControlledRamp);
    EXPECT_TRUE(r.sm.faultStopActive());
    EXPECT_NE(r.out.algo_cmd.flags & ALGO_FLAG_FAULT_STOP, 0);
    EXPECT_EQ(r.out.algo_cmd.mode, static_cast<uint8_t>(OpMode::Torque));
    EXPECT_EQ(r.out.algo_cmd.flags & ALGO_FLAG_DISABLE, 0);
    EXPECT_EQ(r.out.algo_cmd.current_cA, 9700) << "R_F = 3000 A/s = 3 A per 1 ms cycle";

    uint32_t steps = 1;
    while ((r.out.algo_cmd.flags & ALGO_FLAG_DISABLE) == 0U && steps < 200) {
        const int16_t before = r.out.algo_cmd.current_cA;
        r.step();
        ++steps;
        EXPECT_LE(before - r.out.algo_cmd.current_cA, 300) << "never faster than R_F";
    }
    EXPECT_EQ(r.out.algo_cmd.current_cA, 0);
    EXPECT_NE(r.out.algo_cmd.flags & ALGO_FLAG_DISABLE, 0);
    EXPECT_LE(steps, 35U) << "100 A at 3000 A/s finishes in ~34 ms";
}

TEST(StateMachine, REQ_SM_014_FullScaleRampFinishesWithinOneHundredMilliseconds)
{
    SmRig r;
    r.toRunningTorque(30000);
    ASSERT_EQ(r.out.algo_cmd.current_cA, 30000);
    r.in.micro.heartbeat_valid = false; // F7: controlled ramp
    r.step();
    ASSERT_EQ(r.sm.state(), SmState::Fault);
    uint32_t steps = 1;
    while ((r.out.algo_cmd.flags & ALGO_FLAG_DISABLE) == 0U && steps < 300) {
        r.step();
        ++steps;
    }
    EXPECT_LE(steps, 101U);
    EXPECT_GE(steps, 100U);
}

TEST(StateMachine, REQ_SM_014_WithoutOverrideSupportOrAValidS4TheResponseIsImmediateDisable)
{
    {
        SmRig r;
        r.toRunningTorque(10000);
        r.in.supports_fault_stop = false;
        r.in.micro.heartbeat_valid = false; // F7
        r.step();
        EXPECT_EQ(r.sm.state(), SmState::Fault);
        EXPECT_FALSE(r.sm.faultStopActive());
        EXPECT_EQ(r.out.algo_cmd.flags, ALGO_FLAG_DISABLE);
        EXPECT_EQ(r.out.algo_cmd.current_cA, 0);
    }
    {
        SmRig r; // S4 has never been valid
        r.in.algo_valid = false;
        r.in.micro.ready = false;
        r.step(2001);
        EXPECT_EQ(r.sm.state(), SmState::Fault);
        EXPECT_FALSE(r.sm.faultStopActive());
        EXPECT_EQ(r.out.algo_cmd.flags, ALGO_FLAG_DISABLE);
    }
}

TEST(StateMachine, REQ_SM_005_AlgorithmFaultsF1F2AreImmediateDisableInTheSameCycle)
{
    for (const uint8_t bit : {ALGO_FAULT_HEARTBEAT, ALGO_FAULT_CURRENT_MEAS}) {
        SmRig r;
        r.toRunningTorque(5000);
        r.in.algo.faults.bits = bit;
        r.step();
        EXPECT_EQ(r.sm.state(), SmState::Fault);
        EXPECT_EQ(r.out.response, Response::ImmediateDisable);
        EXPECT_EQ(r.out.algo_cmd.flags, ALGO_FLAG_DISABLE);
        EXPECT_EQ(r.out.algo_cmd.current_cA, 0);
        EXPECT_EQ(r.out.algo_cmd.mode, static_cast<uint8_t>(OpMode::Off));
    }
}

TEST(StateMachine, REQ_SM_005_SpeedMeasurementFaultF3DependsOnTheMode)
{
    {
        SmRig r;
        r.toRunningSpeed(2000);
        r.in.algo.faults.bits = ALGO_FAULT_SPEED_MEAS;
        r.step();
        EXPECT_EQ(r.out.response, Response::ImmediateDisable);
        EXPECT_EQ(r.out.algo_cmd.flags, ALGO_FLAG_DISABLE);
    }
    {
        SmRig r;
        r.toRunningTorque(5000);
        r.in.algo.faults.bits = ALGO_FAULT_SPEED_MEAS;
        r.step();
        EXPECT_EQ(r.out.response, Response::ControlledRamp);
        EXPECT_NE(r.out.algo_cmd.flags & ALGO_FLAG_FAULT_STOP, 0);
    }
}

TEST(StateMachine, REQ_SM_005_CmmAndMicroFaultsF5F6AreImmediateDisable)
{
    {
        SmRig r;
        r.toRunningTorque(5000);
        r.in.cmm.fault_active = true;
        r.step();
        EXPECT_EQ(r.sm.state(), SmState::Fault);
        EXPECT_NE(r.out.fault_bits & faultBit(FaultId::F5_CurrentMismatch), 0);
        EXPECT_EQ(r.out.algo_cmd.flags, ALGO_FLAG_DISABLE);
    }
    {
        SmRig r;
        r.toRunningTorque(5000);
        r.in.micro.divergence_fault = true;
        r.step();
        EXPECT_NE(r.out.fault_bits & faultBit(FaultId::F6_MicroDivergence), 0);
        EXPECT_EQ(r.out.algo_cmd.flags, ALGO_FLAG_DISABLE);
    }
    {
        SmRig r;
        r.toRunningTorque(5000);
        r.in.micro.estop_received = true; // 0x011 alone is enough
        r.step();
        EXPECT_NE(r.out.fault_bits & faultBit(FaultId::F6_MicroDivergence), 0);
    }
}

TEST(StateMachine, REQ_SM_005_MicroLinkLossRampsAndMonitorReadyLossForMoreThan150msRaisesF7)
{
    {
        SmRig r;
        r.toRunningTorque(5000);
        r.in.micro.status_valid = false;
        r.step();
        EXPECT_EQ(r.sm.state(), SmState::Fault);
        EXPECT_EQ(r.out.response, Response::ControlledRamp);
        EXPECT_NE(r.out.fault_bits & faultBit(FaultId::F7_MicroLinkLost), 0);
    }
    {
        SmRig r;
        r.toRunningTorque(5000);
        r.in.micro.ready = false;
        r.stepWithHandler(150, r.cmd(OpMode::Torque, 5000));
        EXPECT_EQ(r.sm.state(), SmState::Running) << "a short loss is normal";
        r.stepWithHandler(5, r.cmd(OpMode::Torque, 5000));
        EXPECT_EQ(r.sm.state(), SmState::Fault);
        EXPECT_NE(r.out.fault_bits & faultBit(FaultId::F7_MicroLinkLost), 0);
    }
    {
        // With F6 already raised, ready-lost does not add F7.
        SmRig r;
        r.toRunningTorque(5000);
        r.in.micro.ready = false;
        r.in.micro.divergence_fault = true;
        r.stepWithHandler(300, r.cmd(OpMode::Torque, 5000));
        EXPECT_EQ(r.out.fault_bits & faultBit(FaultId::F7_MicroLinkLost), 0);
        EXPECT_NE(r.out.fault_bits & faultBit(FaultId::F6_MicroDivergence), 0);
    }
}

TEST(StateMachine, REQ_SM_006_ALaterMoreSevereFaultTakesOverTheRamp)
{
    SmRig r;
    r.toRunningTorque(10000);
    r.in.micro.heartbeat_valid = false; // F7: controlled ramp
    r.step(3);
    ASSERT_TRUE(r.sm.faultStopActive());
    EXPECT_GT(r.out.algo_cmd.current_cA, 0);
    r.in.algo.faults.bits = ALGO_FAULT_HEARTBEAT; // F1: immediate
    r.step();
    EXPECT_FALSE(r.sm.faultStopActive());
    EXPECT_EQ(r.out.response, Response::ImmediateDisable);
    EXPECT_EQ(r.out.algo_cmd.flags, ALGO_FLAG_DISABLE);
    EXPECT_EQ(r.out.algo_cmd.current_cA, 0);
}

TEST(StateMachine, REQ_SM_005_F8CmmShutdownGoesToSafeStopAndStaysThere)
{
    SmRig r;
    r.toRunningTorque(5000);
    r.in.cmm.shutdown_requested = true;
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::SafeStop);
    EXPECT_EQ(r.out.algo_cmd.flags, ALGO_FLAG_DISABLE);

    // Latched: clean inputs, a reset request and a fresh command change nothing.
    r.in.cmm.shutdown_requested = false;
    r.sm.requestReset();
    r.send(OpMode::Torque, 1000);
    r.step(2000);
    EXPECT_EQ(r.sm.state(), SmState::SafeStop);
    EXPECT_EQ(r.out.algo_cmd.flags, ALGO_FLAG_DISABLE);
    EXPECT_EQ(r.out.algo_cmd.current_cA, 0);
}

TEST(StateMachine, REQ_SM_005_FaultRecoveryNeedsConditionsClearFiveHundredMsAndAReset)
{
    SmRig r;
    r.toRunningTorque(5000);
    r.in.algo.faults.bits = ALGO_FAULT_HEARTBEAT;
    r.step();
    ASSERT_EQ(r.sm.state(), SmState::Fault);
    r.in.algo.faults.bits = 0;

    // Clear but no reset requested: stays in FAULT.
    r.step(800);
    EXPECT_EQ(r.sm.state(), SmState::Fault);

    // Reset requested: the clear timer has already run, so recovery is immediate.
    r.sm.requestReset();
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Standby);
    EXPECT_EQ(r.sm.latchedFaults(), 0U);
    EXPECT_EQ(r.out.algo_cmd.flags & ALGO_FLAG_DISABLE, 0) << "drive enabled again in STANDBY";
}

TEST(StateMachine, REQ_SM_005_ResetBeforeFiveHundredMsOfClearIsNotEnough)
{
    SmRig r;
    r.toRunningTorque(5000);
    r.in.algo.faults.bits = ALGO_FAULT_HEARTBEAT;
    r.step();
    r.in.algo.faults.bits = 0;
    r.sm.requestReset();
    r.step(499);
    EXPECT_EQ(r.sm.state(), SmState::Fault);
    r.step(2);
    EXPECT_EQ(r.sm.state(), SmState::Standby);
}

TEST(StateMachine, REQ_SM_005_ResetRequestOutsideFaultIsIgnoredAndDoesNotArmALaterFault)
{
    SmRig r;
    r.toRunningTorque(5000);
    r.sm.requestReset(); // RUNNING: must not stay armed
    r.step();
    r.in.algo.faults.bits = ALGO_FAULT_HEARTBEAT;
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Fault);
    EXPECT_FALSE(r.out.cmm_reset_request);
    r.in.algo.faults.bits = 0;
    r.step(1000);
    EXPECT_EQ(r.sm.state(), SmState::Fault) << "no auto-recovery without a reset request made in FAULT";
}

TEST(StateMachine, REQ_SM_005_ResetIsNotAcceptedWhileTheConditionPersists)
{
    SmRig r;
    r.toRunningTorque(5000);
    r.in.algo.faults.bits = ALGO_FAULT_HEARTBEAT;
    r.step();
    r.sm.requestReset();
    r.step(1000);
    EXPECT_EQ(r.sm.state(), SmState::Fault);
}

TEST(StateMachine, REQ_SM_007_ThreeFaultEntriesWithinTenSecondsEscalateToSafeStop)
{
    SmRig r;
    r.toStandby();
    for (int entry = 1; entry <= 3; ++entry) {
        r.in.algo.faults.bits = ALGO_FAULT_HEARTBEAT;
        r.step();
        r.in.algo.faults.bits = 0;
        if (entry < 3) {
            ASSERT_EQ(r.sm.state(), SmState::Fault) << "entry " << entry;
            r.sm.requestReset();
            r.step(501);
            ASSERT_EQ(r.sm.state(), SmState::Standby) << "after entry " << entry;
        }
    }
    EXPECT_EQ(r.sm.state(), SmState::SafeStop);
    EXPECT_EQ(r.out.algo_cmd.flags, ALGO_FLAG_DISABLE);
    // SAFE_STOP is latched.
    r.sm.requestReset();
    r.step(2000);
    EXPECT_EQ(r.sm.state(), SmState::SafeStop);
}

TEST(StateMachine, REQ_SM_007_FaultEntriesMoreThanTenSecondsApartDoNotEscalate)
{
    SmRig r;
    r.toStandby();
    for (int entry = 1; entry <= 3; ++entry) {
        r.in.algo.faults.bits = ALGO_FAULT_HEARTBEAT;
        r.step();
        r.in.algo.faults.bits = 0;
        ASSERT_EQ(r.sm.state(), SmState::Fault) << "entry " << entry;
        r.sm.requestReset();
        r.step(5600); // reset, then idle: entries ~5.6 s apart, third is > 10 s after the first
        ASSERT_EQ(r.sm.state(), SmState::Standby);
    }
}

TEST(StateMachine, REQ_SM_009_OffInTorqueModeRampsTheCurrentThenStandbyWithNoSpeedCondition)
{
    SmRig r;
    r.toRunningTorque(10000);
    ASSERT_EQ(r.out.algo_cmd.current_cA, 10000);
    r.in.algo.actuals.speed_rpm = 3000; // shaft still turning

    r.send(OpMode::Off);
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Stopping);
    EXPECT_EQ(r.out.algo_cmd.mode, static_cast<uint8_t>(OpMode::Torque));
    EXPECT_EQ(r.out.algo_cmd.current_cA, 9950) << "A8 = 500 A/s = 0.5 A per cycle";

    uint32_t steps = 1;
    while (r.sm.state() == SmState::Stopping && steps < 400) {
        r.step();
        ++steps;
    }
    EXPECT_EQ(r.sm.state(), SmState::Standby);
    EXPECT_EQ(r.out.algo_cmd.current_cA, 0);
    EXPECT_NEAR(static_cast<double>(steps), 200.0, 3.0) << "100 A / 500 A/s = 200 ms";
}

TEST(StateMachine, REQ_SM_009_OffInSpeedModeWaitsForTheShaftToSlowBelowFiftyRpm)
{
    SmRig r;
    r.toRunningSpeed(1000);
    r.in.algo.actuals.speed_rpm = 900;
    r.stepWithHandler(300, r.cmd(OpMode::Speed, 0, 1000));
    r.send(OpMode::Off);
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Stopping);
    EXPECT_EQ(r.out.algo_cmd.mode, static_cast<uint8_t>(OpMode::Speed));

    r.stepWithHandler(500, r.cmd(OpMode::Off)); // speed reference reached 0, but the shaft is still at 900 rpm
    EXPECT_EQ(r.sm.state(), SmState::Stopping);
    EXPECT_EQ(r.out.algo_cmd.speed_rpm, 0);

    r.in.algo.actuals.speed_rpm = 50; // not below 50
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Stopping);
    r.in.algo.actuals.speed_rpm = -49;
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Standby);
}

TEST(StateMachine, REQ_SM_010_NonOffCommandsInStoppingAreDeferredButRefreshTheTimeout)
{
    SmRig r;
    r.toRunningTorque(10000);
    r.send(OpMode::Off);
    r.step();
    ASSERT_EQ(r.sm.state(), SmState::Stopping);
    r.send(OpMode::Torque, 3000);
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Stopping);
    EXPECT_EQ(r.sm.deferredCommands(), 1U);
    EXPECT_EQ(r.sm.modeRejections(), 0U);
    EXPECT_LT(r.out.algo_cmd.current_cA, 10000) << "the stop continues";
}

TEST(StateMachine, REQ_SM_005_ThreeConsecutiveCycleOverrunsRaiseF10WithAControlledRamp)
{
    SmRig r;
    r.toRunningTorque(5000);
    r.in.cycle_overruns = 2;
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Running);
    r.in.cycle_overruns = 3;
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Fault);
    EXPECT_NE(r.out.fault_bits & faultBit(FaultId::F10_CycleOverrun), 0);
    EXPECT_EQ(r.out.response, Response::ControlledRamp);
}

TEST(StateMachine, OffInStandbyAndAfterAModeRejectionNeedsNoStateChange)
{
    SmRig r;
    r.toStandby();
    r.send(OpMode::Off);
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Standby);
    EXPECT_EQ(r.sm.invalidCommands(), 0U);
}

TEST(StateMachine, REQ_SM_003_EveryOutOfRangeBoundIsRejected)
{
    SmRig r;
    r.toStandby();
    const TargetCommand bad[] = {{1, 0, -30001, 0}, {1, 0, 0, 30001}, {1, 0, 0, -30001}, {1, 0, 30001, 0}, {3, 0, 0, 0}};
    uint32_t expected = 0;
    for (const TargetCommand& c : bad) {
        r.sm.onTargetCommand(c, r.t);
        r.step();
        EXPECT_EQ(r.sm.invalidCommands(), ++expected);
        EXPECT_EQ(r.sm.state(), SmState::Standby);
    }
    r.sm.onTargetCommand({1, 0, -30000, 0}, r.t); // exactly at the limit is valid
    r.step();
    EXPECT_EQ(r.sm.state(), SmState::Running);
}

TEST(StateMachine, REQ_SM_013_EachMissingReadinessConditionDefersTheRunCommand)
{
    for (int missing = 0; missing < 3; ++missing) {
        SmRig r;
        r.toStandby();
        r.in.micro.ready = missing != 0;
        r.in.micro.status_valid = missing != 1;
        r.in.micro.heartbeat_valid = missing != 2;
        r.send(OpMode::Torque, 1000);
        r.step();
        EXPECT_NE(r.sm.state(), SmState::Running) << "condition " << missing; // (a lost link also raises F7)
        EXPECT_EQ(r.sm.deferredCommands(), 1U) << "condition " << missing;
    }
}

TEST(StateMachine, REQ_SM_013_InitNeedsAValidAlgorithmOutputToo)
{
    SmRig r;
    r.in.algo_valid = false;
    r.step(20);
    EXPECT_EQ(r.sm.state(), SmState::Init);
}

TEST(StateMachine, REQ_SM_003_SpeedStartWithoutAnAlgorithmOutputStartsTheReferenceAtZero)
{
    SmRig r;
    r.toStandby();
    r.in.algo_valid = false;
    r.send(OpMode::Speed, 0, 3000);
    r.step();
    ASSERT_EQ(r.sm.state(), SmState::Running);
    EXPECT_LE(r.out.algo_cmd.speed_rpm, 5);
}

TEST(StateMachine, REQ_SM_010_F13NeedsTheDeadlineAnAlgorithmOutputAndAShaftStillTurning)
{
    // Off at a 1000 rpm reference: deadline = 1000/5000 s + 1 s = 1200 ms.
    auto stopping = [](SmRig& r) {
        r.toRunningSpeed(1000);
        r.stepWithHandler(300, r.cmd(OpMode::Speed, 0, 1000));
        r.in.algo.actuals.speed_rpm = 900;
        r.send(OpMode::Off);
        r.step();
        ASSERT_EQ(r.sm.state(), SmState::Stopping);
    };
    {   // The shaft drops below 50 rpm exactly at the deadline: no F13, a normal stop.
        SmRig r;
        stopping(r);
        r.stepWithHandler(1199, r.cmd(OpMode::Off)); // one step short of the deadline
        EXPECT_EQ(r.sm.state(), SmState::Stopping);
        r.in.algo.actuals.speed_rpm = 10;
        r.step();
        EXPECT_EQ(r.sm.state(), SmState::Standby);
        EXPECT_EQ(r.sm.latchedFaults() & faultBit(FaultId::F13_StopNotAchieved), 0);
    }
    {   // No algorithm output at the deadline: F13 cannot be judged.
        SmRig r;
        stopping(r);
        r.in.algo_valid = false;
        r.stepWithHandler(1300, r.cmd(OpMode::Off));
        EXPECT_EQ(r.sm.latchedFaults() & faultBit(FaultId::F13_StopNotAchieved), 0);
    }
    {   // Still turning at the deadline: F13.
        SmRig r;
        stopping(r);
        r.stepWithHandler(1300, r.cmd(OpMode::Off));
        EXPECT_NE(r.sm.latchedFaults() & faultBit(FaultId::F13_StopNotAchieved), 0);
    }
}

TEST(StateMachine, REQ_SM_003_ARampStepLargerThanTheRemainingDistanceLandsExactlyOnTheTarget)
{
    SmRig r;
    r.toStandby();
    r.send(OpMode::Torque, 30); // 0.3 A: one 0.5 A step would overshoot
    r.step();
    r.step();
    EXPECT_EQ(r.out.algo_cmd.current_cA, 30);
    r.stepWithHandler(5, r.cmd(OpMode::Torque, 30));
    EXPECT_EQ(r.out.algo_cmd.current_cA, 30);
}

TEST(StateMachine, REQ_SM_014_AnOutOfRangeAlgorithmReferenceIsNeverUsedAsTheRampStart)
{
    for (const int16_t s4 : {int16_t{31000}, int16_t{-31000}}) {
        SmRig r;
        r.in.micro.ready = false;
        r.in.algo.current_ref_cA = s4; // outside A4: not a valid S4 (the rig's echo is bypassed)
        r.in.algo.actuals.flags = static_cast<uint8_t>(DRIVE_FLAG_OP | DRIVE_FLAG_STATUS_OK | DRIVE_FLAG_OUTPUT_DISABLED);
        for (int i = 0; i < 2100; ++i) { // INIT timeout -> F7 (a controlled ramp would need a valid S4)
            r.out = r.sm.step(r.t++, r.in);
        }
        EXPECT_EQ(r.sm.state(), SmState::Fault);
        EXPECT_FALSE(r.sm.faultStopActive()) << "S4 = " << s4;
    }
}

TEST(StateMachine, REQ_SM_014_S4InvalidInTheFaultCycleGivesImmediateDisableEvenAfterAnEarlierValidS4)
{
    // A valid 50 A reference first; then S4 goes out of range in the cycle the fault arrives.
    // The older valid S4 must not be used as the ramp start (§7.2 rules 3 and 5).
    SmRig r;
    r.toRunningTorque(5000);
    ASSERT_EQ(r.out.algo_cmd.current_cA, 5000);
    r.in.algo.current_ref_cA = 31000;   // invalid in this cycle (the rig's echo is bypassed)
    r.in.micro.heartbeat_valid = false; // F7: would be a controlled ramp
    r.out = r.sm.step(r.t++, r.in);
    EXPECT_EQ(r.sm.state(), SmState::Fault);
    EXPECT_FALSE(r.sm.faultStopActive());
    EXPECT_EQ(r.out.algo_cmd.current_cA, 0);
    EXPECT_EQ(r.out.algo_cmd.flags, ALGO_FLAG_DISABLE);
}

TEST(FaultManager, REQ_SM_005_ClearTimerOnlyRunsWhileNoConditionIsActive)
{
    FaultManager fm;
    fm.update(faultBit(FaultId::F1_AlgoHeartbeat), 0);
    EXPECT_FALSE(fm.conditionsClearFor(1000, 500)) << "a condition is active";
    fm.update(0, 1000);
    EXPECT_FALSE(fm.conditionsClearFor(1100, 500));
    EXPECT_TRUE(fm.conditionsClearFor(1500, 500));
}

} // namespace

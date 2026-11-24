// SampleRing + DivergenceMonitor, spec §3 rule 6 and §6. REQ-AGE-003,
// REQ-DIV-001..004.

#include "DivergenceMonitor.hpp"
#include "SampleRing.hpp"

#include <gtest/gtest.h>

namespace {

using namespace omni::micro;

DivergenceSample sample(bool valid, float r, float m, bool ramp = false)
{
    DivergenceSample s;
    s.valid = valid;
    s.reported = r;
    s.measured = m;
    s.fault_ramp_context = ramp;
    return s;
}

// ---- SampleRing ----------------------------------------------------------------------

TEST(SampleRing, REQ_AGE_003_LookupReturnsTheSampleTakenAtTheRequestedTime)
{
    SampleRing ring;
    for (uint32_t t = 100; t < 140; ++t) {
        SensorSample s;
        s.time_ms = t;
        s.current_a = static_cast<float>(t);
        s.ok = true;
        ring.push(s);
    }
    EXPECT_EQ(ring.size(), SampleRing::DEPTH);

    SensorSample out;
    ASSERT_TRUE(ring.lookup(130, out));
    EXPECT_EQ(out.time_ms, 130U);
    EXPECT_FLOAT_EQ(out.current_a, 130.0F);

    ASSERT_TRUE(ring.lookup(139, out)); // the latest
    EXPECT_EQ(out.time_ms, 139U);
    ASSERT_TRUE(ring.lookup(108, out)); // the oldest still held (32 deep: 108..139)
    EXPECT_EQ(out.time_ms, 108U);
}

TEST(SampleRing, REQ_AGE_003_HistoryThatIsTooOldOrNotYetPresentIsNotFound)
{
    SampleRing ring;
    SensorSample out;
    EXPECT_FALSE(ring.lookup(0, out)) << "empty ring";
    for (uint32_t t = 100; t < 140; ++t) {
        SensorSample s;
        s.time_ms = t;
        ring.push(s);
    }
    EXPECT_FALSE(ring.lookup(106, out)) << "older than 32 ms of history";
    EXPECT_FALSE(ring.lookup(141, out)) << "newer than the latest sample";
}

TEST(SampleRing, LookupWorksAcrossAClockWrap)
{
    SampleRing ring;
    const uint32_t start = 0xFFFFFFF0U;
    for (uint32_t i = 0; i < 32; ++i) {
        SensorSample s;
        s.time_ms = start + i; // wraps through 0
        s.current_a = static_cast<float>(i);
        ring.push(s);
    }
    SensorSample out;
    ASSERT_TRUE(ring.lookup(start + 20U, out));
    EXPECT_FLOAT_EQ(out.current_a, 20.0F);
}

// ---- Tolerance ---------------------------------------------------------------------------

TEST(Divergence, REQ_DIV_002_ToleranceUsesTheSmallerMagnitudeAndTheCap)
{
    const DivergenceMonitor cur(CURRENT_PARAMS);
    // abs 2.0 + 10% * min(|R|,|M|) + slew 2.0
    EXPECT_NEAR(static_cast<double>(cur.tolerance(50.0F, 50.0F, false)), 9.0, 1e-4);
    // A wrong (huge) value cannot widen its own tolerance: min(5, 200) = 5.
    EXPECT_NEAR(static_cast<double>(cur.tolerance(200.0F, 5.0F, false)), 4.5, 1e-4);
    EXPECT_NEAR(static_cast<double>(cur.tolerance(5.0F, 200.0F, false)), 4.5, 1e-4);
    // Capped at 10 A.
    EXPECT_NEAR(static_cast<double>(cur.tolerance(300.0F, 300.0F, false)), 10.0, 1e-4);

    const DivergenceMonitor spd(SPEED_PARAMS);
    // abs 50 + 5% * 1000 + slew 20 = 120
    EXPECT_NEAR(static_cast<double>(spd.tolerance(1000.0F, 1000.0F, false)), 120.0, 1e-3);
    EXPECT_NEAR(static_cast<double>(spd.tolerance(30000.0F, 30000.0F, false)), 500.0, 1e-3);
}

TEST(Divergence, REQ_DIV_007_FaultRampContextWidensTheCurrentAllowanceToTwelveAmpsCapTwenty)
{
    const DivergenceMonitor cur(CURRENT_PARAMS);
    // 2 + 10 + 12 = 24 -> capped at 20 A.
    EXPECT_NEAR(static_cast<double>(cur.tolerance(100.0F, 100.0F, true)), 20.0, 1e-4);
    // Small currents: 2 + 0.5 + 12 = 14.5 (not capped).
    EXPECT_NEAR(static_cast<double>(cur.tolerance(5.0F, 5.0F, true)), 14.5, 1e-4);
    // Outside the context the normal allowance applies.
    EXPECT_NEAR(static_cast<double>(cur.tolerance(5.0F, 5.0F, false)), 4.5, 1e-4);

    // The speed parameters do not change in the ramp context.
    const DivergenceMonitor spd(SPEED_PARAMS);
    EXPECT_FLOAT_EQ(spd.tolerance(1000.0F, 1000.0F, true), spd.tolerance(1000.0F, 1000.0F, false));
}

// ---- State machine -----------------------------------------------------------------------

class DivergenceTest : public ::testing::Test {
protected:
    DivergenceMonitor mon{CURRENT_PARAMS};
    uint32_t t = 0;

    // One 10 ms monitor cycle.
    void step(const DivergenceSample& s)
    {
        mon.update(s, t);
        t += 10;
    }
    void steps(uint32_t n, const DivergenceSample& s)
    {
        for (uint32_t i = 0; i < n; ++i) {
            step(s);
        }
    }
    void settle() { steps(3, sample(true, 20.0F, 20.0F)); }
};

TEST_F(DivergenceTest, REQ_DIV_001_StartsHealthyAndNeedsAValidAgreeingComparisonToBecomeReady)
{
    EXPECT_EQ(mon.state(), MonitorState::Healthy);
    EXPECT_FALSE(mon.hasValidComparison());
    step(sample(true, 20.0F, 20.0F));
    EXPECT_TRUE(mon.hasValidComparison());
}

TEST_F(DivergenceTest, StartUpWithNoDataDoesNotLatchAFault)
{
    // A peer that has not started sending yet must not fault the micro (spec §6.2).
    steps(100, sample(false, 0.0F, 0.0F)); // 1 s of nothing
    EXPECT_EQ(mon.state(), MonitorState::Healthy);
    EXPECT_FALSE(mon.hasValidComparison());
}

TEST_F(DivergenceTest, REQ_DIV_003_DivergenceForOneHundredMillisecondsLatchesFault)
{
    settle();
    const DivergenceSample bad = sample(true, 50.0F, 20.0F); // 30 A apart
    step(bad);                                               // t0: Suspect
    EXPECT_EQ(mon.state(), MonitorState::Suspect);
    steps(9, bad); // 90 ms
    EXPECT_EQ(mon.state(), MonitorState::Suspect);
    step(bad); // 100 ms
    EXPECT_EQ(mon.state(), MonitorState::Fault);
    EXPECT_EQ(mon.reason(), FaultReason::Divergence);
}

TEST_F(DivergenceTest, REQ_DIV_003_ShortDivergenceRecoversWithoutFault)
{
    settle();
    steps(9, sample(true, 50.0F, 20.0F));
    EXPECT_EQ(mon.state(), MonitorState::Suspect);
    step(sample(true, 20.0F, 20.0F));
    EXPECT_EQ(mon.state(), MonitorState::Healthy);
    // The timers restarted: another 90 ms of divergence is again below the limit.
    steps(9, sample(true, 50.0F, 20.0F));
    EXPECT_EQ(mon.state(), MonitorState::Suspect);
}

TEST_F(DivergenceTest, REQ_DIV_003_InvalidDataForFiftyMillisecondsLatchesFault)
{
    settle();
    const DivergenceSample invalid = sample(false, 0.0F, 0.0F);
    steps(5, invalid); // 0..40 ms
    EXPECT_EQ(mon.state(), MonitorState::Suspect);
    step(invalid); // 50 ms
    EXPECT_EQ(mon.state(), MonitorState::Fault);
    EXPECT_EQ(mon.reason(), FaultReason::DataInvalid);
}

TEST_F(DivergenceTest, REQ_DIV_003_AlternatingDivergentAndInvalidCannotStayInSuspectForever)
{
    settle();
    const DivergenceSample invalid = sample(false, 0.0F, 0.0F);
    const DivergenceSample diverge = sample(true, 50.0F, 20.0F);
    for (int i = 0; i < 6; ++i) {
        step(diverge);
        step(invalid);
    }
    // 100 ms of "abnormal", neither timer alone ran long enough except the 100 ms one.
    EXPECT_EQ(mon.state(), MonitorState::Fault);
    EXPECT_EQ(mon.reason(), FaultReason::Divergence);
}

TEST_F(DivergenceTest, REQ_DIV_004_FaultIsLatchedEvenWhenTheDataRecovers)
{
    settle();
    steps(11, sample(true, 50.0F, 20.0F));
    ASSERT_EQ(mon.state(), MonitorState::Fault);
    steps(100, sample(true, 20.0F, 20.0F));
    EXPECT_EQ(mon.state(), MonitorState::Fault);
}

TEST_F(DivergenceTest, REQ_DIV_004_ResetNeedsFiveHundredMillisecondsOfValidAgreement)
{
    settle();
    steps(11, sample(true, 50.0F, 20.0F));
    ASSERT_EQ(mon.state(), MonitorState::Fault);

    const DivergenceSample good = sample(true, 20.0F, 20.0F);
    step(good); // recovery starts at this update
    const uint32_t start = t - 10U;
    steps(48, good);
    EXPECT_FALSE(mon.recoveryConditionMet(start + 490U));
    EXPECT_FALSE(mon.applyReset(start + 490U)) << "reset must not be reported APPLIED early";
    EXPECT_EQ(mon.state(), MonitorState::Fault);

    EXPECT_TRUE(mon.recoveryConditionMet(start + 500U));
    EXPECT_TRUE(mon.applyReset(start + 500U));
    EXPECT_EQ(mon.state(), MonitorState::Healthy);
    EXPECT_EQ(mon.reason(), FaultReason::None);
    EXPECT_FALSE(mon.hasValidComparison()) << "must earn a new valid comparison after a reset";
}

TEST_F(DivergenceTest, REQ_DIV_004_ARelapseRestartsTheRecoveryTimer)
{
    settle();
    steps(11, sample(true, 50.0F, 20.0F));
    ASSERT_EQ(mon.state(), MonitorState::Fault);
    steps(40, sample(true, 20.0F, 20.0F)); // 400 ms
    step(sample(true, 50.0F, 20.0F));      // diverges once
    const uint32_t restart = t;
    step(sample(true, 20.0F, 20.0F));
    steps(45, sample(true, 20.0F, 20.0F));
    EXPECT_FALSE(mon.recoveryConditionMet(restart + 450U));
    EXPECT_TRUE(mon.recoveryConditionMet(restart + 500U));
}

TEST_F(DivergenceTest, REQ_DIV_002_AgreementJustInsideToleranceDoesNotDiverge)
{
    settle();
    // 20 A: tol = 2 + 2 + 2 = 6 A. 5.9 A apart is fine, 6.5 A is not.
    steps(30, sample(true, 25.9F, 20.0F));
    EXPECT_EQ(mon.state(), MonitorState::Healthy);
    steps(11, sample(true, 26.5F, 20.0F));
    EXPECT_EQ(mon.state(), MonitorState::Fault);
}

} // namespace

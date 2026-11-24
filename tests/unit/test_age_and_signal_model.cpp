// REQ-AGE-001, REQ-AGE-002, REQ-SIM-001.

#include "age.hpp"
#include "signal_model.hpp"

#include <gtest/gtest.h>

namespace {

using namespace omni;

TEST(Age, REQ_AGE_001_EncodingFollowsTheContract)
{
    EXPECT_EQ(encodeAge(0), 0U);
    EXPECT_EQ(encodeAge(250), 250U);
    EXPECT_EQ(encodeAge(251), AGE_UNKNOWN);
    EXPECT_TRUE(ageByteValid(0));
    EXPECT_TRUE(ageByteValid(250));
    for (unsigned a = 251; a <= 255; ++a) {
        EXPECT_FALSE(ageByteValid(static_cast<uint8_t>(a))) << "age " << a << " is reserved/unknown";
    }
}

TEST(Age, REQ_AGE_001_ReservedAndUnknownAgesAreInvalid)
{
    for (unsigned a = 251; a <= 255; ++a) {
        EXPECT_FALSE(effectiveAge(static_cast<uint8_t>(a), 100, 100).valid);
    }
}

TEST(Age, REQ_AGE_002_EffectiveAgeIsStampPlusA10PlusTimeSinceReception)
{
    const EffectiveAge a = effectiveAge(3, 110, 104); // 3 + 2 + 6
    EXPECT_TRUE(a.valid);
    EXPECT_EQ(a.age_ms, 11U);
}

TEST(Age, REQ_AGE_002_OlderThanTwentyMillisecondsIsInvalid)
{
    EXPECT_TRUE(effectiveAge(1, 117, 100).valid);  // 1 + 2 + 17 = 20 -> still valid
    EXPECT_EQ(effectiveAge(1, 117, 100).age_ms, 20U);
    EXPECT_FALSE(effectiveAge(1, 118, 100).valid); // 21
}

TEST(Age, EffectiveAgeIsCorrectAcrossAClockWrap)
{
    const uint32_t rx = 0xFFFFFFFCU;
    const EffectiveAge a = effectiveAge(1, 4, rx); // 8 ms later, across the wrap
    EXPECT_TRUE(a.valid);
    EXPECT_EQ(a.age_ms, 1U + 2U + 8U);
}

TEST(SignalModel, REQ_SIM_001_DelayLineReturnsTheValuePushedDCyclesAgo)
{
    static_assert(ALIGNMENT_DELAY_CYCLES == 2U);
    ReferenceDelayLine d;
    EXPECT_FLOAT_EQ(d.delayed(), 0.0F);
    d.push(1.0F);
    EXPECT_FLOAT_EQ(d.delayed(), 0.0F);
    d.push(2.0F);
    EXPECT_FLOAT_EQ(d.delayed(), 0.0F);
    d.push(3.0F);
    EXPECT_FLOAT_EQ(d.delayed(), 1.0F);
    d.push(4.0F);
    EXPECT_FLOAT_EQ(d.delayed(), 2.0F);
    d.push(5.0F);
    EXPECT_FLOAT_EQ(d.delayed(), 3.0F);
}

TEST(SignalModel, REQ_SIM_001_PhaseRmsIsMagnitudeOverRootTwo)
{
    EXPECT_NEAR(static_cast<double>(phaseRmsFromQAxis(100.0F)), 70.7106781, 1e-4);
    EXPECT_NEAR(static_cast<double>(phaseRmsFromQAxis(-100.0F)), 70.7106781, 1e-4);
    EXPECT_FLOAT_EQ(phaseRmsFromQAxis(0.0F), 0.0F);
}

} // namespace

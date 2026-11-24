// Public-API compatibility checks for the working CurrentMismatchMonitor header.
// The working header must keep the supplied public interface (spec §5.1);
// these checks fail to compile or fail at runtime if an enum value, field
// type or public signature drifts.

#include "CurrentMismatchMonitor.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <type_traits>

namespace {

TEST(HeaderApi, FaultStateEnumeratorsKeepSuppliedOrder)
{
    static_assert(std::is_same_v<std::underlying_type_t<FaultState>, uint8_t>);
    EXPECT_EQ(static_cast<uint8_t>(FaultState::Normal), 0U);
    EXPECT_EQ(static_cast<uint8_t>(FaultState::CurrentMismatchDetected), 1U);
    EXPECT_EQ(static_cast<uint8_t>(FaultState::FaultReported), 2U);
    EXPECT_EQ(static_cast<uint8_t>(FaultState::WaitingForAcknowledgement), 3U);
    EXPECT_EQ(static_cast<uint8_t>(FaultState::ShutdownLatched), 4U);
}

TEST(HeaderApi, ShutdownCommandEnumeratorsKeepSuppliedOrder)
{
    static_assert(std::is_same_v<std::underlying_type_t<ShutdownCommand>, uint8_t>);
    EXPECT_EQ(static_cast<uint8_t>(ShutdownCommand::None), 0U);
    EXPECT_EQ(static_cast<uint8_t>(ShutdownCommand::RequestShutdown), 1U);
}

TEST(HeaderApi, InputAndOutputFieldTypesMatchSuppliedHeader)
{
    static_assert(std::is_same_v<decltype(CurrentMonitorInputs::target_current_amps), float>);
    static_assert(std::is_same_v<decltype(CurrentMonitorInputs::control_algorithm_current_amps), float>);
    static_assert(std::is_same_v<decltype(CurrentMonitorInputs::motor_reported_current_amps), float>);
    static_assert(std::is_same_v<decltype(CurrentMonitorInputs::target_handler_fault_acknowledged), bool>);
    static_assert(std::is_same_v<decltype(CurrentMonitorInputs::reset_fault_request), bool>);
    static_assert(std::is_same_v<decltype(CurrentMonitorInputs::time_ms), uint32_t>);

    static_assert(std::is_same_v<decltype(CurrentMonitorOutputs::fault_state), FaultState>);
    static_assert(std::is_same_v<decltype(CurrentMonitorOutputs::fault_indicator_lamp_on), bool>);
    static_assert(std::is_same_v<decltype(CurrentMonitorOutputs::current_mismatch_fault_active), bool>);
    static_assert(std::is_same_v<decltype(CurrentMonitorOutputs::fault_message_request), bool>);
    static_assert(std::is_same_v<decltype(CurrentMonitorOutputs::shutdown_command), ShutdownCommand>);

    // Aggregate initialisation in declaration order still works for callers.
    const CurrentMonitorInputs in{1.0F, 2.0F, 3.0F, true, false, 42U};
    EXPECT_FLOAT_EQ(in.motor_reported_current_amps, 3.0F);
    EXPECT_EQ(in.time_ms, 42U);
}

TEST(HeaderApi, PublicMemberFunctionSignaturesMatchSuppliedHeader)
{
    static_assert(std::is_same_v<decltype(&CurrentMismatchMonitor::update),
                                 void (CurrentMismatchMonitor::*)(const CurrentMonitorInputs&)>);
    static_assert(std::is_same_v<decltype(&CurrentMismatchMonitor::getOutputs),
                                 CurrentMonitorOutputs (CurrentMismatchMonitor::*)() const>);
    static_assert(std::is_default_constructible_v<CurrentMismatchMonitor>);
    SUCCEED();
}

} // namespace

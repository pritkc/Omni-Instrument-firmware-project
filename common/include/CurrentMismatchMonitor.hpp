#pragma once

#include <cstdint>

enum class FaultState : uint8_t
{
    Normal,
    CurrentMismatchDetected,
    FaultReported,
    WaitingForAcknowledgement,
    ShutdownLatched
};

enum class ShutdownCommand : uint8_t
{
    None,
    RequestShutdown
};

struct CurrentMonitorInputs
{
    float target_current_amps;
    float control_algorithm_current_amps;
    float motor_reported_current_amps;

    bool target_handler_fault_acknowledged;
    bool reset_fault_request;

    uint32_t time_ms;
};

struct CurrentMonitorOutputs
{
    FaultState fault_state;

    bool fault_indicator_lamp_on;
    bool current_mismatch_fault_active;
    bool fault_message_request;

    ShutdownCommand shutdown_command;
};

class CurrentMismatchMonitor
{
public:
    CurrentMismatchMonitor();

    void update(const CurrentMonitorInputs& inputs);

    CurrentMonitorOutputs getOutputs() const;

private:
    // Original constants (unchanged).
    static constexpr float CURRENT_MISMATCH_THRESHOLD_AMPS = 2.0f;
    static constexpr uint32_t MISMATCH_DEBOUNCE_TIME_MS = 100;
    static constexpr uint32_t FAULT_ACK_TIMEOUT_MS = 500;
    // Added constants (provisional, spec §5.4).
    static constexpr uint32_t RESOLVE_DEADLINE_MS = 500;
    static constexpr uint32_t RECOVERY_HEALTHY_MS = 100;
    static constexpr float CURRENT_RANGE_LIMIT_AMPS = 300.0f;

    // True when an input is invalid (non-finite / out of range) or the
    // algorithm and drive currents disagree by more than the threshold.
    bool currentMismatchDetected(const CurrentMonitorInputs& inputs) const;
    // Implemented but deliberately NOT used to suppress detection (spec §5.3).
    bool nonzeroCurrentCommanded(const CurrentMonitorInputs& inputs) const;

    void enterState(FaultState new_state, uint32_t time_ms);
    void updateWaitingForAcknowledgement(const CurrentMonitorInputs& inputs, bool abnormal);

    FaultState fault_state_;

    uint32_t state_entry_time_ms_;
    uint32_t mismatch_start_time_ms_;

    bool mismatch_timer_active_;

    // Added private state (spec §5.4); each member has one purpose.
    bool fault_acknowledged_;
    uint32_t ack_time_ms_;
    bool previous_ack_input_;
    bool healthy_timer_active_;
    uint32_t healthy_start_time_ms_;

    CurrentMonitorOutputs outputs_;
};

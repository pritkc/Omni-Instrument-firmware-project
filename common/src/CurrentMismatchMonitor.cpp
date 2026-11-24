#include "CurrentMismatchMonitor.hpp"

#include "coverage.hpp"

#include <cmath>

CurrentMismatchMonitor::CurrentMismatchMonitor()
    : fault_state_(FaultState::Normal),
      state_entry_time_ms_(0),
      mismatch_start_time_ms_(0),
      mismatch_timer_active_(false),
      fault_acknowledged_(false),
      ack_time_ms_(0),
      previous_ack_input_(false),
      healthy_timer_active_(false),
      healthy_start_time_ms_(0),
      outputs_{FaultState::Normal, false, false, false, ShutdownCommand::None}
{
}

CurrentMonitorOutputs CurrentMismatchMonitor::getOutputs() const
{
    return outputs_;
}

bool CurrentMismatchMonitor::currentMismatchDetected(const CurrentMonitorInputs& inputs) const
{
    const float values[3] = {inputs.target_current_amps, inputs.control_algorithm_current_amps,
                             inputs.motor_reported_current_amps};
    for (const float v : values) {
        if (!std::isfinite(v) || std::fabs(v) > CURRENT_RANGE_LIMIT_AMPS) {
            return true; // invalid input is abnormal in every state and mode
        }
    }
    const float diff = std::fabs(inputs.control_algorithm_current_amps - inputs.motor_reported_current_amps);
    return diff > CURRENT_MISMATCH_THRESHOLD_AMPS;
}

// Implemented but deliberately never called: it must not suppress detection (spec §5.3, H11).
OMNI_NO_COVERAGE bool CurrentMismatchMonitor::nonzeroCurrentCommanded(const CurrentMonitorInputs& inputs) const
{
    return std::fabs(inputs.target_current_amps) > 0.0f;
}

void CurrentMismatchMonitor::enterState(FaultState new_state, uint32_t time_ms)
{
    fault_state_ = new_state;
    state_entry_time_ms_ = time_ms;

    const bool faulted = new_state != FaultState::Normal;
    outputs_.fault_state = new_state;
    outputs_.fault_indicator_lamp_on = faulted;
    outputs_.current_mismatch_fault_active = faulted;
    outputs_.fault_message_request = new_state == FaultState::FaultReported; // this update only
    outputs_.shutdown_command =
        new_state == FaultState::ShutdownLatched ? ShutdownCommand::RequestShutdown : ShutdownCommand::None;
}

void CurrentMismatchMonitor::updateWaitingForAcknowledgement(const CurrentMonitorInputs& inputs, bool abnormal)
{
    const uint32_t now = inputs.time_ms;

    // healthy_for: how long `abnormal` has been continuously false.
    if (abnormal) {
        healthy_timer_active_ = false;
    } else if (!healthy_timer_active_) {
        healthy_timer_active_ = true;
        healthy_start_time_ms_ = now;
    }
    const uint32_t healthy_for = healthy_timer_active_ ? (now - healthy_start_time_ms_) : 0U;

    // Rule 4: no acknowledgement in time.
    if (!fault_acknowledged_ && (now - state_entry_time_ms_) >= FAULT_ACK_TIMEOUT_MS) {
        enterState(FaultState::ShutdownLatched, now);
        return;
    }
    // Rule 5: not recovered by the resolve deadline, or relapsed after it.
    if (fault_acknowledged_ && (now - ack_time_ms_) >= RESOLVE_DEADLINE_MS && healthy_for < RECOVERY_HEALTHY_MS) {
        enterState(FaultState::ShutdownLatched, now);
        return;
    }
    // Rule 6: acknowledgement rising edge (a stale, already-high ack never counts).
    const bool rising_edge = !previous_ack_input_ && inputs.target_handler_fault_acknowledged;
    if (rising_edge && !fault_acknowledged_) {
        fault_acknowledged_ = true;
        ack_time_ms_ = now;
        return;
    }
    // Rule 7: reset only when acknowledged and healthy for long enough.
    // Rule 8 (reset otherwise): ignored; the caller sees the state unchanged.
    if (fault_acknowledged_ && inputs.reset_fault_request && healthy_for >= RECOVERY_HEALTHY_MS) {
        fault_acknowledged_ = false;
        healthy_timer_active_ = false;
        mismatch_timer_active_ = false;
        enterState(FaultState::Normal, now);
    }
}

void CurrentMismatchMonitor::update(const CurrentMonitorInputs& inputs)
{
    const bool abnormal = currentMismatchDetected(inputs);
    const uint32_t now = inputs.time_ms;

    if (fault_state_ == FaultState::Normal) {
        if (!abnormal) {
            mismatch_timer_active_ = false; // the debounce restarts when abnormal clears
        } else {
            if (!mismatch_timer_active_) {
                mismatch_timer_active_ = true;
                mismatch_start_time_ms_ = now;
            }
            if ((now - mismatch_start_time_ms_) >= MISMATCH_DEBOUNCE_TIME_MS) {
                enterState(FaultState::CurrentMismatchDetected, now);
            }
        }
    } else if (fault_state_ == FaultState::CurrentMismatchDetected) {
        enterState(FaultState::FaultReported, now);
    } else if (fault_state_ == FaultState::FaultReported) {
        enterState(FaultState::WaitingForAcknowledgement, now);
        fault_acknowledged_ = false;
        // An acknowledgement that is already high is stale (captured below via
        // previous_ack_input_ = current input at the end of this update).
        healthy_timer_active_ = !abnormal;
        healthy_start_time_ms_ = now;
    } else if (fault_state_ == FaultState::WaitingForAcknowledgement) {
        updateWaitingForAcknowledgement(inputs, abnormal);
    }
    // ShutdownLatched: only a restart (a new object) leaves this state.

    previous_ack_input_ = inputs.target_handler_fault_acknowledged;
}

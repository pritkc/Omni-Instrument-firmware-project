#include "DivergenceMonitor.hpp"

#include <algorithm>
#include <cmath>

namespace omni::micro {

DivergenceMonitor::DivergenceMonitor(const DivergenceParams& params) : params_(params) {}

float DivergenceMonitor::tolerance(float reported, float measured, bool fault_ramp_context) const
{
    const float smaller = std::min(std::fabs(reported), std::fabs(measured));
    const float slew = fault_ramp_context ? params_.ramp_slew_allowance : params_.slew_allowance;
    const float cap = fault_ramp_context ? params_.ramp_cap : params_.cap;
    const float tol = params_.abs_tol + params_.rel_tol * smaller + slew;
    return std::min(tol, cap);
}

void DivergenceMonitor::enterFault(FaultReason reason)
{
    state_ = MonitorState::Fault;
    reason_ = reason;
    recovery_active_ = false;
    invalid_active_ = false;
}

void DivergenceMonitor::update(const DivergenceSample& s, uint32_t now_ms)
{
    const bool diverge =
        s.valid && std::fabs(s.reported - s.measured) > tolerance(s.reported, s.measured, s.fault_ramp_context);
    const bool agree = s.valid && !diverge;

    if (state_ == MonitorState::Healthy) {
        if (agree) {
            has_valid_comparison_ = true;
        } else if (!s.valid && !has_valid_comparison_) {
            // Start-up: nothing to compare yet. The monitor is not "ready" and the
            // lamp stays on (§6.3), but a peer that has not started sending must
            // not latch a fault. Documented in spec §6.2.
        } else {
            state_ = MonitorState::Suspect;
            abnormal_start_ms_ = now_ms;
            invalid_active_ = !s.valid;
            invalid_start_ms_ = now_ms;
        }
    } else if (state_ == MonitorState::Suspect) {
        if (agree) {
            state_ = MonitorState::Healthy;
            invalid_active_ = false;
            has_valid_comparison_ = true;
        } else {
            // Two timers: invalid-only (50 ms) and abnormal = divergent or invalid (100 ms).
            if (!s.valid) {
                if (!invalid_active_) {
                    invalid_active_ = true;
                    invalid_start_ms_ = now_ms;
                }
            } else {
                invalid_active_ = false;
            }
            if (invalid_active_ && (now_ms - invalid_start_ms_) >= INVALID_FAULT_MS) {
                enterFault(FaultReason::DataInvalid);
            } else if ((now_ms - abnormal_start_ms_) >= ABNORMAL_FAULT_MS) {
                enterFault(FaultReason::Divergence);
            }
        }
    } else if (agree) { // Fault: latched; track only the recovery condition
        if (!recovery_active_) {
            recovery_active_ = true;
            recovery_start_ms_ = now_ms;
        }
    } else {
        recovery_active_ = false;
    }
}

bool DivergenceMonitor::recoveryConditionMet(uint32_t now_ms) const
{
    return state_ == MonitorState::Fault && recovery_active_ && (now_ms - recovery_start_ms_) >= RECOVERY_MS;
}

bool DivergenceMonitor::applyReset(uint32_t now_ms)
{
    if (!recoveryConditionMet(now_ms)) {
        return false;
    }
    state_ = MonitorState::Healthy;
    reason_ = FaultReason::None;
    has_valid_comparison_ = false; // must earn a new valid comparison after a reset
    recovery_active_ = false;
    invalid_active_ = false;
    return true;
}

} // namespace omni::micro

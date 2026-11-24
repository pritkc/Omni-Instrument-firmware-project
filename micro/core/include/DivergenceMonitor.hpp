#pragma once

// Micro-side divergence monitor (spec §6). Two instances: current (M1 vs R1)
// and speed (M2 vs R2). No dependency on the Sitara's acknowledgement
// (REQ-DIV-001). Validity (age, ring alignment, sensor freshness, ranges) is
// decided by the caller (MicroApp); the monitor owns tolerance and timers.

#include <cstdint>

namespace omni::micro {

enum class MonitorState : uint8_t { Healthy = 0, Suspect = 1, Fault = 2 };
enum class FaultReason : uint8_t { None = 0, DataInvalid = 1, Divergence = 2 };

struct DivergenceParams {
    float abs_tol;
    float rel_tol;
    float slew_allowance;
    float cap;
    float ramp_slew_allowance; // used only in fault-ramp context (current only)
    float ramp_cap;
};

// Provisional (spec §6.1).
constexpr DivergenceParams CURRENT_PARAMS{2.0F, 0.10F, 2.0F, 10.0F, 12.0F, 20.0F};
constexpr DivergenceParams SPEED_PARAMS{50.0F, 0.05F, 20.0F, 500.0F, 20.0F, 500.0F};

constexpr uint32_t INVALID_FAULT_MS = 50;
constexpr uint32_t ABNORMAL_FAULT_MS = 100;
constexpr uint32_t RECOVERY_MS = 500;

struct DivergenceSample {
    bool valid = false;
    float reported = 0.0F;  // R
    float measured = 0.0F;  // M_aligned
    bool fault_ramp_context = false;
};

class DivergenceMonitor {
public:
    explicit DivergenceMonitor(const DivergenceParams& params);

    // Called every 10 ms.
    void update(const DivergenceSample& sample, uint32_t now_ms);

    // tol = abs + rel*min(|R|,|M|) + slew, capped (§6.1). The smaller magnitude
    // is used so a wrong value cannot widen its own tolerance.
    float tolerance(float reported, float measured, bool fault_ramp_context) const;

    MonitorState state() const { return state_; }
    FaultReason reason() const { return reason_; }
    bool inFault() const { return state_ == MonitorState::Fault; }
    // At least one valid, agreeing comparison since boot or the last reset.
    bool hasValidComparison() const { return has_valid_comparison_; }

    // Fault recovery condition: valid and not diverging continuously >= 500 ms.
    bool recoveryConditionMet(uint32_t now_ms) const;
    // Clears the latch only if the recovery condition is met; returns whether it did.
    bool applyReset(uint32_t now_ms);

private:
    void enterFault(FaultReason reason);

    DivergenceParams params_;
    MonitorState state_ = MonitorState::Healthy;
    FaultReason reason_ = FaultReason::None;
    bool has_valid_comparison_ = false;

    uint32_t abnormal_start_ms_ = 0;
    bool invalid_active_ = false;
    uint32_t invalid_start_ms_ = 0;

    bool recovery_active_ = false;
    uint32_t recovery_start_ms_ = 0;
};

} // namespace omni::micro

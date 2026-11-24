#pragma once

// Sitara state machine (spec §7). Pure logic: one step() per control cycle with
// all inputs passed in, so it runs identically on the host and on target.
//
// Covers INIT/STANDBY/RUNNING/STOPPING/FAULT/SAFE_STOP, rate-limited commands,
// mode rules, normal stop, faults F1-F14 with the fault-stop override, and
// FAULT-entry escalation. The F4 recovery rule ("valid commands >= 300 ms") uses
// the simplified generic recovery (see README, Limits).

#include "FaultManager.hpp"
#include "api_types.hpp"
#include "protocol.hpp"

#include <array>
#include <cstdint>

namespace omni::sitara {

namespace cfg {
constexpr uint32_t INIT_TIMEOUT_MS = 2000;
constexpr uint32_t TARGET_TIMEOUT_MS = 300;   // F4: 3 x 100 ms
constexpr uint32_t READY_LOST_MS = 150;       // -> F7
constexpr uint32_t RECOVERY_MS = 500;
constexpr uint32_t DISABLE_CONFIRM_MS = 10;   // A16
constexpr uint32_t F11_SETTLE_MS = 100;
constexpr uint32_t F11_PERSIST_MS = 50;
constexpr float F11_BASE_A = 2.0F;
constexpr uint32_t STOP_DEADLINE_EXTRA_MS = 1000;
constexpr uint32_t ESCALATION_WINDOW_MS = 10000;
constexpr float NORMAL_CURRENT_SLEW_A_PER_S = 500.0F;  // A8
constexpr float NORMAL_SPEED_SLEW_RPM_PER_S = 5000.0F; // A9
constexpr float FAULT_RAMP_A_PER_S = 3000.0F;          // A14 (R_F)
constexpr float CURRENT_LIMIT_A = 300.0F;              // A4
constexpr float SPEED_LIMIT_RPM = 30000.0F;            // A5
constexpr float STOP_SPEED_RPM = 50.0F;
constexpr int32_t WIRE_LIMIT = 30000; // 300 A in cA, 30000 rpm
} // namespace cfg

struct MicroView {
    bool status_valid = false;    // 0x030 fresh
    bool heartbeat_valid = false; // 0x201 fresh
    bool ready = false;           // 0x030 monitor-ready bit, with fresh status
    bool divergence_fault = false;// 0x030 bit1/bit2
    bool estop_received = false;  // 0x011 seen
};

struct CmmView {
    bool fault_active = false;
    bool shutdown_requested = false;
};

struct SmInputs {
    bool algo_valid = false; // false until the algorithm has produced an output
    AlgoOutputs algo{};
    MicroView micro{};
    CmmView cmm{};
    bool supports_fault_stop = true;
    bool link_degraded = false;     // F12
    uint32_t cycle_overruns = 0;    // consecutive overrun cycles (F10 at >= 3)
};

struct SmOutputs {
    AlgoCommand algo_cmd{};
    can::SmState state = can::SmState::Init;
    uint16_t fault_bits = 0; // latched faults
    Response response = Response::None;
    bool cmm_reset_request = false;
    bool stop_process_data = false; // P2: set while F14 is latched
};

class StateMachine {
public:
    // Target Handler command (every 100 ms). Processed at the next step().
    void onTargetCommand(const TargetCommand& cmd, uint32_t now_ms);
    // Operator/Target Handler reset: effective only in FAULT once recovered.
    void requestReset();

    SmOutputs step(uint32_t now_ms, const SmInputs& in);

    can::SmState state() const { return state_; }
    uint16_t latchedFaults() const { return fm_.latched(); }
    uint32_t invalidCommands() const { return invalid_commands_; }
    uint32_t modeRejections() const { return mode_rejections_; }
    uint32_t deferredCommands() const { return deferred_commands_; }
    bool faultStopActive() const { return fault_stop_active_; }

private:
    struct Pending {
        bool present = false;
        TargetCommand cmd{};
    };

    void processPending(uint32_t now_ms, const SmInputs& in);
    uint16_t evaluateConditions(uint32_t now_ms, const SmInputs& in);
    void updateState(uint32_t now_ms, const SmInputs& in, uint16_t conditions);
    void enterFault(uint32_t now_ms, const SmInputs& in);
    AlgoCommand buildCommand(uint32_t dt_ms, const SmInputs& in);
    bool speedMode() const { return active_mode_ == can::OpMode::Speed; }

    can::SmState state_ = can::SmState::Init;
    FaultManager fm_;

    bool started_ = false;
    uint32_t init_start_ms_ = 0;
    uint32_t last_step_ms_ = 0;

    Pending pending_{};
    uint32_t last_valid_cmd_ms_ = 0;
    uint32_t invalid_commands_ = 0;
    uint32_t mode_rejections_ = 0;
    uint32_t deferred_commands_ = 0;

    // Active run: mode chosen only in STANDBY (REQ-SM-002).
    can::OpMode active_mode_ = can::OpMode::Off;
    float target_current_a_ = 0.0F;
    float target_speed_rpm_ = 0.0F;
    float cmd_current_a_ = 0.0F; // rate-limited command actually sent
    float cmd_speed_rpm_ = 0.0F;

    bool ready_lost_active_ = false;
    uint32_t ready_lost_since_ms_ = 0;

    // Fault-stop override ramp.
    bool s4_valid_this_cycle_ = false; // S4 valid in the current step (§7.2 rule 3)
    float last_valid_s4_a_ = 0.0F;
    bool fault_stop_active_ = false;
    float ramp_a_ = 0.0F;

    // F11: permitted-envelope tracking (INIT, STANDBY, FAULT, SAFE_STOP).
    bool env_valid_ = false;
    can::SmState env_state_ = can::SmState::Init;
    uint32_t env_entry_ms_ = 0;
    float env_entry_current_a_ = 0.0F;
    bool env_over_active_ = false;
    uint32_t env_over_since_ms_ = 0;
    // F13: stop deadline for STOPPING-SPEED.
    uint32_t stop_start_ms_ = 0;
    uint32_t stop_duration_ms_ = 0;
    // F14: disable requested but not confirmed.
    uint8_t last_cmd_flags_ = 0;
    bool disable_wait_active_ = false;
    uint32_t disable_wait_since_ms_ = 0;

    bool reset_pending_ = false;
    std::array<uint32_t, 3> fault_entries_{};
    uint32_t fault_entry_count_ = 0;
};

} // namespace omni::sitara

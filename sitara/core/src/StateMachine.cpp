#include "StateMachine.hpp"

#include <cmath>

namespace omni::sitara {

namespace {

// Every value reaching these helpers is already inside +-300 A / +-30000 rpm: commands
// are rejected when out of range (commandValid) and ramps start from a valid S4.
int16_t toCentiAmps(float amps) { return static_cast<int16_t>(std::lround(amps * 100.0F)); }
int16_t toRpm(float rpm) { return static_cast<int16_t>(std::lround(rpm)); }

float moveToward(float value, float target, float max_delta)
{
    if (value < target) {
        const float next = value + max_delta;
        return next > target ? target : next;
    }
    const float next = value - max_delta;
    return next < target ? target : next;
}

bool commandValid(const TargetCommand& c)
{
    return c.mode <= static_cast<uint8_t>(can::OpMode::Speed) && c.current_cA >= -cfg::WIRE_LIMIT &&
           c.current_cA <= cfg::WIRE_LIMIT && c.speed_rpm >= -cfg::WIRE_LIMIT && c.speed_rpm <= cfg::WIRE_LIMIT;
}

} // namespace

void StateMachine::onTargetCommand(const TargetCommand& cmd, uint32_t now_ms)
{
    static_cast<void>(now_ms);
    pending_.present = true;
    pending_.cmd = cmd;
}

void StateMachine::requestReset()
{
    // A reset only means something in FAULT; anywhere else it must not stay armed
    // and silently clear a later fault.
    if (state_ == can::SmState::Fault) {
        reset_pending_ = true;
    }
}

void StateMachine::processPending(uint32_t now_ms, const SmInputs& in)
{
    if (!pending_.present) {
        return;
    }
    pending_.present = false;
    const TargetCommand c = pending_.cmd;

    if (!commandValid(c)) {
        ++invalid_commands_; // F9: rejected, last valid command kept, timeout not refreshed
        return;
    }
    const can::OpMode mode = static_cast<can::OpMode>(c.mode);

    if (state_ == can::SmState::Standby) {
        last_valid_cmd_ms_ = now_ms;
        if (mode != can::OpMode::Off) {
            if (in.micro.ready && in.micro.status_valid && in.micro.heartbeat_valid) {
                active_mode_ = mode; // the mode is chosen only here
                target_current_a_ = static_cast<float>(c.current_cA) * 0.01F;
                target_speed_rpm_ = static_cast<float>(c.speed_rpm);
                cmd_current_a_ = 0.0F;
                cmd_speed_rpm_ = (mode == can::OpMode::Speed && in.algo_valid)
                                     ? static_cast<float>(in.algo.actuals.speed_rpm)
                                     : 0.0F;
                state_ = can::SmState::Running;
            } else {
                ++deferred_commands_; // valid but the independent monitor is not ready
            }
        }
    } else if (state_ == can::SmState::Running) {
        if (mode == can::OpMode::Off) {
            last_valid_cmd_ms_ = now_ms;
            state_ = can::SmState::Stopping;
            stop_start_ms_ = now_ms;
            // Deadline = |speed reference| / A9 + 1 s (F13).
            stop_duration_ms_ = static_cast<uint32_t>(std::fabs(cmd_speed_rpm_) / (cfg::NORMAL_SPEED_SLEW_RPM_PER_S * 0.001F)) +
                                cfg::STOP_DEADLINE_EXTRA_MS;
        } else if (mode != active_mode_) {
            ++mode_rejections_; // Torque <-> Speed rejected; counts as invalid (F9), no refresh
            ++invalid_commands_;
        } else {
            last_valid_cmd_ms_ = now_ms;
            target_current_a_ = static_cast<float>(c.current_cA) * 0.01F;
            target_speed_rpm_ = static_cast<float>(c.speed_rpm);
        }
    } else if (state_ == can::SmState::Stopping) {
        last_valid_cmd_ms_ = now_ms;
        if (mode != can::OpMode::Off) {
            ++deferred_commands_; // valid, refreshes the timeout, ignored
        }
    } else {
        last_valid_cmd_ms_ = now_ms; // INIT, FAULT, SAFE_STOP: accepted, no change
    }
}

uint16_t StateMachine::evaluateConditions(uint32_t now_ms, const SmInputs& in)
{
    uint16_t c = 0;
    if (in.algo_valid) {
        const uint8_t bits = in.algo.faults.bits;
        if ((bits & ALGO_FAULT_HEARTBEAT) != 0U) {
            c = static_cast<uint16_t>(c | faultBit(FaultId::F1_AlgoHeartbeat));
        }
        if ((bits & ALGO_FAULT_CURRENT_MEAS) != 0U) {
            c = static_cast<uint16_t>(c | faultBit(FaultId::F2_CurrentMeasurement));
        }
        if ((bits & ALGO_FAULT_SPEED_MEAS) != 0U) {
            c = static_cast<uint16_t>(c | faultBit(FaultId::F3_SpeedMeasurement));
        }
    }

    const bool run_or_stop = state_ == can::SmState::Running || state_ == can::SmState::Stopping;
    if (run_or_stop && (now_ms - last_valid_cmd_ms_) >= cfg::TARGET_TIMEOUT_MS) {
        c = static_cast<uint16_t>(c | faultBit(FaultId::F4_TargetHandlerTimeout));
    }
    if (in.cmm.fault_active) {
        c = static_cast<uint16_t>(c | faultBit(FaultId::F5_CurrentMismatch));
    }
    const bool micro_fault = in.micro.divergence_fault || in.micro.estop_received;
    if (micro_fault) {
        c = static_cast<uint16_t>(c | faultBit(FaultId::F6_MicroDivergence));
    }

    // F7: independent monitor not available.
    bool f7 = false;
    if (state_ == can::SmState::Init) {
        f7 = (now_ms - init_start_ms_) >= cfg::INIT_TIMEOUT_MS;
    } else if (!in.micro.status_valid || !in.micro.heartbeat_valid) {
        f7 = true;
    }
    if (run_or_stop && !in.micro.ready) {
        if (!ready_lost_active_) {
            ready_lost_active_ = true;
            ready_lost_since_ms_ = now_ms;
        }
        if (!micro_fault && (now_ms - ready_lost_since_ms_) > cfg::READY_LOST_MS) {
            f7 = true; // ready lost with no F6 raised
        }
    } else {
        ready_lost_active_ = false;
    }
    if (f7) {
        c = static_cast<uint16_t>(c | faultBit(FaultId::F7_MicroLinkLost));
    }

    if (in.cmm.shutdown_requested) {
        c = static_cast<uint16_t>(c | faultBit(FaultId::F8_CmmShutdown));
    }
    if (in.cycle_overruns >= 3U) {
        c = static_cast<uint16_t>(c | faultBit(FaultId::F10_CycleOverrun));
    }
    if (in.link_degraded) {
        c = static_cast<uint16_t>(c | faultBit(FaultId::F12_LinkDegraded));
    }

    // F11: unexpected current, with the permitted envelope (§7.3).
    const bool env_state = state_ == can::SmState::Init || state_ == can::SmState::Standby ||
                           state_ == can::SmState::Fault || state_ == can::SmState::SafeStop;
    if (env_state && in.algo_valid) {
        const float s5 = std::fabs(static_cast<float>(in.algo.actuals.current_cA) * 0.01F);
        if (!env_valid_ || env_state_ != state_) {
            env_valid_ = true;
            env_state_ = state_;
            env_entry_ms_ = now_ms;
            env_entry_current_a_ = s5;
            env_over_active_ = false;
        }
        const uint32_t elapsed = now_ms - env_entry_ms_;
        const float after_settle_s = elapsed > cfg::F11_SETTLE_MS ? static_cast<float>(elapsed - cfg::F11_SETTLE_MS) * 0.001F : 0.0F;
        float falling = env_entry_current_a_ - cfg::FAULT_RAMP_A_PER_S * after_settle_s;
        if (falling < 0.0F) {
            falling = 0.0F;
        }
        const float allowed = cfg::F11_BASE_A + falling;
        if (s5 > allowed) {
            if (!env_over_active_) {
                env_over_active_ = true;
                env_over_since_ms_ = now_ms;
            }
            if ((now_ms - env_over_since_ms_) >= cfg::F11_PERSIST_MS) {
                c = static_cast<uint16_t>(c | faultBit(FaultId::F11_UnexpectedCurrent));
            }
        } else {
            env_over_active_ = false;
        }
    } else {
        env_valid_ = false;
    }

    // F13: STOPPING-SPEED deadline passed and the shaft is still turning.
    if (state_ == can::SmState::Stopping && speedMode() && in.algo_valid &&
        (now_ms - stop_start_ms_) >= stop_duration_ms_ &&
        std::fabs(static_cast<float>(in.algo.actuals.speed_rpm)) >= cfg::STOP_SPEED_RPM) {
        c = static_cast<uint16_t>(c | faultBit(FaultId::F13_StopNotAchieved));
    }

    // F14: a disable was requested and the status word does not report it in A16.
    const bool disable_requested = (last_cmd_flags_ & ALGO_FLAG_DISABLE) != 0U;
    const bool confirmed = in.algo_valid && (in.algo.actuals.flags & DRIVE_FLAG_OUTPUT_DISABLED) != 0U;
    if (in.algo_valid && disable_requested && !confirmed) {
        if (!disable_wait_active_) {
            disable_wait_active_ = true;
            disable_wait_since_ms_ = now_ms;
        }
        if ((now_ms - disable_wait_since_ms_) >= cfg::DISABLE_CONFIRM_MS) {
            c = static_cast<uint16_t>(c | faultBit(FaultId::F14_DisableNotConfirmed));
        }
    } else {
        disable_wait_active_ = false;
    }
    return c;
}

void StateMachine::enterFault(uint32_t now_ms, const SmInputs& in)
{
    // Escalation: 3 entries into FAULT within 10 s -> SAFE_STOP (REQ-SM-007).
    fault_entries_[fault_entry_count_ % fault_entries_.size()] = now_ms;
    ++fault_entry_count_;
    if (fault_entry_count_ >= fault_entries_.size()) {
        const uint32_t oldest = fault_entries_[fault_entry_count_ % fault_entries_.size()];
        if ((now_ms - oldest) < cfg::ESCALATION_WINDOW_MS) {
            state_ = can::SmState::SafeStop;
            fault_stop_active_ = false;
            return;
        }
    }

    reset_pending_ = false; // a new FAULT needs a fresh reset request
    state_ = can::SmState::Fault;
    const Response r = fm_.response(speedMode());
    // Fault-stop override: only for a controlled ramp, a supporting algorithm and
    // a valid S4. Otherwise fall back to an immediate disable (§7.2).
    // S4 must be valid in this cycle: an older valid value is not enough (§7.2 rules 3 and 5).
    fault_stop_active_ = r == Response::ControlledRamp && in.supports_fault_stop && s4_valid_this_cycle_;
    ramp_a_ = fault_stop_active_ ? last_valid_s4_a_ : 0.0F;
}

void StateMachine::updateState(uint32_t now_ms, const SmInputs& in, uint16_t conditions)
{
    if (state_ == can::SmState::SafeStop) {
        return; // latched; only a restart leaves it
    }

    const Response r = fm_.response(speedMode());
    if (r == Response::SafeStop) {
        state_ = can::SmState::SafeStop;
        fault_stop_active_ = false;
        return;
    }
    if (fm_.latched() != 0U && state_ != can::SmState::Fault) {
        enterFault(now_ms, in);
        return;
    }

    if (state_ == can::SmState::Init) {
        if (in.algo_valid && (in.algo.actuals.flags & DRIVE_FLAG_OP) != 0U && in.micro.heartbeat_valid &&
            in.micro.status_valid && in.micro.ready) {
            state_ = can::SmState::Standby;
        }
    } else if (state_ == can::SmState::Stopping) {
        if (speedMode()) {
            if (in.algo_valid && std::fabs(static_cast<float>(in.algo.actuals.speed_rpm)) < cfg::STOP_SPEED_RPM) {
                state_ = can::SmState::Standby;
            }
        } else if (cmd_current_a_ == 0.0F) {
            state_ = can::SmState::Standby; // no speed condition in torque mode
        }
        if (state_ == can::SmState::Standby) {
            active_mode_ = can::OpMode::Off;
            cmd_current_a_ = 0.0F;
            cmd_speed_rpm_ = 0.0F;
        }
    } else if (state_ == can::SmState::Fault) {
        if (r != Response::ControlledRamp) {
            fault_stop_active_ = false; // escalated to an immediate disable
        }
        if (reset_pending_ && conditions == 0U && fm_.conditionsClearFor(now_ms, cfg::RECOVERY_MS)) {
            fm_.clearLatched();
            reset_pending_ = false;
            fault_stop_active_ = false;
            active_mode_ = can::OpMode::Off;
            cmd_current_a_ = 0.0F;
            cmd_speed_rpm_ = 0.0F;
            state_ = can::SmState::Standby;
        }
    }
    // STANDBY and RUNNING have no autonomous transitions (commands drive them);
    // SAFE_STOP returned above.
}

AlgoCommand StateMachine::buildCommand(uint32_t dt_ms, const SmInputs& in)
{
    static_cast<void>(in);
    AlgoCommand cmd{};
    const float dt_s = static_cast<float>(dt_ms) * 0.001F;

    if (state_ == can::SmState::Fault && fault_stop_active_) { // fault-stop override ramp
        ramp_a_ = moveToward(ramp_a_, 0.0F, cfg::FAULT_RAMP_A_PER_S * dt_s);
        cmd.mode = static_cast<uint8_t>(can::OpMode::Torque); // speed loop has no authority
        cmd.flags = ALGO_FLAG_FAULT_STOP;
        cmd.current_cA = toCentiAmps(ramp_a_);
        if (ramp_a_ == 0.0F) {
            cmd.flags = static_cast<uint8_t>(cmd.flags | ALGO_FLAG_DISABLE);
        }
    } else if (state_ == can::SmState::Standby) {
        cmd.mode = static_cast<uint8_t>(can::OpMode::Off); // zero reference, drive enabled
    } else if (state_ == can::SmState::Running || state_ == can::SmState::Stopping) {
        const bool stopping = state_ == can::SmState::Stopping;
        if (speedMode()) {
            cmd_speed_rpm_ = moveToward(cmd_speed_rpm_, stopping ? 0.0F : target_speed_rpm_,
                                        cfg::NORMAL_SPEED_SLEW_RPM_PER_S * dt_s);
            cmd.mode = static_cast<uint8_t>(can::OpMode::Speed);
            cmd.speed_rpm = toRpm(cmd_speed_rpm_);
        } else {
            cmd_current_a_ = moveToward(cmd_current_a_, stopping ? 0.0F : target_current_a_,
                                        cfg::NORMAL_CURRENT_SLEW_A_PER_S * dt_s);
            cmd.mode = static_cast<uint8_t>(can::OpMode::Torque);
            cmd.current_cA = toCentiAmps(cmd_current_a_);
        }
    } else { // INIT, SAFE_STOP, and FAULT without the override: immediate zero reference + disable
        cmd.mode = static_cast<uint8_t>(can::OpMode::Off);
        cmd.flags = ALGO_FLAG_DISABLE;
    }
    return cmd;
}

SmOutputs StateMachine::step(uint32_t now_ms, const SmInputs& in)
{
    if (!started_) {
        started_ = true;
        init_start_ms_ = now_ms;
        last_step_ms_ = now_ms;
    }
    const uint32_t dt_ms = now_ms - last_step_ms_;
    last_step_ms_ = now_ms;

    s4_valid_this_cycle_ =
        in.algo_valid && in.algo.current_ref_cA >= -cfg::WIRE_LIMIT && in.algo.current_ref_cA <= cfg::WIRE_LIMIT;
    if (s4_valid_this_cycle_) {
        last_valid_s4_a_ = static_cast<float>(in.algo.current_ref_cA) * 0.01F;
    }

    processPending(now_ms, in);
    const uint16_t conditions = evaluateConditions(now_ms, in);
    fm_.update(conditions, now_ms);
    updateState(now_ms, in, conditions);

    SmOutputs out;
    out.algo_cmd = buildCommand(dt_ms, in);
    out.state = state_;
    out.fault_bits = fm_.latched();
    out.response = fm_.response(speedMode());
    out.cmm_reset_request = reset_pending_; // only ever set while in FAULT
    out.stop_process_data = (fm_.latched() & faultBit(FaultId::F14_DisableNotConfirmed)) != 0U;
    last_cmd_flags_ = out.algo_cmd.flags;
    return out;
}

} // namespace omni::sitara

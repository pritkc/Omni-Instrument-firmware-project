#include "FakeAlgorithm.hpp"

#include "protocol.hpp"

#include <cmath>

namespace omni::sim {

namespace {

float clamp(float v, float limit)
{
    return v > limit ? limit : (v < -limit ? -limit : v);
}

int16_t toCentiAmps(float a)
{
    return static_cast<int16_t>(std::lround(clamp(a, 300.0F) * 100.0F));
}

} // namespace

sitara::AlgoOutputs FakeAlgorithm::run(const sitara::AlgoCommand& cmd)
{
    using namespace sitara;
    ++cycles_;
    const bool op = cycles_ >= OP_AFTER_CYCLES;
    const bool disable_requested = (cmd.flags & ALGO_FLAG_DISABLE) != 0U && !ignore_disable_;
    const bool disabled = disable_requested || !op || !process_data_; // watchdog (P2) disables too
    const bool fault_stop = (cmd.flags & ALGO_FLAG_FAULT_STOP) != 0U;

    float target_ref = 0.0F;
    if (!disabled) {
        if (cmd.mode == static_cast<uint8_t>(can::OpMode::Torque)) {
            target_ref = static_cast<float>(cmd.current_cA) * 0.01F;
        } else if (cmd.mode == static_cast<uint8_t>(can::OpMode::Speed)) {
            target_ref = speed_loop_dead_ ? 0.0F
                                          : clamp(SPEED_KP_A_PER_RPM * (static_cast<float>(cmd.speed_rpm) - model_.speedRpm()), 300.0F);
        }
    }

    if (disabled) {
        ref_a_ = 0.0F;
    } else if (fault_stop || cmd.mode != static_cast<uint8_t>(can::OpMode::Speed)) {
        ref_a_ = target_ref; // torque path (and the override) take the reference as given
    } else {
        // Speed loop output is slew-limited.
        float delta = target_ref - ref_a_;
        delta = clamp(delta, SPEED_LOOP_SLEW_A_PER_CYCLE);
        ref_a_ += delta;
    }

    model_.step(ref_a_, !disabled);

    AlgoOutputs out;
    out.current_ref_cA = toCentiAmps(ref_a_);
    out.actuals.current_cA = toCentiAmps(model_.iq() + feedback_offset_a_);
    out.actuals.speed_rpm = static_cast<int16_t>(std::lround(clamp(model_.speedRpm(), 30000.0F)));
    out.actuals.commutator_state = 0;
    out.actuals.flags = static_cast<uint8_t>((op ? DRIVE_FLAG_OP : 0U) | (disabled ? DRIVE_FLAG_OUTPUT_DISABLED : 0U) |
                                            DRIVE_FLAG_STATUS_OK);
    out.faults.bits = fault_bits_;
    return out;
}

} // namespace omni::sim

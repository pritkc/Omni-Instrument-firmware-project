#pragma once

#include "MotorModel.hpp"
#include "api_types.hpp"

#include <cstdint>

namespace omni::sim {

// Stand-in for the existing control algorithm + drive. Torque mode passes the
// current command through; speed mode closes a simple speed loop; a command
// with FAULT_STOP gives the current reference exactly (A17).
class FakeAlgorithm : public sitara::IControlAlgorithm {
public:
    static constexpr uint32_t OP_AFTER_CYCLES = 20;

    explicit FakeAlgorithm(MotorModel& model) : model_(model) {}

    sitara::AlgoOutputs run(const sitara::AlgoCommand& cmd) override;
    bool supportsFaultStop() const override { return supports_fault_stop_; }

    void setProcessDataEnabled(bool enabled) override { process_data_ = enabled; }
    bool processDataEnabled() const { return process_data_; }

    // Fault injection.
    void setFeedbackOffsetA(float a) { feedback_offset_a_ = a; }     // drive reports iq + a
    void setIgnoreReference(bool v) { model_.holdCurrent(v); }       // drive ignores references
    void setIgnoreDisable(bool v) { ignore_disable_ = v; }           // drive ignores a disable request
    void setSpeedLoopDead(bool v) { speed_loop_dead_ = v; }          // speed loop outputs 0 A
    void injectFaultBits(uint8_t bits) { fault_bits_ = bits; }
    void setSupportsFaultStop(bool v) { supports_fault_stop_ = v; }

private:
    static constexpr float SPEED_KP_A_PER_RPM = 0.5F;
    static constexpr float SPEED_LOOP_SLEW_A_PER_CYCLE = 0.5F; // 500 A/s at 1 ms

    MotorModel& model_;
    uint32_t cycles_ = 0;
    float ref_a_ = 0.0F;
    uint8_t fault_bits_ = 0;
    bool supports_fault_stop_ = true;
    bool process_data_ = true;
    bool ignore_disable_ = false;
    bool speed_loop_dead_ = false;
    float feedback_offset_a_ = 0.0F;
};

} // namespace omni::sim

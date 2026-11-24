#pragma once

// Simulated plant. It implements the SAME assumed models as the code under test
// (pure D-cycle reference-to-feedback delay; R1 = |i_q|/sqrt(2)), so the SIL
// tests cannot detect a wrong model - HIL must (spec §2.1, §2.2, D35).

#include "signal_model.hpp"

namespace omni::sim {

class MotorModel {
public:
    // One 1 ms cycle. `ref_a` is the reference sent to the drive this cycle.
    void step(float ref_a, bool output_enabled);

    // Fault injection: the drive keeps its present current whatever it is told.
    void holdCurrent(bool hold) { hold_ = hold; }
    float iq() const { return iq_a_; }                 // drive-reported q-axis current (S5)
    float speedRpm() const { return speed_rpm_; }      // S6 and the micro's speed sensor
    float measuredCurrentRms() const { return phaseRmsFromQAxis(iq_a_); } // micro sensor M1

private:
    static constexpr float DT_S = 0.001F;
    static constexpr float RPM_PER_AMP_PER_S = 20.0F; // acceleration per amp
    static constexpr float FRICTION_PER_S = 0.2F;

    ReferenceDelayLine delay_;
    bool hold_ = false;
    float iq_a_ = 0.0F;
    float speed_rpm_ = 0.0F;
};

} // namespace omni::sim

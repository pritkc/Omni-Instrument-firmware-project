#pragma once

// The only place where the S4/S5 alignment delay and the q-axis -> RMS phase
// current conversion live (REQ-SIM-001). No other code converts between these
// quantities.

#include <array>
#include <cstddef>
#include <cstdint>

namespace omni {

// Alignment rule (spec §2.1): the reference sent in cycle k shows up in the
// drive feedback D cycles later. D = 2 cycles (provisional).
// ASSUMED reference-to-feedback model: a pure delay of D cycles with the
// current loop settled inside it. SIL shows the code applies the model; it does
// NOT show that the real drive behaves like it (Q-3, HIL).
constexpr std::size_t ALIGNMENT_DELAY_CYCLES = 2;

// Returns the value pushed ALIGNMENT_DELAY_CYCLES pushes ago (0 initially).
class ReferenceDelayLine {
public:
    void push(float value)
    {
        buf_[head_] = value;
        head_ = (head_ + 1U) % buf_.size();
    }
    // After push(x_k), delayed() == x_{k-D}.
    float delayed() const { return buf_[head_]; }

private:
    std::array<float, ALIGNMENT_DELAY_CYCLES + 1U> buf_{};
    std::size_t head_ = 0;
};

// R1 = |i_q| / sqrt(2). Valid only under the simulation assumptions of spec §2.2:
//  1. no field weakening (i_d = 0);
//  2. amplitude-invariant Park transform (phase-current peak = |i_q|);
//  3. steady state within the micro's 1 ms averaging window.
// A real adapter needs i_d and the drive's scaling convention (Q-1).
float phaseRmsFromQAxis(float iq_amps);

} // namespace omni

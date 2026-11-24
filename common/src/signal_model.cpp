#include "signal_model.hpp"

#include <cmath>

namespace omni {

float phaseRmsFromQAxis(float iq_amps)
{
    constexpr float INV_SQRT2 = 0.70710678118654752440F;
    return std::fabs(iq_amps) * INV_SQRT2;
}

} // namespace omni

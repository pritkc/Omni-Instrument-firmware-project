#include "MotorModel.hpp"

namespace omni::sim {

void MotorModel::step(float ref_a, bool output_enabled)
{
    delay_.push(output_enabled ? ref_a : 0.0F);
    if (!hold_) {
        iq_a_ = output_enabled ? delay_.delayed() : 0.0F;
    }
    speed_rpm_ += (RPM_PER_AMP_PER_S * iq_a_ - FRICTION_PER_S * speed_rpm_) * DT_S;
}

} // namespace omni::sim

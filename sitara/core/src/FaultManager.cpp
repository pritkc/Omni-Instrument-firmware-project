#include "FaultManager.hpp"

#include <cstddef>

namespace omni::sitara {

Response responseFor(FaultId f, bool speed_mode)
{
    // Spec §7.2, indexed by FaultId (F1..F14).
    static constexpr Response TABLE[14] = {
        Response::ImmediateDisable, // F1  algorithm heartbeat
        Response::ImmediateDisable, // F2  current measurement
        Response::ControlledRamp,   // F3  speed measurement (torque mode; speed mode is immediate, below)
        Response::ControlledRamp,   // F4  Target Handler timeout
        Response::ImmediateDisable, // F5  current mismatch
        Response::ImmediateDisable, // F6  micro divergence
        Response::ControlledRamp,   // F7  micro link lost
        Response::SafeStop,         // F8  CMM shutdown
        Response::None,             // F9  invalid command (rejected, never latched)
        Response::ControlledRamp,   // F10 cycle overrun
        Response::ImmediateDisable, // F11 unexpected current
        Response::ControlledRamp,   // F12 link degraded
        Response::ImmediateDisable, // F13 stop not achieved
        Response::SafeStop,         // F14 disable not confirmed
    };
    if (f == FaultId::F3_SpeedMeasurement && speed_mode) {
        return Response::ImmediateDisable;
    }
    return TABLE[static_cast<std::size_t>(f)];
}

void FaultManager::update(uint16_t conditions, uint32_t now_ms)
{
    active_ = conditions;
    latched_ = static_cast<uint16_t>(latched_ | (conditions & ~NOT_LATCHED_MASK));
    if (conditions == 0U) {
        if (!clear_active_) {
            clear_active_ = true;
            clear_start_ms_ = now_ms;
        }
    } else {
        clear_active_ = false;
    }
}

Response FaultManager::response(bool speed_mode) const
{
    Response worst = Response::None;
    for (uint8_t i = 0; i <= static_cast<uint8_t>(FaultId::F14_DisableNotConfirmed); ++i) {
        const FaultId f = static_cast<FaultId>(i);
        if ((latched_ & faultBit(f)) != 0U) {
            const Response r = responseFor(f, speed_mode);
            if (static_cast<uint8_t>(r) > static_cast<uint8_t>(worst)) {
                worst = r;
            }
        }
    }
    return worst;
}

bool FaultManager::conditionsClearFor(uint32_t now_ms, uint32_t ms) const
{
    return clear_active_ && (now_ms - clear_start_ms_) >= ms;
}

void FaultManager::clearLatched()
{
    latched_ = static_cast<uint16_t>(latched_ & SAFE_STOP_MASK);
}

} // namespace omni::sitara

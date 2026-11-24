#pragma once

// Fault table F1-F14 (spec §7.2): which fault maps to which response, latching,
// and the "most severe wins" rule (REQ-SM-005/006).

#include <cstdint>

namespace omni::sitara {

enum class FaultId : uint8_t {
    F1_AlgoHeartbeat = 0,
    F2_CurrentMeasurement,
    F3_SpeedMeasurement,
    F4_TargetHandlerTimeout,
    F5_CurrentMismatch,
    F6_MicroDivergence,
    F7_MicroLinkLost,
    F8_CmmShutdown,
    F9_InvalidCommand, // rejected and counted; never latched
    F10_CycleOverrun,
    F11_UnexpectedCurrent,
    F12_LinkDegraded,
    F13_StopNotAchieved,
    F14_DisableNotConfirmed,
};

constexpr uint16_t faultBit(FaultId f) { return static_cast<uint16_t>(1U << static_cast<unsigned>(f)); }

// Ordered by severity: SafeStop > ImmediateDisable > ControlledRamp.
enum class Response : uint8_t { None = 0, ControlledRamp = 1, ImmediateDisable = 2, SafeStop = 3 };

// F3 depends on the mode: speed mode -> immediate, torque mode -> controlled ramp.
Response responseFor(FaultId f, bool speed_mode);

class FaultManager {
public:
    static constexpr uint16_t NOT_LATCHED_MASK = 0x0100; // F9
    static constexpr uint16_t SAFE_STOP_MASK = 0x2080;   // F8, F14

    // Live conditions this cycle (bit per FaultId). Newly true conditions latch.
    void update(uint16_t conditions, uint32_t now_ms);

    uint16_t latched() const { return latched_; }
    // Most severe response among latched faults.
    Response response(bool speed_mode) const;

    // True when no condition has been active for at least `ms`.
    bool conditionsClearFor(uint32_t now_ms, uint32_t ms) const;
    // Clears every latched fault except the safe-stop ones (restart only).
    void clearLatched();

private:
    uint16_t active_ = 0;
    uint16_t latched_ = 0;
    bool clear_active_ = false;
    uint32_t clear_start_ms_ = 0;
};

} // namespace omni::sitara

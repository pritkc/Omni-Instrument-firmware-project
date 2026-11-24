#pragma once

// Portable transmit queue policy (spec §4.5): emergency/status-change frames use a
// separate path that is always served first; the routine queue holds at most
// ROUTINE_CAPACITY frames of latest-value data and drops the OLDEST when full, so
// it can never grow. The Linux runner / FDCAN glue wraps this around the real
// driver; the policy itself is platform independent.

#include "protocol.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace omni::can {

class TxQueue {
public:
    static constexpr std::size_t ROUTINE_CAPACITY = 4;
    static constexpr std::size_t EMERGENCY_CAPACITY = 4;

    // Returns true if an older routine frame had to be dropped to make room.
    bool pushRoutine(const Frame& f);
    // Returns false (and counts) if the emergency path is full.
    bool pushEmergency(const Frame& f);
    // Emergency frames first, then routine frames oldest-first.
    bool pop(Frame& out);

    std::size_t routineSize() const { return routine_count_; }
    std::size_t emergencySize() const { return emergency_count_; }
    uint32_t routineDropped() const { return routine_dropped_; }
    uint32_t emergencyDropped() const { return emergency_dropped_; }

private:
    std::array<Frame, ROUTINE_CAPACITY> routine_{};
    std::size_t routine_head_ = 0;
    std::size_t routine_count_ = 0;
    std::array<Frame, EMERGENCY_CAPACITY> emergency_{};
    std::size_t emergency_head_ = 0;
    std::size_t emergency_count_ = 0;
    uint32_t routine_dropped_ = 0;
    uint32_t emergency_dropped_ = 0;
};

} // namespace omni::can

#pragma once

// Per-ID receiver rules (spec §4.3). One RxChannel per received CAN ID.
// Checks run in the stated order; a failing frame is dropped and counted by
// reason. Only accepted frames refresh the RX timeout (REQ-CAN-004/005/006).

#include "protocol.hpp"

#include <array>
#include <cstdint>

namespace omni::can {

enum class DropReason : uint8_t { BadDlc = 0, BadCrc, Duplicate, OutOfOrder, InvalidPayload, Count };

struct RxResult {
    bool accepted = false;
    DropReason reason = DropReason::Count; // meaningful only when !accepted
};

class RxChannel {
public:
    using PayloadValidator = bool (*)(const Payload&);
    static constexpr uint32_t NO_TIMEOUT = 0xFFFFFFFFU;
    static constexpr uint32_t MAX_FORWARD_DELTA = 10;
    static constexpr uint32_t RESYNC_FRAMES = 3;
    static constexpr uint32_t DROP_WINDOW_MS = 1000;
    static constexpr uint32_t DROP_LIMIT_PER_WINDOW = 20;

    RxChannel(uint16_t id, uint32_t timeout_ms, PayloadValidator validator);

    // On acceptance `payload_out` holds the payload.
    RxResult onFrame(const Frame& frame, uint32_t now_ms, Payload& payload_out);

    // True if no accepted frame yet, or the last one is older than the timeout.
    bool isStale(uint32_t now_ms) const;
    uint32_t lastAcceptedMs() const { return last_accept_ms_; }

    // Peer restart: the next frame re-synchronises the counter.
    void resync();

    uint32_t acceptedCount() const { return accepted_; }
    uint32_t lostCount() const { return lost_; }
    uint32_t dropCount(DropReason r) const { return drops_[static_cast<std::size_t>(r)]; }
    uint32_t totalDrops() const { return total_drops_; }
    // More than 20 drops within the current 1 s window -> link degraded.
    bool linkDegraded(uint32_t now_ms) const;

private:
    RxResult drop(DropReason r, uint32_t now_ms);

    uint16_t id_;
    uint32_t timeout_ms_;
    PayloadValidator validator_;

    bool ever_accepted_ = false;
    uint32_t last_accept_ms_ = 0;

    bool synced_ = false;
    uint8_t last_counter_ = 0;
    uint32_t streak_ = 0;
    uint8_t streak_last_ = 0;

    uint32_t accepted_ = 0;
    uint32_t lost_ = 0;
    uint32_t total_drops_ = 0;
    std::array<uint32_t, static_cast<std::size_t>(DropReason::Count)> drops_{};
    uint32_t window_start_ms_ = 0;
    uint32_t window_drops_ = 0;
};

} // namespace omni::can

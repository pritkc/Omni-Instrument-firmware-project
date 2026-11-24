#pragma once

// Sample-age contract (spec §3). Age is one byte in 1 ms units:
// 0-250 valid, 251-254 reserved (invalid), 255 unknown (invalid).

#include <cstdint>

namespace omni {

constexpr uint8_t AGE_MAX_ENCODABLE = 250;
constexpr uint8_t AGE_UNKNOWN = 255;
constexpr uint32_t A7_DRIVE_LATENCY_MS = 1;     // drive sample -> Sitara receipt
constexpr uint32_t A10_TX_PATH_MS = 2;          // stamp -> frame on the wire
constexpr uint32_t MAX_EFFECTIVE_AGE_MS = 20;   // older -> invalid data

inline bool ageByteValid(uint8_t age) { return age <= AGE_MAX_ENCODABLE; }

// Sender side: clamp to the encodable range; > 250 ms is reported as unknown.
inline uint8_t encodeAge(uint32_t age_ms)
{
    return age_ms > AGE_MAX_ENCODABLE ? AGE_UNKNOWN : static_cast<uint8_t>(age_ms);
}

struct EffectiveAge {
    bool valid = false;
    uint32_t age_ms = 0;
};

// Receiver side (§3 rule 4): effective_age = stamped + A10 + (now - rx_time).
// Invalid if the byte is reserved/unknown or the result exceeds 20 ms.
inline EffectiveAge effectiveAge(uint8_t stamped_age, uint32_t now_ms, uint32_t rx_time_ms)
{
    EffectiveAge r;
    if (!ageByteValid(stamped_age)) {
        return r;
    }
    r.age_ms = static_cast<uint32_t>(stamped_age) + A10_TX_PATH_MS + (now_ms - rx_time_ms);
    r.valid = r.age_ms <= MAX_EFFECTIVE_AGE_MS;
    return r;
}

} // namespace omni

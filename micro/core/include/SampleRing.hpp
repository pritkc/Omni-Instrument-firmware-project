#pragma once

// 32-entry ring of the micro's own M1/M2 samples (1 kHz => 32 ms of history,
// spec §3 rule 6). The monitor compares R1/R2 with the sample taken
// `effective_age` ago, not with the latest one (REQ-AGE-003).

#include <array>
#include <cstddef>
#include <cstdint>

namespace omni::micro {

struct SensorSample {
    uint32_t time_ms = 0;
    float current_a = 0.0F; // M1, RMS phase current
    float speed_rpm = 0.0F; // M2
    bool ok = false;        // sensor status OK
};

class SampleRing {
public:
    static constexpr std::size_t DEPTH = 32;
    static constexpr uint32_t MATCH_TOLERANCE_MS = 1; // 1 kHz sample spacing

    void push(const SensorSample& s);
    std::size_t size() const { return count_; }

    // Finds the stored sample closest to `target_ms` (within one sample spacing).
    // Returns false if the history does not reach that far back or has a gap.
    bool lookup(uint32_t target_ms, SensorSample& out) const;

private:
    std::array<SensorSample, DEPTH> buf_{};
    std::size_t head_ = 0;
    std::size_t count_ = 0;
};

} // namespace omni::micro

#include "SampleRing.hpp"

namespace omni::micro {

void SampleRing::push(const SensorSample& s)
{
    buf_[head_] = s;
    head_ = (head_ + 1U) % DEPTH;
    if (count_ < DEPTH) {
        ++count_;
    }
}

bool SampleRing::lookup(uint32_t target_ms, SensorSample& out) const
{
    bool found = false;
    uint32_t best_diff = 0;
    for (std::size_t i = 0; i < count_; ++i) {
        const SensorSample& s = buf_[i];
        const uint32_t d1 = s.time_ms - target_ms;
        const uint32_t d2 = target_ms - s.time_ms;
        const uint32_t diff = d1 < d2 ? d1 : d2; // wrap-safe absolute difference
        if (diff <= MATCH_TOLERANCE_MS && (!found || diff < best_diff)) {
            found = true;
            best_diff = diff;
            out = s;
        }
    }
    return found;
}

} // namespace omni::micro

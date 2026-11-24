#include "rx_channel.hpp"

namespace omni::can {

RxChannel::RxChannel(uint16_t id, uint32_t timeout_ms, PayloadValidator validator)
    : id_(id), timeout_ms_(timeout_ms), validator_(validator)
{
}

RxResult RxChannel::drop(DropReason r, uint32_t now_ms)
{
    ++drops_[static_cast<std::size_t>(r)];
    ++total_drops_;
    if (now_ms - window_start_ms_ >= DROP_WINDOW_MS) {
        window_start_ms_ = now_ms;
        window_drops_ = 0;
    }
    ++window_drops_;
    RxResult res;
    res.accepted = false;
    res.reason = r;
    return res;
}

RxResult RxChannel::onFrame(const Frame& frame, uint32_t now_ms, Payload& payload_out)
{
    Payload payload{};
    uint8_t counter = 0;

    // Rules 1 and 2: DLC, CRC (the CRC covers the ID this channel expects).
    const FrameCheck check = verifyFrame(frame, id_, payload, counter);
    if (check == FrameCheck::BadDlc) {
        return drop(DropReason::BadDlc, now_ms);
    }
    if (check == FrameCheck::BadCrc) {
        return drop(DropReason::BadCrc, now_ms);
    }

    // Rule 3: counter. After an RX timeout the counter is no longer trusted.
    if (synced_ && ever_accepted_ && timeout_ms_ != NO_TIMEOUT && (now_ms - last_accept_ms_) > timeout_ms_) {
        synced_ = false;
    }
    if (!synced_) {
        synced_ = true;
        last_counter_ = counter;
        streak_ = 0;
    } else {
        const uint32_t delta = static_cast<uint8_t>(counter - last_counter_);
        if (delta == 0U) {
            return drop(DropReason::Duplicate, now_ms);
        }
        if (delta <= MAX_FORWARD_DELTA) {
            lost_ += delta - 1U;
            last_counter_ = counter;
            streak_ = 0;
        } else {
            // Old or out-of-order. Three consecutive such frames that count up
            // consistently mean the peer restarted: re-synchronise to them
            // (those three frames are still dropped).
            if (streak_ > 0U && counter == static_cast<uint8_t>(streak_last_ + 1U)) {
                ++streak_;
            } else {
                streak_ = 1;
            }
            streak_last_ = counter;
            if (streak_ >= RESYNC_FRAMES) {
                last_counter_ = counter;
                streak_ = 0;
            }
            return drop(DropReason::OutOfOrder, now_ms);
        }
    }

    // Rule 4: transport-level payload validation.
    if (validator_ != nullptr && !validator_(payload)) {
        return drop(DropReason::InvalidPayload, now_ms);
    }

    // Rule 5: only accepted frames refresh the timeout.
    ever_accepted_ = true;
    last_accept_ms_ = now_ms;
    ++accepted_;
    payload_out = payload;
    RxResult res;
    res.accepted = true;
    return res;
}

bool RxChannel::isStale(uint32_t now_ms) const
{
    if (!ever_accepted_) {
        return true;
    }
    if (timeout_ms_ == NO_TIMEOUT) {
        return false;
    }
    return (now_ms - last_accept_ms_) > timeout_ms_;
}

void RxChannel::resync()
{
    synced_ = false;
    streak_ = 0;
}

bool RxChannel::linkDegraded(uint32_t now_ms) const
{
    return (now_ms - window_start_ms_) < DROP_WINDOW_MS && window_drops_ > DROP_LIMIT_PER_WINDOW;
}

} // namespace omni::can

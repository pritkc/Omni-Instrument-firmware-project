#include "tx_queue.hpp"

namespace omni::can {

bool TxQueue::pushRoutine(const Frame& f)
{
    bool dropped = false;
    if (routine_count_ == ROUTINE_CAPACITY) {
        routine_head_ = (routine_head_ + 1U) % ROUTINE_CAPACITY; // drop the oldest
        --routine_count_;
        ++routine_dropped_;
        dropped = true;
    }
    routine_[(routine_head_ + routine_count_) % ROUTINE_CAPACITY] = f;
    ++routine_count_;
    return dropped;
}

bool TxQueue::pushEmergency(const Frame& f)
{
    if (emergency_count_ == EMERGENCY_CAPACITY) {
        ++emergency_dropped_;
        return false;
    }
    emergency_[(emergency_head_ + emergency_count_) % EMERGENCY_CAPACITY] = f;
    ++emergency_count_;
    return true;
}

bool TxQueue::pop(Frame& out)
{
    if (emergency_count_ > 0U) {
        out = emergency_[emergency_head_];
        emergency_head_ = (emergency_head_ + 1U) % EMERGENCY_CAPACITY;
        --emergency_count_;
        return true;
    }
    if (routine_count_ > 0U) {
        out = routine_[routine_head_];
        routine_head_ = (routine_head_ + 1U) % ROUTINE_CAPACITY;
        --routine_count_;
        return true;
    }
    return false;
}

} // namespace omni::can

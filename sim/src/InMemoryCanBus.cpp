#include "InMemoryCanBus.hpp"

#include "age.hpp"

namespace omni::sim {

InMemoryCanBus::InMemoryCanBus() : sitara_port_(*this, Node::Sitara), micro_port_(*this, Node::Micro) {}

void InMemoryCanBus::inject(Node to, const can::Frame& frame, uint32_t now_ms)
{
    Pending p;
    p.frame = frame;
    p.due_ms = now_ms;
    (to == Node::Sitara ? to_sitara_ : to_micro_).push_back(p);
}

void InMemoryCanBus::enqueue(Node from, const can::Frame& frame_in, uint32_t now_ms)
{
    can::Frame frame = frame_in;
    sent_ids_[index(from)].insert(frame_in.id);
    bool duplicate = false;
    auto it = rules_[index(from)].find(frame.id);
    if (it != rules_[index(from)].end()) {
        Rule& r = it->second;
        if (r.drop_all || r.drop > 0U) {
            if (r.drop > 0U) {
                --r.drop;
            }
            ++discarded_injected_;
            return;
        }
        if (r.mutate) {
            can::Payload p{};
            for (std::size_t i = 0; i < can::PAYLOAD_LEN; ++i) {
                p[i] = frame.data[i];
            }
            r.mutate(p);
            frame = can::encodeFrame(frame.id, p, frame.data[6]);
        }
        if (r.corrupt > 0U) {
            --r.corrupt;
            frame.data[7] = static_cast<uint8_t>(frame.data[7] ^ 0xFFU);
        }
        if (r.dup > 0U) {
            --r.dup;
            duplicate = true;
        }
    }
    if (drop_next_[index(from)] > 0U) {
        --drop_next_[index(from)];
        ++discarded_injected_;
        return;
    }
    // Transport-delay contract: late age-carrying frames are discarded.
    if (carriesAge(frame.id) && delay_ms_ > A10_TX_PATH_MS) {
        ++discarded_late_;
        return;
    }
    Pending p;
    p.frame = frame;
    p.due_ms = now_ms + delay_ms_;
    std::deque<Pending>& q = (from == Node::Sitara) ? to_micro_ : to_sitara_;
    q.push_back(p);
    if (duplicate) {
        q.push_back(p);
    }
}

std::vector<can::Frame> InMemoryCanBus::collect(Node to, uint32_t now_ms)
{
    std::deque<Pending>& q = (to == Node::Sitara) ? to_sitara_ : to_micro_;
    std::vector<can::Frame> out;
    while (!q.empty() && static_cast<int32_t>(now_ms - q.front().due_ms) >= 0) {
        out.push_back(q.front().frame);
        q.pop_front();
        ++delivered_;
    }
    return out;
}

} // namespace omni::sim

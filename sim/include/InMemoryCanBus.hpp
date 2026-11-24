#pragma once

// Main SIL transport. Implements the transport-delay contract of spec §3
// rule 8 exactly: an age-carrying frame (0x110, 0x130) whose delivery would
// complete later than A10 after its stamp is DISCARDED and counted, never
// delivered late.

#include "can_port.hpp"
#include "protocol.hpp"

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <set>
#include <vector>

namespace omni::sim {

enum class Node : uint8_t { Sitara = 0, Micro = 1 };

class InMemoryCanBus {
public:
    InMemoryCanBus();

    ICanTx& port(Node from) { return from == Node::Sitara ? sitara_port_ : micro_port_; }

    // Frames due at `to` by `now_ms`, oldest first.
    std::vector<can::Frame> collect(Node to, uint32_t now_ms);

    // Fault injection / configuration (used by the SIL scenarios).
    void setDelayMs(uint32_t delay_ms) { delay_ms_ = delay_ms; }
    void dropNext(Node from, uint32_t count) { drop_next_[index(from)] = count; }
    // Per-ID fault injection on frames sent by `from`.
    void corruptNext(Node from, uint16_t id, uint32_t n) { rule(from, id).corrupt = n; }  // bad CRC
    void duplicateNext(Node from, uint16_t id, uint32_t n) { rule(from, id).dup = n; }
    void dropNextId(Node from, uint16_t id, uint32_t n) { rule(from, id).drop = n; }
    void dropAll(Node from, uint16_t id, bool on) { rule(from, id).drop_all = on; }
    // Rewrites the payload (the CRC is recomputed). Pass nullptr to clear.
    void setMutator(Node from, uint16_t id, std::function<void(can::Payload&)> fn) { rule(from, id).mutate = std::move(fn); }
    // Delivers a frame to `to` directly (a frame built by the test).
    void inject(Node to, const can::Frame& frame, uint32_t now_ms);
    // IDs each node has transmitted (REQ-CAN-001: one sender per ID).
    const std::set<uint16_t>& sentIds(Node from) const { return sent_ids_[index(from)]; }
    uint32_t discardedLate() const { return discarded_late_; }
    uint32_t discardedInjected() const { return discarded_injected_; }
    uint32_t delivered() const { return delivered_; }

    static bool carriesAge(uint16_t id)
    {
        return id == can::ID_DRIVE_ACTUALS || id == can::ID_MICRO_ACTUALS;
    }

private:
    struct Pending {
        can::Frame frame;
        uint32_t due_ms = 0;
    };
    class Port : public ICanTx {
    public:
        Port(InMemoryCanBus& bus, Node from) : bus_(bus), from_(from) {}
        void transmit(const can::Frame& frame, uint32_t now_ms) override { bus_.enqueue(from_, frame, now_ms); }

    private:
        InMemoryCanBus& bus_;
        Node from_;
    };

    struct Rule {
        uint32_t corrupt = 0;
        uint32_t dup = 0;
        uint32_t drop = 0;
        bool drop_all = false;
        std::function<void(can::Payload&)> mutate;
    };
    Rule& rule(Node from, uint16_t id) { return rules_[index(from)][id]; }

    static std::size_t index(Node n) { return static_cast<std::size_t>(n); }
    void enqueue(Node from, const can::Frame& frame, uint32_t now_ms);

    Port sitara_port_;
    Port micro_port_;
    std::deque<Pending> to_sitara_;
    std::deque<Pending> to_micro_;
    std::map<uint16_t, Rule> rules_[2];
    std::set<uint16_t> sent_ids_[2];
    uint32_t delay_ms_ = 0;
    uint32_t drop_next_[2] = {0, 0};
    uint32_t discarded_late_ = 0;
    uint32_t discarded_injected_ = 0;
    uint32_t delivered_ = 0;
};

} // namespace omni::sim

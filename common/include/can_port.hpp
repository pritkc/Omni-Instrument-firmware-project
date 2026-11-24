#pragma once

#include "protocol.hpp"

#include <cstdint>

namespace omni {

// Transmit side of a CAN transport. `now_ms` is the moment the age was stamped,
// so the transport can enforce the transport-delay contract (spec §3 rule 8).
class ICanTx {
public:
    virtual ~ICanTx() = default;
    virtual void transmit(const can::Frame& frame, uint32_t now_ms) = 0;
};

} // namespace omni

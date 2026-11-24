#pragma once

#include <cstddef>
#include <cstdint>

namespace omni {

// CRC-8/SAE-J1850: poly 0x1D, init 0xFF, final XOR 0xFF (spec §4.1).
// Check value for the ASCII string "123456789" is 0x4B.
uint8_t crc8J1850(const uint8_t* data, std::size_t len);

} // namespace omni

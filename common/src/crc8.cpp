#include "crc8.hpp"

namespace omni {

uint8_t crc8J1850(const uint8_t* data, std::size_t len)
{
    uint8_t crc = 0xFFU;
    for (std::size_t i = 0; i < len; ++i) {
        crc = static_cast<uint8_t>(crc ^ data[i]);
        for (int bit = 0; bit < 8; ++bit) {
            if ((crc & 0x80U) != 0U) {
                crc = static_cast<uint8_t>((static_cast<unsigned>(crc) << 1U) ^ 0x1DU);
            } else {
                crc = static_cast<uint8_t>(static_cast<unsigned>(crc) << 1U);
            }
        }
    }
    return static_cast<uint8_t>(crc ^ 0xFFU);
}

} // namespace omni

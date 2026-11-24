#include "protocol.hpp"

#include "crc8.hpp"

namespace omni::can {

namespace {

void put16(Payload& p, std::size_t i, uint16_t v)
{
    p[i] = static_cast<uint8_t>(v & 0xFFU);
    p[i + 1U] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
}

uint16_t get16(const Payload& p, std::size_t i)
{
    return static_cast<uint16_t>(static_cast<unsigned>(p[i]) | (static_cast<unsigned>(p[i + 1U]) << 8U));
}

void putI16(Payload& p, std::size_t i, int16_t v) { put16(p, i, static_cast<uint16_t>(v)); }
int16_t getI16(const Payload& p, std::size_t i) { return static_cast<int16_t>(get16(p, i)); }

bool zeroFrom(const Payload& p, std::size_t first)
{
    for (std::size_t i = first; i < PAYLOAD_LEN; ++i) {
        if (p[i] != 0U) {
            return false;
        }
    }
    return true;
}

bool speedInRange(int16_t v) { return v >= -WIRE_SPEED_LIMIT_RPM && v <= WIRE_SPEED_LIMIT_RPM; }
bool currentInRange(int16_t v) { return v >= -WIRE_CURRENT_LIMIT_CA && v <= WIRE_CURRENT_LIMIT_CA; }
bool currentInRangeU(uint16_t v) { return v <= WIRE_CURRENT_LIMIT_CA; }

} // namespace

uint8_t frameCrc(uint16_t id, const Payload& payload, uint8_t counter)
{
    uint8_t buf[PAYLOAD_LEN + 3U];
    buf[0] = static_cast<uint8_t>(id & 0xFFU);
    buf[1] = static_cast<uint8_t>((id >> 8U) & 0xFFU);
    for (std::size_t i = 0; i < PAYLOAD_LEN; ++i) {
        buf[2U + i] = payload[i];
    }
    buf[2U + PAYLOAD_LEN] = counter;
    return crc8J1850(buf, sizeof(buf));
}

Frame encodeFrame(uint16_t id, const Payload& payload, uint8_t counter)
{
    Frame f;
    f.id = id;
    f.dlc = 8;
    for (std::size_t i = 0; i < PAYLOAD_LEN; ++i) {
        f.data[i] = payload[i];
    }
    f.data[6] = counter;
    f.data[7] = frameCrc(id, payload, counter);
    return f;
}

FrameCheck verifyFrame(const Frame& frame, uint16_t expected_id, Payload& payload_out, uint8_t& counter_out)
{
    if (frame.dlc != 8U) {
        return FrameCheck::BadDlc;
    }
    Payload p{};
    for (std::size_t i = 0; i < PAYLOAD_LEN; ++i) {
        p[i] = frame.data[i];
    }
    const uint8_t counter = frame.data[6];
    if (frame.data[7] != frameCrc(expected_id, p, counter)) {
        return FrameCheck::BadCrc;
    }
    payload_out = p;
    counter_out = counter;
    return FrameCheck::Ok;
}

// ---- pack -----------------------------------------------------------------------

Payload pack(const EmergencyStop& m)
{
    Payload p{};
    p[0] = m.reason;
    p[1] = m.detail;
    return p;
}

Payload pack(const SitaraFaultStatus& m)
{
    Payload p{};
    p[0] = m.algo_fault_bits;
    p[1] = m.sm_state;
    p[2] = m.cmm_state;
    put16(p, 3, m.sm_fault_bits);
    p[5] = m.response_code;
    return p;
}

Payload pack(const MicroStatus& m)
{
    Payload p{};
    p[0] = m.flags;
    p[1] = m.current_state;
    p[2] = m.speed_state;
    p[3] = m.last_reset_id;
    p[4] = m.last_reset_result;
    p[5] = m.sitara_boot_id;
    return p;
}

Payload pack(const CommandedTarget& m)
{
    Payload p{};
    p[0] = m.mode;
    p[1] = m.flags;
    putI16(p, 2, m.current_cA);
    putI16(p, 4, m.speed_rpm);
    return p;
}

Payload pack(const DriveActuals& m)
{
    Payload p{};
    put16(p, 0, m.current_cA);
    putI16(p, 2, m.speed_rpm);
    p[4] = static_cast<uint8_t>((m.commutator_state & 0x0FU) | ((m.drive_flags & 0x0FU) << 4U));
    p[5] = m.age;
    return p;
}

Payload pack(const MicroActuals& m)
{
    Payload p{};
    put16(p, 0, m.current_cA);
    putI16(p, 2, m.speed_rpm);
    p[4] = m.sensor_status;
    p[5] = m.age;
    return p;
}

Payload pack(const Heartbeat& m)
{
    Payload p{};
    p[0] = static_cast<uint8_t>(m.uptime_ms & 0xFFU);
    p[1] = static_cast<uint8_t>((m.uptime_ms >> 8U) & 0xFFU);
    p[2] = static_cast<uint8_t>((m.uptime_ms >> 16U) & 0xFFU);
    p[3] = static_cast<uint8_t>((m.uptime_ms >> 24U) & 0xFFU);
    p[4] = m.boot_id;
    p[5] = m.sw_version;
    return p;
}

Payload pack(const ResetRequest& m)
{
    Payload p{};
    p[0] = m.request_id;
    p[1] = m.target_mask;
    p[2] = m.boot_id;
    return p;
}

// ---- unpack (transport-level validation, receiver rule 4) ---------------------------

bool unpack(const Payload& p, EmergencyStop& m)
{
    if (!zeroFrom(p, 2)) {
        return false;
    }
    m.reason = p[0];
    m.detail = p[1];
    return true;
}

bool unpack(const Payload& p, SitaraFaultStatus& m)
{
    if ((p[0] & ~0x07U) != 0U || p[1] > static_cast<uint8_t>(SmState::SafeStop) || p[2] > 4U || p[5] > 3U) {
        return false;
    }
    m.algo_fault_bits = p[0];
    m.sm_state = p[1];
    m.cmm_state = p[2];
    m.sm_fault_bits = get16(p, 3);
    m.response_code = p[5];
    return true;
}

bool unpack(const Payload& p, MicroStatus& m)
{
    if ((p[0] & MS_RESERVED_MASK) != 0U || p[1] > 2U || p[2] > 2U) {
        return false;
    }
    m.flags = p[0];
    m.current_state = p[1];
    m.speed_state = p[2];
    m.last_reset_id = p[3];
    m.last_reset_result = p[4];
    m.sitara_boot_id = p[5];
    return true;
}

bool unpack(const Payload& p, CommandedTarget& m)
{
    const int16_t cur = getI16(p, 2);
    const int16_t spd = getI16(p, 4);
    if (p[0] > static_cast<uint8_t>(OpMode::Speed) || p[1] != 0U || !currentInRange(cur) || !speedInRange(spd)) {
        return false;
    }
    m.mode = p[0];
    m.flags = p[1];
    m.current_cA = cur;
    m.speed_rpm = spd;
    return true;
}

bool unpack(const Payload& p, DriveActuals& m)
{
    const uint16_t cur = get16(p, 0);
    const int16_t spd = getI16(p, 2);
    if (!currentInRangeU(cur) || !speedInRange(spd)) {
        return false;
    }
    m.current_cA = cur;
    m.speed_rpm = spd;
    m.commutator_state = static_cast<uint8_t>(p[4] & 0x0FU);
    m.drive_flags = static_cast<uint8_t>((p[4] >> 4U) & 0x0FU);
    m.age = p[5]; // age validity is a data-validity rule (§3), not a transport rule
    return true;
}

bool unpack(const Payload& p, MicroActuals& m)
{
    const uint16_t cur = get16(p, 0);
    const int16_t spd = getI16(p, 2);
    if (!currentInRangeU(cur) || !speedInRange(spd)) {
        return false;
    }
    m.current_cA = cur;
    m.speed_rpm = spd;
    m.sensor_status = p[4];
    m.age = p[5];
    return true;
}

bool unpack(const Payload& p, Heartbeat& m)
{
    m.uptime_ms = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8U) |
                  (static_cast<uint32_t>(p[2]) << 16U) | (static_cast<uint32_t>(p[3]) << 24U);
    m.boot_id = p[4];
    m.sw_version = p[5];
    return true;
}

bool unpack(const Payload& p, ResetRequest& m)
{
    if (p[0] == 0U || !zeroFrom(p, 3)) {
        return false;
    }
    m.request_id = p[0];
    m.target_mask = p[1]; // passed through: a bad mask is REJECTED_INVALID, not a drop
    m.boot_id = p[2];
    return true;
}

} // namespace omni::can

#pragma once

// CAN protocol between Sitara and micro (spec §4.1-4.2).
// Every field is packed explicitly, little-endian, byte by byte (REQ-CAN-002).
// Structs are never copied onto the wire.

#include <array>
#include <cstddef>
#include <cstdint>

namespace omni::can {

// ---- IDs (one sender per ID, REQ-CAN-001) ---------------------------------
constexpr uint16_t ID_ESTOP_SITARA = 0x010; // Sitara -> micro
constexpr uint16_t ID_ESTOP_MICRO = 0x011;  // micro  -> Sitara
constexpr uint16_t ID_SITARA_FAULT = 0x020; // Sitara -> micro
constexpr uint16_t ID_MICRO_STATUS = 0x030; // micro  -> Sitara
constexpr uint16_t ID_TARGET = 0x100;       // Sitara -> micro
constexpr uint16_t ID_DRIVE_ACTUALS = 0x110;// Sitara -> micro
constexpr uint16_t ID_MICRO_ACTUALS = 0x130;// micro  -> Sitara
constexpr uint16_t ID_HEARTBEAT_SITARA = 0x200;
constexpr uint16_t ID_HEARTBEAT_MICRO = 0x201;
constexpr uint16_t ID_RESET_REQUEST = 0x300;// Sitara -> micro

// ---- Ranges (A4, A5) in wire units ------------------------------------------
constexpr int32_t WIRE_CURRENT_LIMIT_CA = 30000; // 300 A at 0.01 A
constexpr int32_t WIRE_SPEED_LIMIT_RPM = 30000;

// ---- Frame ------------------------------------------------------------------
constexpr std::size_t PAYLOAD_LEN = 6;
using Payload = std::array<uint8_t, PAYLOAD_LEN>;

struct Frame {
    uint16_t id = 0;
    uint8_t dlc = 8;
    std::array<uint8_t, 8> data{};
};

// CRC over [ID low, ID high, payload[0..5], counter] (REQ-CAN-003).
uint8_t frameCrc(uint16_t id, const Payload& payload, uint8_t counter);
Frame encodeFrame(uint16_t id, const Payload& payload, uint8_t counter);

enum class FrameCheck : uint8_t { Ok, BadDlc, BadCrc };
// Checks DLC and CRC (receiver rules 1-2). `expected_id` is the ID the receiver
// believes the frame carries, so a frame sent under another ID fails the CRC.
FrameCheck verifyFrame(const Frame& frame, uint16_t expected_id, Payload& payload_out,
                       uint8_t& counter_out);

// ---- Enumerations ---------------------------------------------------------------
enum class OpMode : uint8_t { Off = 0, Torque = 1, Speed = 2 };

enum class SmState : uint8_t { Init = 0, Standby = 1, Running = 2, Stopping = 3, Fault = 4, SafeStop = 5 };

// 0x030 byte 0 flag bits (§4.2, §6.5)
constexpr uint8_t MS_LAMP_ON = 0x01;
constexpr uint8_t MS_CURRENT_FAULT = 0x02;
constexpr uint8_t MS_SPEED_FAULT = 0x04;
constexpr uint8_t MS_REPORTED_INVALID = 0x08;
constexpr uint8_t MS_SENSOR_INVALID = 0x10;
constexpr uint8_t MS_LINK_LOST = 0x20; // Sitara link lost (0x200 stale) or degraded (drops / RX overflow)
constexpr uint8_t MS_MONITOR_READY = 0x40;
constexpr uint8_t MS_RESERVED_MASK = 0x80;

// 0x110 byte 4 bits 4-7: drive flags, the low nibble of the Sitara's AlgoActuals.flags.
constexpr uint8_t DRIVE_FLAGS_STATUS_OK = 0x04; // drive status word reports no drive fault (S5 validity, §2.1)

// Reset results in 0x030 byte 4 (spec §4.4)
constexpr uint8_t RESET_NONE = 0;
constexpr uint8_t RESET_APPLIED = 1;
constexpr uint8_t RESET_REJECTED_NOT_HEALTHY = 2;
constexpr uint8_t RESET_REJECTED_INVALID = 3;
constexpr uint8_t RESET_TARGET_CURRENT = 0x01;
constexpr uint8_t RESET_TARGET_SPEED = 0x02;

// ---- Messages ----------------------------------------------------------------
struct EmergencyStop { // 0x010 (detail = SM state), 0x011 (detail = fault flags)
    uint8_t reason = 0;
    uint8_t detail = 0;
};

struct SitaraFaultStatus { // 0x020
    uint8_t algo_fault_bits = 0;
    uint8_t sm_state = 0;
    uint8_t cmm_state = 0;
    uint16_t sm_fault_bits = 0;
    uint8_t response_code = 0;
};

struct MicroStatus { // 0x030
    uint8_t flags = 0;
    uint8_t current_state = 0;
    uint8_t speed_state = 0;
    uint8_t last_reset_id = 0;
    uint8_t last_reset_result = 0;
    uint8_t sitara_boot_id = 0;
};

struct CommandedTarget { // 0x100
    uint8_t mode = 0;
    uint8_t flags = 0;
    int16_t current_cA = 0;
    int16_t speed_rpm = 0;
};

struct DriveActuals { // 0x110
    uint16_t current_cA = 0; // R1: RMS phase current, 0.01 A
    int16_t speed_rpm = 0;   // R2
    uint8_t commutator_state = 0; // 4 bits
    uint8_t drive_flags = 0;      // 4 bits
    uint8_t age = 255;
};

struct MicroActuals { // 0x130
    uint16_t current_cA = 0;
    int16_t speed_rpm = 0;
    uint8_t sensor_status = 0;
    uint8_t age = 255;
};

struct Heartbeat { // 0x200 / 0x201
    uint32_t uptime_ms = 0;
    uint8_t boot_id = 0;
    uint8_t sw_version = 0;
};

struct ResetRequest { // 0x300
    uint8_t request_id = 0;
    uint8_t target_mask = 0;
    uint8_t boot_id = 0;
};

// pack(): fields -> payload (reserved bytes zero).
Payload pack(const EmergencyStop& m);
Payload pack(const SitaraFaultStatus& m);
Payload pack(const MicroStatus& m);
Payload pack(const CommandedTarget& m);
Payload pack(const DriveActuals& m);
Payload pack(const MicroActuals& m);
Payload pack(const Heartbeat& m);
Payload pack(const ResetRequest& m);

// unpack(): payload -> fields. Returns false when the frame is not well formed
// (receiver rule 4: enum range, reserved bytes/bits zero, A4/A5 limits). It does
// not judge command parameters (a bad reset target mask is passed through).
bool unpack(const Payload& p, EmergencyStop& m);
bool unpack(const Payload& p, SitaraFaultStatus& m);
bool unpack(const Payload& p, MicroStatus& m);
bool unpack(const Payload& p, CommandedTarget& m);
bool unpack(const Payload& p, DriveActuals& m);
bool unpack(const Payload& p, MicroActuals& m);
bool unpack(const Payload& p, Heartbeat& m);
bool unpack(const Payload& p, ResetRequest& m);

// Adapter for RxChannel: transport-level validation of message type T.
template <typename T>
bool payloadValid(const Payload& p)
{
    T scratch;
    return unpack(p, scratch);
}

} // namespace omni::can

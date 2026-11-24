#pragma once

// Internal API structs (spec §8.1). Each is <= 6 bytes (REQ-API-001), uses the
// wire scaling, and is never serialised to CAN directly.

#include <cstdint>

namespace omni::sitara {

struct TargetCommand { uint8_t mode; uint8_t seq; int16_t current_cA; int16_t speed_rpm; }; // TH -> SM
struct AlgoCommand { uint8_t mode; uint8_t flags; int16_t current_cA; int16_t speed_rpm; }; // SM -> algorithm
struct AlgoActuals { int16_t current_cA; int16_t speed_rpm; uint8_t commutator_state; uint8_t flags; };
struct AlgoFaults { uint8_t bits; uint8_t reserved; };

static_assert(sizeof(TargetCommand) <= 6, "API struct must be < 8 bytes (<= 6)");
static_assert(sizeof(AlgoCommand) <= 6, "API struct must be < 8 bytes (<= 6)");
static_assert(sizeof(AlgoActuals) <= 6, "API struct must be < 8 bytes (<= 6)");
static_assert(sizeof(AlgoFaults) <= 6, "API struct must be < 8 bytes (<= 6)");

// AlgoCommand.flags
constexpr uint8_t ALGO_FLAG_FAULT_STOP = 0x01; // fault-stop override (§7.2)
constexpr uint8_t ALGO_FLAG_DISABLE = 0x02;    // request drive output disable

// AlgoActuals.flags (the low nibble is forwarded as "drive flags" in 0x110)
constexpr uint8_t DRIVE_FLAG_OP = 0x01;              // EtherCAT in OP
constexpr uint8_t DRIVE_FLAG_OUTPUT_DISABLED = 0x02; // status word: output disabled
constexpr uint8_t DRIVE_FLAG_STATUS_OK = 0x04;       // same bit as can::DRIVE_FLAGS_STATUS_OK in 0x110

// AlgoFaults.bits (S7)
constexpr uint8_t ALGO_FAULT_HEARTBEAT = 0x01;
constexpr uint8_t ALGO_FAULT_CURRENT_MEAS = 0x02;
constexpr uint8_t ALGO_FAULT_SPEED_MEAS = 0x04;

// What the algorithm adapter returns after each control cycle.
struct AlgoOutputs {
    int16_t current_ref_cA = 0; // S4: the q-axis reference sent to the drive this cycle
    AlgoActuals actuals{};      // S5, S6, commutator state, drive flags
    AlgoFaults faults{};        // S7
};

// Fixed interface to the existing control algorithm (the commutator interface
// is not ours to change). The real adapter lives behind this.
class IControlAlgorithm {
public:
    virtual ~IControlAlgorithm() = default;
    virtual AlgoOutputs run(const AlgoCommand& cmd) = 0;
    // A17 / Q-11: does the algorithm honour the FAULT_STOP override?
    virtual bool supportsFaultStop() const = 0;
    // P2 (F14): false = the master leaves OP and stops cyclic process data, so the
    // drive's own watchdog disables the output.
    virtual void setProcessDataEnabled(bool enabled) = 0;
};

} // namespace omni::sitara

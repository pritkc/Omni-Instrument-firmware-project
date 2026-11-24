#pragma once

// One Sitara control cycle (A1 = 1 ms): receive -> align and run the CMM ->
// state machine -> algorithm -> transmit. All timing comes from the caller.

#include "CommsRouter.hpp"
#include "CurrentMismatchMonitor.hpp"
#include "StateMachine.hpp"
#include "api_types.hpp"
#include "can_port.hpp"
#include "signal_model.hpp"

#include <array>
#include <cstdint>

namespace omni::sitara {

class SitaraApp {
public:
    static constexpr uint32_t PERIODIC_MS = 10;
    static constexpr uint32_t HEARTBEAT_MS = 100;
    static constexpr uint8_t SW_VERSION = 1;

    SitaraApp(IControlAlgorithm& algo, ICanTx& tx, uint8_t boot_id);

    void onCanFrame(const can::Frame& frame, uint32_t now_ms);
    void onTargetCommand(const TargetCommand& cmd, uint32_t now_ms);
    void setTargetHandlerAck(bool ack) { target_handler_ack_ = ack; }
    // Operator/Target Handler reset. Also starts the micro reset handshake (§4.4)
    // when the micro reported a divergence fault.
    void requestReset(uint32_t now_ms);
    // Reset handshake pieces exposed for the SIL tests (request ID, target mask, boot ID).
    void sendResetRequest(uint8_t request_id, uint8_t mask, uint8_t boot_id, uint32_t now_ms);
    void sendRaw(uint16_t id, const can::Payload& payload, uint32_t now_ms); // fault injection
    // Request IDs run 1..255 and wrap to 1, never 0 (spec §4.4 rule 6).
    static uint8_t nextRequestId(uint8_t id) { return id == 255U ? uint8_t{1} : static_cast<uint8_t>(id + 1U); }
    void setBootId(uint8_t boot_id) { boot_id_ = boot_id; }
    uint8_t bootId() const { return boot_id_; }
    // Platform events.
    void onBusOff(uint32_t now_ms);

    struct ResetOutcome {
        bool active = false;
        uint8_t request_id = 0;
        uint8_t result = 0;      // 0 none yet, else RESET_* ; 0xFF = timed out
    };
    const ResetOutcome& microReset() const { return reset_; }

    void cycle(uint32_t now_ms);

    can::SmState state() const { return sm_.state(); }
    const StateMachine& stateMachine() const { return sm_; }
    const CurrentMismatchMonitor& cmm() const { return cmm_; }
    const CommsRouter& router() const { return router_; }
    const AlgoOutputs& lastAlgoOutputs() const { return last_out_; }
    const SmOutputs& lastSmOutputs() const { return last_sm_; }

private:
    void sendFrame(uint16_t id, const can::Payload& payload, uint32_t now_ms);
    uint8_t& txCounter(uint16_t id);
    void transmitPeriodic(uint32_t now_ms);
    void serviceReset(uint32_t now_ms);
    bool linkDegraded(uint32_t now_ms) const;

    IControlAlgorithm& algo_;
    ICanTx& tx_;
    uint8_t boot_id_;

    CommsRouter router_;
    CurrentMismatchMonitor cmm_;
    StateMachine sm_;
    ReferenceDelayLine s4_delay_;

    bool target_handler_ack_ = false;
    bool have_out_ = false;
    AlgoOutputs last_out_{};
    uint32_t actuals_time_ms_ = 0;
    SmOutputs last_sm_{};
    float cmm_target_current_a_ = 0.0F;

    ResetOutcome reset_{};
    uint8_t next_reset_id_ = 1;
    uint32_t reset_start_ms_ = 0;
    uint32_t reset_last_tx_ms_ = 0;
    std::array<uint32_t, 4> bus_offs_{};
    uint32_t bus_off_count_ = 0;

    std::array<uint8_t, 6> tx_counters_{};
    bool sent_any_ = false;
    uint32_t last_periodic_ms_ = 0;
    uint32_t last_heartbeat_ms_ = 0;
    bool have_last_status_ = false;
    can::SitaraFaultStatus last_status_sent_{};
};

} // namespace omni::sitara

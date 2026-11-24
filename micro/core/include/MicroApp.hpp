#pragma once

// Micro application logic (portable, no HAL). The platform layer calls:
//   onCanFrame()      from the CAN RX interrupt (timestamp + queue only)
//   onSensorSample()  every 1 ms
//   task10ms()        every 10 ms: decode, monitors, 0x030/0x130/0x011
//   task100ms()       every 100 ms: heartbeat 0x201
//
// Also handles the reset handshake (0x300, spec §4.4) and the peer-session rule.

#include "DivergenceMonitor.hpp"
#include "SampleRing.hpp"
#include "age.hpp"
#include "can_port.hpp"
#include "protocol.hpp"
#include "rx_channel.hpp"

#include <array>
#include <cstdint>

namespace omni::micro {

class MicroApp {
public:
    static constexpr uint32_t SENSOR_FRESH_MS = 5;       // §6.1 freshness check
    static constexpr uint32_t LINK_LOST_MS = 300;        // 0x200 stale
    static constexpr uint32_t FAULT_RAMP_CONTEXT_MS = 32;// ring depth
    static constexpr std::size_t RX_QUEUE_DEPTH = 32;
    static constexpr uint8_t SW_VERSION = 1;

    MicroApp(ICanTx& tx, uint8_t boot_id);

    void onCanFrame(const can::Frame& frame, uint32_t rx_time_ms);
    void onSensorSample(uint32_t now_ms, float current_a, float speed_rpm, bool ok);
    void task10ms(uint32_t now_ms);
    void task100ms(uint32_t now_ms);

    // Observers (tests, platform glue).
    bool lampRequested() const { return lamp_on_; }
    bool monitorReady() const { return ready_; }
    bool linkLost() const { return link_lost_; }
    bool linkDegraded() const { return link_degraded_; }
    const DivergenceMonitor& currentMonitor() const { return current_monitor_; }
    const DivergenceMonitor& speedMonitor() const { return speed_monitor_; }
    uint32_t rxQueueOverflows() const { return rx_overflows_; }
    uint32_t olderSessionDrops() const { return older_session_drops_; }
    uint32_t resetEvaluations() const { return reset_evaluations_; }
    uint8_t lastResetResult() const { return record_valid_ ? record_result_ : 0U; }
    const can::RxChannel& channel(uint16_t id) const;

private:
    struct QueuedFrame {
        can::Frame frame;
        uint32_t rx_time_ms = 0;
    };
    enum ChannelIndex : std::size_t { CH_ESTOP, CH_FAULT, CH_TARGET, CH_ACTUALS, CH_HEARTBEAT, CH_RESET, CH_COUNT };

    void processFrame(const QueuedFrame& q, uint32_t now_ms);
    bool observeSitaraBoot(uint8_t boot_id); // false: older session, frame dropped
    void handleReset(const can::ResetRequest& rr, uint32_t now_ms);
    void sendFrame(uint16_t id, const can::Payload& payload, uint32_t now_ms);
    uint8_t& txCounter(uint16_t id);

    ICanTx& tx_;
    uint8_t boot_id_;

    std::array<QueuedFrame, RX_QUEUE_DEPTH> queue_{};
    std::size_t q_head_ = 0;
    std::size_t q_count_ = 0;
    uint32_t rx_overflows_ = 0;
    bool overflow_seen_ = false;
    uint32_t last_overflow_ms_ = 0;

    std::array<can::RxChannel, CH_COUNT> channels_;
    std::array<uint8_t, 4> tx_counters_{};

    // Latest accepted Sitara data.
    bool have_actuals_ = false;
    can::DriveActuals actuals_{};
    uint32_t actuals_rx_ms_ = 0;
    bool have_ramp_context_ = false;
    uint32_t ramp_context_rx_ms_ = 0;
    bool session_known_ = false;
    uint8_t sitara_boot_id_ = 0;
    uint32_t older_session_drops_ = 0;

    // Reset record (boot ID, request ID, result) - one record, spec §4.4.
    bool record_valid_ = false;
    uint8_t record_boot_ = 0;
    uint8_t record_id_ = 0;
    uint8_t record_result_ = 0;
    uint32_t reset_evaluations_ = 0;

    // Sensors.
    SampleRing ring_;
    bool sensor_ever_ok_ = false;
    uint32_t sensor_last_ok_ms_ = 0;
    SensorSample latest_sample_{};
    bool have_sample_ = false;

    DivergenceMonitor current_monitor_;
    DivergenceMonitor speed_monitor_;

    bool first_comparison_done_ = false;
    bool lamp_on_ = true; // on until the first valid comparison (§6.3)
    bool ready_ = false;
    bool link_lost_ = true;
    bool link_degraded_ = false;
};

} // namespace omni::micro

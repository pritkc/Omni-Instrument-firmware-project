#include "SitaraApp.hpp"

#include "age.hpp"

#include <cmath>

namespace omni::sitara {

namespace {

// |S5| <= 327 A, so the RMS value (<= 231 A) always fits in a u16 of 0.01 A.
uint16_t toCentiAmpsUnsigned(float amps) { return static_cast<uint16_t>(std::lround(std::fabs(amps) * 100.0F)); }

} // namespace

SitaraApp::SitaraApp(IControlAlgorithm& algo, ICanTx& tx, uint8_t boot_id) : algo_(algo), tx_(tx), boot_id_(boot_id) {}

void SitaraApp::onCanFrame(const can::Frame& frame, uint32_t now_ms)
{
    router_.onCanFrame(frame, now_ms);
}

void SitaraApp::onTargetCommand(const TargetCommand& cmd, uint32_t now_ms)
{
    sm_.onTargetCommand(cmd, now_ms);
}

uint8_t& SitaraApp::txCounter(uint16_t id)
{
    switch (id) {
    case can::ID_ESTOP_SITARA: return tx_counters_[0];
    case can::ID_SITARA_FAULT: return tx_counters_[1];
    case can::ID_TARGET: return tx_counters_[2];
    case can::ID_DRIVE_ACTUALS: return tx_counters_[3];
    case can::ID_HEARTBEAT_SITARA: return tx_counters_[4];
    default: return tx_counters_[5];
    }
}

void SitaraApp::sendFrame(uint16_t id, const can::Payload& payload, uint32_t now_ms)
{
    uint8_t& counter = txCounter(id);
    tx_.transmit(can::encodeFrame(id, payload, counter), now_ms);
    counter = static_cast<uint8_t>(counter + 1U);
}

void SitaraApp::sendRaw(uint16_t id, const can::Payload& payload, uint32_t now_ms)
{
    sendFrame(id, payload, now_ms);
}

void SitaraApp::sendResetRequest(uint8_t request_id, uint8_t mask, uint8_t boot_id, uint32_t now_ms)
{
    can::ResetRequest rr;
    rr.request_id = request_id;
    rr.target_mask = mask;
    rr.boot_id = boot_id;
    sendFrame(can::ID_RESET_REQUEST, can::pack(rr), now_ms);
}

void SitaraApp::requestReset(uint32_t now_ms)
{
    sm_.requestReset();
    const MicroView v = router_.microView(now_ms);
    if (v.divergence_fault || v.estop_received) {
        reset_.active = true;
        reset_.request_id = next_reset_id_;
        reset_.result = 0;
        next_reset_id_ = nextRequestId(next_reset_id_);
        reset_start_ms_ = now_ms;
        reset_last_tx_ms_ = now_ms;
        sendResetRequest(reset_.request_id, can::RESET_TARGET_CURRENT | can::RESET_TARGET_SPEED, boot_id_, now_ms);
    }
}

void SitaraApp::serviceReset(uint32_t now_ms)
{
    if (!reset_.active) {
        return;
    }
    const can::MicroStatus& st = router_.lastStatus();
    // A result counts only if request ID and boot ID both match the outstanding request.
    if (router_.microView(now_ms).status_valid && st.last_reset_id == reset_.request_id &&
        st.sitara_boot_id == boot_id_ && st.last_reset_result != can::RESET_NONE) {
        reset_.active = false;
        reset_.result = st.last_reset_result;
        if (reset_.result == can::RESET_APPLIED) {
            router_.clearEstop();
        }
        return;
    }
    if ((now_ms - reset_start_ms_) >= 500U) {
        reset_.active = false;
        reset_.result = 0xFFU; // reset failed
        return;
    }
    if ((now_ms - reset_last_tx_ms_) >= 10U) {
        reset_last_tx_ms_ = now_ms;
        sendResetRequest(reset_.request_id, can::RESET_TARGET_CURRENT | can::RESET_TARGET_SPEED, boot_id_, now_ms);
    }
}

void SitaraApp::onBusOff(uint32_t now_ms)
{
    bus_offs_[bus_off_count_ % bus_offs_.size()] = now_ms;
    ++bus_off_count_;
}

bool SitaraApp::linkDegraded(uint32_t now_ms) const
{
    // More than 3 bus-offs within 10 s: the oldest of the last 4 is < 10 s old.
    if (bus_off_count_ >= bus_offs_.size() && (now_ms - bus_offs_[bus_off_count_ % bus_offs_.size()]) < 10000U) {
        return true;
    }
    // 0x030 and 0x130 arrive every 10 ms, so they can exceed 20 drops/s; the 10 Hz heartbeat cannot
    // (it is supervised by its 300 ms timeout instead).
    return router_.statusChannel().linkDegraded(now_ms) || router_.actualsChannel().linkDegraded(now_ms);
}

void SitaraApp::cycle(uint32_t now_ms)
{
    // 1. CMM: align S4 with the drive feedback (the only place D is applied),
    //    then check reference vs feedback.
    if (have_out_) {
        s4_delay_.push(static_cast<float>(last_out_.current_ref_cA) * 0.01F);

        CurrentMonitorInputs ci{};
        ci.target_current_amps = cmm_target_current_a_;
        ci.control_algorithm_current_amps = s4_delay_.delayed();
        ci.motor_reported_current_amps = static_cast<float>(last_out_.actuals.current_cA) * 0.01F;
        ci.target_handler_fault_acknowledged = target_handler_ack_;
        ci.reset_fault_request = last_sm_.cmm_reset_request;
        ci.time_ms = now_ms;
        cmm_.update(ci);
    }
    const CurrentMonitorOutputs co = cmm_.getOutputs();

    // 2. State machine.
    SmInputs in;
    in.algo_valid = have_out_;
    in.algo = last_out_;
    in.micro = router_.microView(now_ms);
    in.cmm.fault_active = co.current_mismatch_fault_active;
    in.cmm.shutdown_requested = co.shutdown_command == ShutdownCommand::RequestShutdown;
    in.supports_fault_stop = algo_.supportsFaultStop();
    in.link_degraded = linkDegraded(now_ms);
    last_sm_ = sm_.step(now_ms, in);
    cmm_target_current_a_ = static_cast<float>(last_sm_.algo_cmd.current_cA) * 0.01F;

    serviceReset(now_ms);
    algo_.setProcessDataEnabled(!last_sm_.stop_process_data); // P2 (F14)

    // 3. Algorithm runs with the command; its outputs are used next cycle.
    last_out_ = algo_.run(last_sm_.algo_cmd);
    have_out_ = true;
    actuals_time_ms_ = now_ms;

    // 4. Transmit.
    transmitPeriodic(now_ms);
}

void SitaraApp::transmitPeriodic(uint32_t now_ms)
{
    const bool periodic_due = !sent_any_ || (now_ms - last_periodic_ms_) >= PERIODIC_MS;
    const bool heartbeat_due = !sent_any_ || (now_ms - last_heartbeat_ms_) >= HEARTBEAT_MS;

    can::SitaraFaultStatus st;
    st.algo_fault_bits = static_cast<uint8_t>(last_out_.faults.bits & 0x07U);
    st.sm_state = static_cast<uint8_t>(last_sm_.state);
    st.cmm_state = static_cast<uint8_t>(cmm_.getOutputs().fault_state);
    st.sm_fault_bits = last_sm_.fault_bits;
    st.response_code = static_cast<uint8_t>(last_sm_.response);

    const can::Payload now_bytes = can::pack(st);
    const can::Payload sent_bytes = can::pack(last_status_sent_);
    uint8_t diff = 0;
    for (std::size_t i = 0; i < can::PAYLOAD_LEN; ++i) {
        diff = static_cast<uint8_t>(diff | (now_bytes[i] ^ sent_bytes[i]));
    }
    const bool changed = have_last_status_ && diff != 0U;

    if (changed || periodic_due) {
        sendFrame(can::ID_SITARA_FAULT, can::pack(st), now_ms); // 0x020: 10 ms + immediately on change
        last_status_sent_ = st;
        have_last_status_ = true;
    }

    if (periodic_due) {
        const AlgoCommand& c = last_sm_.algo_cmd;
        can::CommandedTarget t;
        t.mode = c.mode;
        t.current_cA = c.current_cA;
        t.speed_rpm = c.speed_rpm;
        sendFrame(can::ID_TARGET, can::pack(t), now_ms);

        // 0x110 from INIT onward; the age is the time since the EtherCAT receipt
        // plus the A7 allowance (§3 rule 3).
        can::DriveActuals da;
        da.current_cA = toCentiAmpsUnsigned(phaseRmsFromQAxis(static_cast<float>(last_out_.actuals.current_cA) * 0.01F));
        da.speed_rpm = last_out_.actuals.speed_rpm;
        da.commutator_state = static_cast<uint8_t>(last_out_.actuals.commutator_state & 0x0FU);
        da.drive_flags = static_cast<uint8_t>(last_out_.actuals.flags & 0x0FU);
        da.age = encodeAge((now_ms - actuals_time_ms_) + A7_DRIVE_LATENCY_MS);
        sendFrame(can::ID_DRIVE_ACTUALS, can::pack(da), now_ms);

        if (last_sm_.state == can::SmState::Fault || last_sm_.state == can::SmState::SafeStop) {
            can::EmergencyStop es;
            es.reason = static_cast<uint8_t>(last_sm_.response);
            es.detail = static_cast<uint8_t>(last_sm_.state);
            sendFrame(can::ID_ESTOP_SITARA, can::pack(es), now_ms);
        }
        last_periodic_ms_ = now_ms;
    }

    if (heartbeat_due) {
        can::Heartbeat hb;
        hb.uptime_ms = now_ms;
        hb.boot_id = boot_id_;
        hb.sw_version = SW_VERSION;
        sendFrame(can::ID_HEARTBEAT_SITARA, can::pack(hb), now_ms);
        last_heartbeat_ms_ = now_ms;
    }
    sent_any_ = true;
}

} // namespace omni::sitara

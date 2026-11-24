#include "MicroApp.hpp"

#include <cmath>

namespace omni::micro {

namespace {

// Wire packing clamps to the protocol limits so 0x130 always decodes on the Sitara.
// A non-finite value packs as 0; the caller flags it through sensor_status.
uint16_t toCentiAmps(float amps)
{
    if (!std::isfinite(amps)) {
        return 0U;
    }
    const float cA = std::fabs(amps) * 100.0F;
    if (cA >= static_cast<float>(can::WIRE_CURRENT_LIMIT_CA)) {
        return static_cast<uint16_t>(can::WIRE_CURRENT_LIMIT_CA);
    }
    return static_cast<uint16_t>(std::lround(cA));
}

int16_t toRpm(float rpm)
{
    if (!std::isfinite(rpm)) {
        return 0;
    }
    if (rpm >= static_cast<float>(can::WIRE_SPEED_LIMIT_RPM)) {
        return static_cast<int16_t>(can::WIRE_SPEED_LIMIT_RPM);
    }
    if (rpm <= -static_cast<float>(can::WIRE_SPEED_LIMIT_RPM)) {
        return static_cast<int16_t>(-can::WIRE_SPEED_LIMIT_RPM);
    }
    return static_cast<int16_t>(std::lround(rpm));
}

// A sample the monitor can use: finite, current non-negative (RMS) and inside A4/A5.
bool sampleInRange(const SensorSample& s)
{
    return std::isfinite(s.current_a) && s.current_a >= 0.0F && s.current_a <= 300.0F && std::isfinite(s.speed_rpm) &&
           std::fabs(s.speed_rpm) <= 30000.0F;
}

} // namespace

MicroApp::MicroApp(ICanTx& tx, uint8_t boot_id)
    : tx_(tx),
      boot_id_(boot_id),
      channels_{can::RxChannel(can::ID_ESTOP_SITARA, can::RxChannel::NO_TIMEOUT, &can::payloadValid<can::EmergencyStop>),
                can::RxChannel(can::ID_SITARA_FAULT, 50, &can::payloadValid<can::SitaraFaultStatus>),
                can::RxChannel(can::ID_TARGET, 50, &can::payloadValid<can::CommandedTarget>),
                can::RxChannel(can::ID_DRIVE_ACTUALS, 50, &can::payloadValid<can::DriveActuals>),
                can::RxChannel(can::ID_HEARTBEAT_SITARA, LINK_LOST_MS, &can::payloadValid<can::Heartbeat>),
                can::RxChannel(can::ID_RESET_REQUEST, can::RxChannel::NO_TIMEOUT, &can::payloadValid<can::ResetRequest>)},
      current_monitor_(CURRENT_PARAMS),
      speed_monitor_(SPEED_PARAMS)
{
}

const can::RxChannel& MicroApp::channel(uint16_t id) const
{
    switch (id) {
    case can::ID_ESTOP_SITARA: return channels_[CH_ESTOP];
    case can::ID_SITARA_FAULT: return channels_[CH_FAULT];
    case can::ID_TARGET: return channels_[CH_TARGET];
    case can::ID_DRIVE_ACTUALS: return channels_[CH_ACTUALS];
    case can::ID_HEARTBEAT_SITARA: return channels_[CH_HEARTBEAT];
    default: return channels_[CH_RESET];
    }
}

void MicroApp::onCanFrame(const can::Frame& frame, uint32_t rx_time_ms)
{
    if (q_count_ >= RX_QUEUE_DEPTH) {
        ++rx_overflows_; // counted, and raises link degraded for DROP_WINDOW_MS (§4.5)
        overflow_seen_ = true;
        last_overflow_ms_ = rx_time_ms;
        return;
    }
    const std::size_t tail = (q_head_ + q_count_) % RX_QUEUE_DEPTH;
    queue_[tail].frame = frame;
    queue_[tail].rx_time_ms = rx_time_ms;
    ++q_count_;
}

void MicroApp::onSensorSample(uint32_t now_ms, float current_a, float speed_rpm, bool ok)
{
    SensorSample s;
    s.time_ms = now_ms;
    s.current_a = current_a;
    s.speed_rpm = speed_rpm;
    s.ok = ok;
    ring_.push(s);
    latest_sample_ = s;
    have_sample_ = true;
    if (ok) {
        sensor_ever_ok_ = true;
        sensor_last_ok_ms_ = now_ms;
    }
}

void MicroApp::processFrame(const QueuedFrame& q, uint32_t now_ms)
{
    can::Payload payload{};
    switch (q.frame.id) {
    case can::ID_DRIVE_ACTUALS:
        if (channels_[CH_ACTUALS].onFrame(q.frame, q.rx_time_ms, payload).accepted) {
            can::DriveActuals a;
            static_cast<void>(can::unpack(payload, a)); // cannot fail: the channel validated it
            actuals_ = a;
            actuals_rx_ms_ = q.rx_time_ms;
            have_actuals_ = true;
        }
        break;
    case can::ID_SITARA_FAULT:
        if (channels_[CH_FAULT].onFrame(q.frame, q.rx_time_ms, payload).accepted) {
            can::SitaraFaultStatus f;
            static_cast<void>(can::unpack(payload, f)); // cannot fail: the channel validated it
            if (f.sm_state == static_cast<uint8_t>(can::SmState::Fault) ||
                f.sm_state == static_cast<uint8_t>(can::SmState::SafeStop)) {
                have_ramp_context_ = true;
                ramp_context_rx_ms_ = q.rx_time_ms;
            }
        }
        break;
    case can::ID_ESTOP_SITARA:
        if (channels_[CH_ESTOP].onFrame(q.frame, q.rx_time_ms, payload).accepted) {
            have_ramp_context_ = true;
            ramp_context_rx_ms_ = q.rx_time_ms;
        }
        break;
    case can::ID_HEARTBEAT_SITARA:
        if (channels_[CH_HEARTBEAT].onFrame(q.frame, q.rx_time_ms, payload).accepted) {
            can::Heartbeat hb;
            static_cast<void>(can::unpack(payload, hb)); // cannot fail: the channel validated it
            static_cast<void>(observeSitaraBoot(hb.boot_id));
        }
        break;
    case can::ID_TARGET:
        static_cast<void>(channels_[CH_TARGET].onFrame(q.frame, q.rx_time_ms, payload));
        break;
    case can::ID_RESET_REQUEST:
        if (channels_[CH_RESET].onFrame(q.frame, q.rx_time_ms, payload).accepted) {
            can::ResetRequest rr;
            static_cast<void>(can::unpack(payload, rr)); // cannot fail: the channel validated it
            if (observeSitaraBoot(rr.boot_id)) {
                handleReset(rr, now_ms);
            }
        }
        break;
    default:
        break; // unknown ID: ignored
    }
}

bool MicroApp::observeSitaraBoot(uint8_t boot_id)
{
    if (!session_known_) {
        session_known_ = true;
        sitara_boot_id_ = boot_id;
        return true;
    }
    if (boot_id == sitara_boot_id_) {
        return true; // the current session: nothing changes
    }
    // Only a newer boot ID (mod-256 window 1..127) starts a session.
    const uint8_t newer = static_cast<uint8_t>(boot_id - sitara_boot_id_);
    if (newer > 127U) { // newer == 0 was handled above (same boot ID)
        ++older_session_drops_;
        return false;
    }
    sitara_boot_id_ = boot_id;
    // A record can only belong to an older session here: a record with this boot ID
    // would need this session to have started already (spec §4.4 rule 7).
    record_valid_ = false;
    for (can::RxChannel& ch : channels_) {
        ch.resync();
    }
    return true;
}

void MicroApp::handleReset(const can::ResetRequest& rr, uint32_t now_ms)
{
    // The record always belongs to the current session (a newer session clears it), and
    // observeSitaraBoot() already dropped older ones, so the boot ID matches by construction.
    if (record_valid_ && record_id_ == rr.request_id) {
        return; // duplicate: the stored result is reported again, nothing is re-evaluated
    }
    ++reset_evaluations_;
    uint8_t result = can::RESET_REJECTED_INVALID;
    const bool bad_mask = rr.target_mask == 0U || (rr.target_mask & 0xFCU) != 0U;
    if (!bad_mask) {
        const bool want_cur = (rr.target_mask & can::RESET_TARGET_CURRENT) != 0U;
        const bool want_spd = (rr.target_mask & can::RESET_TARGET_SPEED) != 0U;
        const auto ok = [now_ms](const DivergenceMonitor& m) {
            return m.state() == MonitorState::Healthy || m.recoveryConditionMet(now_ms);
        };
        if ((!want_cur || ok(current_monitor_)) && (!want_spd || ok(speed_monitor_))) {
            if (want_cur) {
                static_cast<void>(current_monitor_.applyReset(now_ms));
            }
            if (want_spd) {
                static_cast<void>(speed_monitor_.applyReset(now_ms));
            }
            result = can::RESET_APPLIED; // the reset has actually been carried out
        } else {
            result = can::RESET_REJECTED_NOT_HEALTHY; // all or nothing
        }
    }
    record_valid_ = true;
    record_boot_ = rr.boot_id;
    record_id_ = rr.request_id;
    record_result_ = result;
}

uint8_t& MicroApp::txCounter(uint16_t id)
{
    switch (id) {
    case can::ID_ESTOP_MICRO: return tx_counters_[0];
    case can::ID_MICRO_STATUS: return tx_counters_[1];
    case can::ID_MICRO_ACTUALS: return tx_counters_[2];
    default: return tx_counters_[3]; // heartbeat
    }
}

void MicroApp::sendFrame(uint16_t id, const can::Payload& payload, uint32_t now_ms)
{
    uint8_t& counter = txCounter(id);
    tx_.transmit(can::encodeFrame(id, payload, counter), now_ms);
    counter = static_cast<uint8_t>(counter + 1U);
}

void MicroApp::task10ms(uint32_t now_ms)
{
    // 1. Decode queued frames (the RX interrupt only timestamps and queues).
    while (q_count_ > 0U) {
        processFrame(queue_[q_head_], now_ms);
        q_head_ = (q_head_ + 1U) % RX_QUEUE_DEPTH;
        --q_count_;
    }

    link_lost_ = channels_[CH_HEARTBEAT].isStale(now_ms);
    // Link degraded (§4.3 rule 6, §4.5): > 20 drops/s on any ID, or an RX queue overflow
    // in the last second. Valid traffic still flowing does not hide it.
    bool degraded = overflow_seen_ && (now_ms - last_overflow_ms_) < can::RxChannel::DROP_WINDOW_MS;
    for (const can::RxChannel& ch : channels_) {
        degraded = degraded || ch.linkDegraded(now_ms);
    }
    link_degraded_ = degraded;

    // 2. Validity of the comparison (§6.1).
    const bool reported_fresh = have_actuals_ && !channels_[CH_ACTUALS].isStale(now_ms);
    const EffectiveAge age = reported_fresh ? effectiveAge(actuals_.age, now_ms, actuals_rx_ms_) : EffectiveAge{};
    const bool sensor_fresh = sensor_ever_ok_ && (now_ms - sensor_last_ok_ms_) <= SENSOR_FRESH_MS;
    // R1/R2 come from the drive's feedback, which is only valid with drive status OK (§2.1 S5).
    const bool drive_ok = (actuals_.drive_flags & can::DRIVE_FLAGS_STATUS_OK) != 0U;
    const bool reported_valid = reported_fresh && age.valid && drive_ok;

    SensorSample aligned{};
    const bool have_aligned = reported_valid && ring_.lookup(now_ms - age.age_ms, aligned) && aligned.ok;

    const float r_current = static_cast<float>(actuals_.current_cA) * 0.01F;
    const float r_speed = static_cast<float>(actuals_.speed_rpm);
    // R1/R2 were range-checked when decoded (A4/A5); only the micro's own sample needs it here.
    const bool in_range = have_aligned && sampleInRange(aligned);
    const bool valid = have_aligned && sensor_fresh && in_range;

    const bool ramp_context = have_ramp_context_ && (now_ms - ramp_context_rx_ms_) <= FAULT_RAMP_CONTEXT_MS;

    DivergenceSample cs;
    cs.valid = valid;
    cs.reported = r_current;
    cs.measured = aligned.current_a;
    cs.fault_ramp_context = ramp_context;
    current_monitor_.update(cs, now_ms);

    DivergenceSample ss;
    ss.valid = valid;
    ss.reported = r_speed;
    ss.measured = aligned.speed_rpm;
    ss.fault_ramp_context = false; // speed parameters do not change (§6.1)
    speed_monitor_.update(ss, now_ms);

    // 3. Readiness and lamp (§6.5, §6.3).
    const bool both_compared = current_monitor_.hasValidComparison() && speed_monitor_.hasValidComparison();
    if (both_compared) {
        first_comparison_done_ = true;
    }
    ready_ = sensor_fresh && !link_degraded_ && both_compared && current_monitor_.state() == MonitorState::Healthy &&
             speed_monitor_.state() == MonitorState::Healthy;
    const bool any_fault = current_monitor_.inFault() || speed_monitor_.inFault();
    lamp_on_ = any_fault || link_lost_ || link_degraded_ || !first_comparison_done_;

    // 4. Transmit 0x030, 0x130, and 0x011 while any monitor is in Fault.
    can::MicroStatus st;
    st.flags = static_cast<uint8_t>(
        (lamp_on_ ? can::MS_LAMP_ON : 0U) | (current_monitor_.inFault() ? can::MS_CURRENT_FAULT : 0U) |
        (speed_monitor_.inFault() ? can::MS_SPEED_FAULT : 0U) |
        (reported_valid ? 0U : can::MS_REPORTED_INVALID) | (sensor_fresh ? 0U : can::MS_SENSOR_INVALID) |
        ((link_lost_ || link_degraded_) ? can::MS_LINK_LOST : 0U) | (ready_ ? can::MS_MONITOR_READY : 0U));
    st.current_state = static_cast<uint8_t>(current_monitor_.state());
    st.speed_state = static_cast<uint8_t>(speed_monitor_.state());
    if (record_valid_) {
        st.last_reset_id = record_id_;
        st.last_reset_result = record_result_;
        st.sitara_boot_id = record_boot_;
    }
    sendFrame(can::ID_MICRO_STATUS, can::pack(st), now_ms);

    can::MicroActuals ma;
    if (have_sample_) {
        ma.current_cA = toCentiAmps(latest_sample_.current_a);
        ma.speed_rpm = toRpm(latest_sample_.speed_rpm);
        ma.sensor_status = (latest_sample_.ok && sampleInRange(latest_sample_)) ? 0U : 1U;
        ma.age = encodeAge(now_ms - latest_sample_.time_ms);
    } else {
        ma.sensor_status = 1U;
        ma.age = AGE_UNKNOWN;
    }
    sendFrame(can::ID_MICRO_ACTUALS, can::pack(ma), now_ms);

    if (any_fault) {
        can::EmergencyStop es;
        const FaultReason reason = current_monitor_.inFault() ? current_monitor_.reason() : speed_monitor_.reason();
        es.reason = static_cast<uint8_t>(reason);
        es.detail = st.flags;
        sendFrame(can::ID_ESTOP_MICRO, can::pack(es), now_ms);
    }
}

void MicroApp::task100ms(uint32_t now_ms)
{
    can::Heartbeat hb;
    hb.uptime_ms = now_ms;
    hb.boot_id = boot_id_;
    hb.sw_version = SW_VERSION;
    sendFrame(can::ID_HEARTBEAT_MICRO, can::pack(hb), now_ms);
}

} // namespace omni::micro

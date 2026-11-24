#include "CommsRouter.hpp"

namespace omni::sitara {

CommsRouter::CommsRouter()
    : channels_{can::RxChannel(can::ID_ESTOP_MICRO, can::RxChannel::NO_TIMEOUT, &can::payloadValid<can::EmergencyStop>),
                can::RxChannel(can::ID_MICRO_STATUS, 50, &can::payloadValid<can::MicroStatus>),
                can::RxChannel(can::ID_MICRO_ACTUALS, 50, &can::payloadValid<can::MicroActuals>),
                can::RxChannel(can::ID_HEARTBEAT_MICRO, 300, &can::payloadValid<can::Heartbeat>)}
{
}

void CommsRouter::onCanFrame(const can::Frame& frame, uint32_t now_ms)
{
    can::Payload payload{};
    switch (frame.id) {
    case can::ID_ESTOP_MICRO:
        if (channels_[CH_ESTOP].onFrame(frame, now_ms, payload).accepted) {
            estop_received_ = true;
        }
        break;
    case can::ID_MICRO_STATUS:
        if (channels_[CH_STATUS].onFrame(frame, now_ms, payload).accepted) {
            static_cast<void>(can::unpack(payload, status_));
        }
        break;
    case can::ID_MICRO_ACTUALS:
        if (channels_[CH_ACTUALS].onFrame(frame, now_ms, payload).accepted) {
            static_cast<void>(can::unpack(payload, micro_actuals_));
        }
        break;
    case can::ID_HEARTBEAT_MICRO:
        if (channels_[CH_HEARTBEAT].onFrame(frame, now_ms, payload).accepted) {
            can::Heartbeat hb;
            static_cast<void>(can::unpack(payload, hb)); // cannot fail: the channel validated it
            if (have_micro_boot_ && hb.boot_id != micro_boot_id_) {
                // Micro restarted: its counters restart too.
                channels_[CH_ESTOP].resync();
                channels_[CH_STATUS].resync();
                channels_[CH_ACTUALS].resync();
            }
            have_micro_boot_ = true;
            micro_boot_id_ = hb.boot_id;
        }
        break;
    default:
        break;
    }
}

MicroView CommsRouter::microView(uint32_t now_ms) const
{
    MicroView v;
    v.status_valid = !channels_[CH_STATUS].isStale(now_ms);
    v.heartbeat_valid = !channels_[CH_HEARTBEAT].isStale(now_ms);
    v.ready = v.status_valid && (status_.flags & can::MS_MONITOR_READY) != 0U;
    v.divergence_fault =
        v.status_valid && (status_.flags & (can::MS_CURRENT_FAULT | can::MS_SPEED_FAULT)) != 0U;
    v.estop_received = estop_received_;
    return v;
}

} // namespace omni::sitara

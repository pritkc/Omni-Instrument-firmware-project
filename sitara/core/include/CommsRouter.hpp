#pragma once

// Receive side of the Sitara CAN task: runs the receiver rules (§4.3) for every
// micro -> Sitara ID and turns accepted frames into the state machine's
// MicroView.

#include "StateMachine.hpp"
#include "protocol.hpp"
#include "rx_channel.hpp"

#include <array>
#include <cstdint>

namespace omni::sitara {

class CommsRouter {
public:
    CommsRouter();

    void onCanFrame(const can::Frame& frame, uint32_t now_ms);
    MicroView microView(uint32_t now_ms) const;
    void clearEstop() { estop_received_ = false; }

    const can::RxChannel& statusChannel() const { return channels_[CH_STATUS]; }
    const can::RxChannel& heartbeatChannel() const { return channels_[CH_HEARTBEAT]; }
    const can::RxChannel& actualsChannel() const { return channels_[CH_ACTUALS]; }
    const can::MicroStatus& lastStatus() const { return status_; }

private:
    enum ChannelIndex : std::size_t { CH_ESTOP, CH_STATUS, CH_ACTUALS, CH_HEARTBEAT, CH_COUNT };

    std::array<can::RxChannel, CH_COUNT> channels_;
    can::MicroStatus status_{};
    can::MicroActuals micro_actuals_{};
    bool estop_received_ = false;
    bool have_micro_boot_ = false;
    uint8_t micro_boot_id_ = 0;
};

} // namespace omni::sitara

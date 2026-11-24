// CommsRouter: receive side of the Sitara CAN task (REQ-CAN-004/005/006/012).

#include "CommsRouter.hpp"

#include <gtest/gtest.h>

namespace {

using namespace omni;
using namespace omni::can;
using sitara::CommsRouter;

Frame statusFrame(uint8_t flags, uint8_t counter)
{
    MicroStatus s;
    s.flags = flags;
    return encodeFrame(ID_MICRO_STATUS, pack(s), counter);
}

Frame hbFrame(uint8_t boot, uint8_t counter)
{
    return encodeFrame(ID_HEARTBEAT_MICRO, pack(Heartbeat{1, boot, 1}), counter);
}

TEST(CommsRouter, REQ_CAN_004_EmergencyStopOnlyCountsWhenTheFrameIsAccepted)
{
    CommsRouter r;
    Frame bad = encodeFrame(ID_ESTOP_MICRO, pack(EmergencyStop{1, 0}), 0);
    bad.data[7] = static_cast<uint8_t>(bad.data[7] ^ 1U);
    r.onCanFrame(bad, 0);
    EXPECT_FALSE(r.microView(0).estop_received);
    r.onCanFrame(encodeFrame(ID_ESTOP_MICRO, pack(EmergencyStop{1, 0}), 1), 1);
    EXPECT_TRUE(r.microView(1).estop_received);
    r.clearEstop();
    EXPECT_FALSE(r.microView(2).estop_received);
}

TEST(CommsRouter, REQ_CAN_004_CorruptStatusActualsAndHeartbeatAreDropped)
{
    CommsRouter r;
    Frame s = statusFrame(MS_MONITOR_READY, 0);
    s.data[7] = static_cast<uint8_t>(s.data[7] ^ 1U);
    r.onCanFrame(s, 0);
    Frame a = encodeFrame(ID_MICRO_ACTUALS, pack(MicroActuals{}), 0);
    a.data[7] = static_cast<uint8_t>(a.data[7] ^ 1U);
    r.onCanFrame(a, 0);
    Frame h = hbFrame(1, 0);
    h.data[7] = static_cast<uint8_t>(h.data[7] ^ 1U);
    r.onCanFrame(h, 0);
    const sitara::MicroView v = r.microView(1);
    EXPECT_FALSE(v.status_valid);
    EXPECT_FALSE(v.heartbeat_valid);
    EXPECT_FALSE(v.ready);
}

TEST(CommsRouter, REQ_CAN_004_AcceptedFramesFeedTheMicroView)
{
    CommsRouter r;
    r.onCanFrame(statusFrame(MS_MONITOR_READY | MS_CURRENT_FAULT, 0), 0);
    r.onCanFrame(hbFrame(1, 0), 0);
    MicroActuals ma;
    ma.current_cA = 123;
    r.onCanFrame(encodeFrame(ID_MICRO_ACTUALS, pack(ma), 0), 0);
    r.onCanFrame(encodeFrame(0x7FF, Payload{}, 0), 0); // unknown ID: ignored
    const sitara::MicroView v = r.microView(10);
    EXPECT_TRUE(v.status_valid);
    EXPECT_TRUE(v.heartbeat_valid);
    EXPECT_TRUE(v.ready);
    EXPECT_TRUE(v.divergence_fault);
    EXPECT_EQ(r.actualsChannel().acceptedCount(), 1U);
}

TEST(CommsRouter, REQ_CAN_006_AMicroRestartResynchronisesItsCounters)
{
    CommsRouter r;
    r.onCanFrame(hbFrame(1, 0), 0);
    for (uint8_t c = 100; c < 105; ++c) {
        r.onCanFrame(statusFrame(MS_MONITOR_READY, c), c);
    }
    EXPECT_EQ(r.statusChannel().acceptedCount(), 5U);

    r.onCanFrame(hbFrame(2, 1), 200); // new boot ID: the micro restarted, counters restart
    r.onCanFrame(statusFrame(MS_MONITOR_READY, 0), 201);
    EXPECT_EQ(r.statusChannel().acceptedCount(), 6U) << "counter 0 after counter 104 is accepted only because of the resync";
    r.onCanFrame(hbFrame(2, 2), 300); // same boot again: nothing to resync
    EXPECT_EQ(r.heartbeatChannel().acceptedCount(), 3U);
}

} // namespace

// REQ-CAN-001 (one sender per ID), REQ-CAN-008 (emergency path, bounded routine queue).

#include "SilRig.hpp"
#include "tx_queue.hpp"

#include <gtest/gtest.h>

#include <set>

namespace {

using namespace omni;
using namespace omni::can;

Frame frameWithId(uint16_t id, uint8_t counter) { return encodeFrame(id, Payload{}, counter); }

TEST(TxQueue, REQ_CAN_008_RoutineQueueIsBoundedAndDropsTheOldest)
{
    TxQueue q;
    for (uint8_t i = 0; i < 4; ++i) {
        EXPECT_FALSE(q.pushRoutine(frameWithId(ID_TARGET, i)));
    }
    EXPECT_EQ(q.routineSize(), 4U);
    EXPECT_TRUE(q.pushRoutine(frameWithId(ID_TARGET, 4))); // full: the oldest (0) is dropped
    EXPECT_TRUE(q.pushRoutine(frameWithId(ID_TARGET, 5)));
    EXPECT_EQ(q.routineSize(), 4U) << "the queue cannot grow";
    EXPECT_EQ(q.routineDropped(), 2U);

    Frame f;
    for (uint8_t expected = 2; expected <= 5; ++expected) {
        ASSERT_TRUE(q.pop(f));
        EXPECT_EQ(f.data[6], expected) << "latest values survive, oldest first";
    }
    EXPECT_FALSE(q.pop(f));
}

TEST(TxQueue, REQ_CAN_008_EmergencyFramesAreNeverStuckBehindRoutineFrames)
{
    TxQueue q;
    for (uint8_t i = 0; i < 4; ++i) {
        q.pushRoutine(frameWithId(ID_TARGET, i));
    }
    EXPECT_TRUE(q.pushEmergency(frameWithId(ID_ESTOP_SITARA, 9)));
    Frame f;
    ASSERT_TRUE(q.pop(f));
    EXPECT_EQ(f.id, ID_ESTOP_SITARA);
    ASSERT_TRUE(q.pop(f));
    EXPECT_EQ(f.id, ID_TARGET);
}

TEST(TxQueue, REQ_CAN_008_EmergencyPathOverflowIsCounted)
{
    TxQueue q;
    for (uint8_t i = 0; i < 4; ++i) {
        EXPECT_TRUE(q.pushEmergency(frameWithId(ID_ESTOP_SITARA, i)));
    }
    EXPECT_FALSE(q.pushEmergency(frameWithId(ID_ESTOP_SITARA, 4)));
    EXPECT_EQ(q.emergencyDropped(), 1U);
}

TEST(Senders, REQ_CAN_001_EveryIdHasExactlyOneSender)
{
    sil::SilRig rig;
    ASSERT_TRUE(rig.toRunningTorque(30.0F));
    rig.algo.injectFaultBits(sitara::ALGO_FAULT_HEARTBEAT); // also exercises 0x010 / 0x020 on change
    rig.run(300);

    const std::set<uint16_t> sitara_sent = rig.bus.sentIds(sim::Node::Sitara);
    const std::set<uint16_t> micro_sent = rig.bus.sentIds(sim::Node::Micro);
    const std::set<uint16_t> sitara_expected{ID_ESTOP_SITARA, ID_SITARA_FAULT, ID_TARGET, ID_DRIVE_ACTUALS,
                                             ID_HEARTBEAT_SITARA};
    const std::set<uint16_t> micro_expected{ID_MICRO_STATUS, ID_MICRO_ACTUALS, ID_HEARTBEAT_MICRO};
    EXPECT_EQ(sitara_sent, sitara_expected);
    EXPECT_EQ(micro_sent, micro_expected);
    for (const uint16_t id : sitara_sent) {
        EXPECT_EQ(micro_sent.count(id), 0U) << "ID 0x" << std::hex << id << " sent by both nodes";
    }
}

TEST(TxQueue, REQ_CAN_008_SizesTrackBothPaths)
{
    TxQueue q;
    q.pushRoutine(frameWithId(ID_TARGET, 0));
    q.pushEmergency(frameWithId(ID_ESTOP_SITARA, 0));
    q.pushEmergency(frameWithId(ID_ESTOP_SITARA, 1));
    EXPECT_EQ(q.routineSize(), 1U);
    EXPECT_EQ(q.emergencySize(), 2U);
}

} // namespace

// REQ-CAN-003/004/005/006 receiver rules (spec §4.3).

#include "protocol.hpp"
#include "rx_channel.hpp"

#include <gtest/gtest.h>

namespace {

using namespace omni::can;

constexpr uint16_t ID = ID_HEARTBEAT_SITARA;

Frame hb(uint8_t counter, uint16_t id = ID)
{
    return encodeFrame(id, pack(Heartbeat{1, 1, 1}), counter);
}

class RxChannelTest : public ::testing::Test {
protected:
    RxChannel ch{ID, 300, &payloadValid<Heartbeat>};
    Payload out{};

    bool feed(uint8_t counter, uint32_t now) { return ch.onFrame(hb(counter), now, out).accepted; }
};

TEST_F(RxChannelTest, REQ_CAN_004_FirstFrameIsAcceptedAndSynchronises)
{
    EXPECT_TRUE(ch.isStale(0));
    EXPECT_TRUE(feed(200, 0));
    EXPECT_FALSE(ch.isStale(0));
    EXPECT_TRUE(feed(201, 10));
    EXPECT_EQ(ch.acceptedCount(), 2U);
    EXPECT_EQ(ch.lostCount(), 0U);
}

TEST_F(RxChannelTest, REQ_CAN_004_WrongDlcAndBadCrcAreDroppedAndCountedByReason)
{
    Frame f = hb(0);
    f.dlc = 6;
    RxResult r = ch.onFrame(f, 0, out);
    EXPECT_FALSE(r.accepted);
    EXPECT_EQ(r.reason, DropReason::BadDlc);

    f = hb(0);
    f.data[7] = static_cast<uint8_t>(f.data[7] ^ 0xFFU);
    r = ch.onFrame(f, 1, out);
    EXPECT_FALSE(r.accepted);
    EXPECT_EQ(r.reason, DropReason::BadCrc);

    EXPECT_EQ(ch.dropCount(DropReason::BadDlc), 1U);
    EXPECT_EQ(ch.dropCount(DropReason::BadCrc), 1U);
    EXPECT_EQ(ch.acceptedCount(), 0U);
}

TEST_F(RxChannelTest, REQ_CAN_003_FrameUnderTheWrongIdFailsTheCrc)
{
    // Built for ID 0x201 but arriving on the 0x200 channel.
    const RxResult r = ch.onFrame(hb(0, ID_HEARTBEAT_MICRO), 0, out);
    EXPECT_FALSE(r.accepted);
    EXPECT_EQ(r.reason, DropReason::BadCrc);
}

TEST_F(RxChannelTest, REQ_CAN_004_DuplicateIsDropped)
{
    ASSERT_TRUE(feed(10, 0));
    const RxResult r = ch.onFrame(hb(10), 5, out);
    EXPECT_FALSE(r.accepted);
    EXPECT_EQ(r.reason, DropReason::Duplicate);
}

TEST_F(RxChannelTest, REQ_CAN_004_ForwardGapUpToTenIsAcceptedAndLostFramesCounted)
{
    ASSERT_TRUE(feed(10, 0));
    EXPECT_TRUE(feed(14, 10)); // delta 4 -> 3 lost
    EXPECT_EQ(ch.lostCount(), 3U);
    EXPECT_TRUE(feed(24, 20)); // delta 10 -> 9 lost
    EXPECT_EQ(ch.lostCount(), 12U);
}

TEST_F(RxChannelTest, REQ_CAN_004_CounterWrapsFrom255To0)
{
    ASSERT_TRUE(feed(254, 0));
    EXPECT_TRUE(feed(255, 1));
    EXPECT_TRUE(feed(0, 2));
    EXPECT_EQ(ch.lostCount(), 0U);
}

TEST_F(RxChannelTest, REQ_CAN_004_OldOrOutOfOrderFramesAreDropped)
{
    ASSERT_TRUE(feed(100, 0));
    const RxResult r = ch.onFrame(hb(50), 5, out); // delta 206
    EXPECT_FALSE(r.accepted);
    EXPECT_EQ(r.reason, DropReason::OutOfOrder);
    EXPECT_FALSE(feed(11, 6)); // delta 167 and not consistent with 50
    EXPECT_TRUE(feed(101, 7)); // the stream is still healthy
}

TEST_F(RxChannelTest, REQ_CAN_006_ThreeConsistentOldFramesResynchronise)
{
    ASSERT_TRUE(feed(200, 0));
    // Peer restarted without an RX timeout: counters restart at 0.
    EXPECT_FALSE(feed(0, 10));
    EXPECT_FALSE(feed(1, 20));
    EXPECT_FALSE(feed(2, 30)); // third consistent frame -> re-synchronised
    EXPECT_TRUE(feed(3, 40));
    EXPECT_TRUE(feed(4, 50));
}

TEST_F(RxChannelTest, REQ_CAN_006_InconsistentOldFramesDoNotResynchronise)
{
    ASSERT_TRUE(feed(200, 0));
    EXPECT_FALSE(feed(0, 10));
    EXPECT_FALSE(feed(1, 20));
    EXPECT_FALSE(feed(50, 30)); // breaks the run
    EXPECT_FALSE(feed(51, 40));
    EXPECT_FALSE(feed(3, 50));
    EXPECT_TRUE(feed(201, 60)); // old stream continues
}

TEST_F(RxChannelTest, REQ_CAN_006_CounterResynchronisesAfterAnRxTimeout)
{
    ASSERT_TRUE(feed(200, 0));
    // 301 ms of silence (> 300 ms timeout): the counter is not trusted any more.
    EXPECT_TRUE(ch.isStale(301));
    EXPECT_TRUE(feed(5, 301));
    EXPECT_FALSE(ch.isStale(302));
    EXPECT_TRUE(feed(6, 311));
}

TEST_F(RxChannelTest, REQ_CAN_006_ExplicitResyncAcceptsTheNextFrame)
{
    ASSERT_TRUE(feed(200, 0));
    ch.resync();
    EXPECT_TRUE(feed(3, 10));
}

TEST_F(RxChannelTest, REQ_CAN_005_OnlyAcceptedFramesRefreshTheTimeout)
{
    ASSERT_TRUE(feed(0, 0));
    // Rejected frames of every kind do not keep the stream alive.
    Frame bad = hb(1);
    bad.data[7] = static_cast<uint8_t>(bad.data[7] ^ 1U);
    for (uint32_t t = 100; t <= 300; t += 100) {
        EXPECT_FALSE(ch.onFrame(bad, t, out).accepted);
        EXPECT_FALSE(ch.onFrame(hb(0), t, out).accepted); // duplicate
    }
    EXPECT_FALSE(ch.isStale(300)); // exactly at the timeout
    EXPECT_TRUE(ch.isStale(301));
    EXPECT_EQ(ch.lastAcceptedMs(), 0U);
}

TEST(RxChannelValidation, REQ_CAN_004_InvalidPayloadIsDroppedAndDoesNotRefreshTheTimeout)
{
    RxChannel ch(ID_SITARA_FAULT, 50, &payloadValid<SitaraFaultStatus>);
    Payload out{};
    ASSERT_TRUE(ch.onFrame(encodeFrame(ID_SITARA_FAULT, pack(SitaraFaultStatus{}), 0), 0, out).accepted);

    Payload bad = pack(SitaraFaultStatus{});
    bad[1] = 9; // SM state out of range
    const RxResult r = ch.onFrame(encodeFrame(ID_SITARA_FAULT, bad, 1), 40, out);
    EXPECT_FALSE(r.accepted);
    EXPECT_EQ(r.reason, DropReason::InvalidPayload);
    EXPECT_TRUE(ch.isStale(51)) << "a valid-CRC frame that fails validation must not refresh the timeout";
}

TEST(RxChannelLink, REQ_CAN_004_MoreThanTwentyDropsPerSecondIsLinkDegraded)
{
    RxChannel ch(ID, RxChannel::NO_TIMEOUT, &payloadValid<Heartbeat>);
    Payload out{};
    Frame bad = hb(0);
    bad.data[7] = static_cast<uint8_t>(bad.data[7] ^ 1U);

    for (uint32_t i = 0; i < 20; ++i) {
        ch.onFrame(bad, 100U + i, out);
    }
    EXPECT_FALSE(ch.linkDegraded(120)) << "20 drops is at the limit, not over it";
    ch.onFrame(bad, 121, out);
    EXPECT_TRUE(ch.linkDegraded(121));
    // A quiet second clears it.
    EXPECT_FALSE(ch.linkDegraded(1300));
}

TEST(RxChannelValidation, REQ_CAN_005_ChannelWithoutTimeoutIsNeverStaleOnceAccepted)
{
    RxChannel ch(ID_RESET_REQUEST, RxChannel::NO_TIMEOUT, &payloadValid<ResetRequest>);
    Payload out{};
    EXPECT_TRUE(ch.isStale(0)) << "nothing accepted yet";
    ASSERT_TRUE(ch.onFrame(encodeFrame(ID_RESET_REQUEST, pack(ResetRequest{1, 3, 1}), 0), 0, out).accepted);
    EXPECT_FALSE(ch.isStale(100000));
}

TEST(RxChannelValidation, REQ_CAN_004_AChannelWithoutAValidatorAcceptsAnyWellFormedFrame)
{
    RxChannel ch(ID_TARGET, 50, nullptr);
    Payload out{};
    Payload junk{};
    junk[0] = 9; // not a valid mode, but nobody checks it on this channel
    EXPECT_TRUE(ch.onFrame(encodeFrame(ID_TARGET, junk, 0), 0, out).accepted);
}

} // namespace

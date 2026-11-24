// REQ-CAN-002, REQ-CAN-003, REQ-CAN-009 (transport vs parameter validation),
// REQ-API-001. Observable outcomes: exact wire bytes, round trips, rejections.

#include "api_types.hpp"
#include "crc8.hpp"
#include "protocol.hpp"

#include <gtest/gtest.h>

namespace {

using namespace omni;
using namespace omni::can;

TEST(Crc8, KnownCheckValueForJ1850)
{
    const uint8_t data[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    EXPECT_EQ(crc8J1850(data, sizeof(data)), 0x4BU);
}

TEST(Protocol, REQ_CAN_002_FieldsAreLittleEndianOnTheWire)
{
    CommandedTarget t;
    t.mode = static_cast<uint8_t>(OpMode::Torque);
    t.current_cA = 0x1234;
    t.speed_rpm = -2; // 0xFFFE
    const Payload p = pack(t);
    EXPECT_EQ(p[0], 1U);
    EXPECT_EQ(p[2], 0x34U);
    EXPECT_EQ(p[3], 0x12U);
    EXPECT_EQ(p[4], 0xFEU);
    EXPECT_EQ(p[5], 0xFFU);

    Heartbeat hb;
    hb.uptime_ms = 0x01020304U;
    hb.boot_id = 7;
    hb.sw_version = 9;
    const Payload h = pack(hb);
    EXPECT_EQ(h[0], 0x04U);
    EXPECT_EQ(h[1], 0x03U);
    EXPECT_EQ(h[2], 0x02U);
    EXPECT_EQ(h[3], 0x01U);
    EXPECT_EQ(h[4], 7U);
    EXPECT_EQ(h[5], 9U);

    SitaraFaultStatus f;
    f.sm_fault_bits = 0xA5C3;
    const Payload fp = pack(f);
    EXPECT_EQ(fp[3], 0xC3U);
    EXPECT_EQ(fp[4], 0xA5U);
}

TEST(Protocol, DriveActualsPacksCommutatorAndFlagsNibbles)
{
    DriveActuals a;
    a.current_cA = 1234;
    a.speed_rpm = -1500;
    a.commutator_state = 0x5;
    a.drive_flags = 0xA;
    a.age = 3;
    const Payload p = pack(a);
    EXPECT_EQ(p[4], 0xA5U);

    DriveActuals back;
    ASSERT_TRUE(unpack(p, back));
    EXPECT_EQ(back.current_cA, 1234U);
    EXPECT_EQ(back.speed_rpm, -1500);
    EXPECT_EQ(back.commutator_state, 0x5U);
    EXPECT_EQ(back.drive_flags, 0xAU);
    EXPECT_EQ(back.age, 3U);
}

TEST(Protocol, EveryMessageRoundTrips)
{
    {
        EmergencyStop m{3, 4};
        EmergencyStop b;
        ASSERT_TRUE(unpack(pack(m), b));
        EXPECT_EQ(b.reason, 3U);
        EXPECT_EQ(b.detail, 4U);
    }
    {
        SitaraFaultStatus m;
        m.algo_fault_bits = 5;
        m.sm_state = 4;
        m.cmm_state = 2;
        m.sm_fault_bits = 0x1234;
        m.response_code = 2;
        SitaraFaultStatus b;
        ASSERT_TRUE(unpack(pack(m), b));
        EXPECT_EQ(b.algo_fault_bits, 5U);
        EXPECT_EQ(b.sm_state, 4U);
        EXPECT_EQ(b.cmm_state, 2U);
        EXPECT_EQ(b.sm_fault_bits, 0x1234U);
        EXPECT_EQ(b.response_code, 2U);
    }
    {
        MicroStatus m;
        m.flags = MS_LAMP_ON | MS_MONITOR_READY;
        m.current_state = 1;
        m.speed_state = 2;
        m.last_reset_id = 9;
        m.last_reset_result = 1;
        m.sitara_boot_id = 77;
        MicroStatus b;
        ASSERT_TRUE(unpack(pack(m), b));
        EXPECT_EQ(b.flags, m.flags);
        EXPECT_EQ(b.sitara_boot_id, 77U);
    }
    {
        MicroActuals m;
        m.current_cA = 20000;
        m.speed_rpm = 30000;
        m.sensor_status = 0;
        m.age = 1;
        MicroActuals b;
        ASSERT_TRUE(unpack(pack(m), b));
        EXPECT_EQ(b.current_cA, 20000U);
        EXPECT_EQ(b.speed_rpm, 30000);
    }
    {
        ResetRequest m{200, 0x03, 17};
        ResetRequest b;
        ASSERT_TRUE(unpack(pack(m), b));
        EXPECT_EQ(b.request_id, 200U);
        EXPECT_EQ(b.target_mask, 3U);
        EXPECT_EQ(b.boot_id, 17U);
    }
}

TEST(Protocol, REQ_CAN_003_CrcCoversIdPayloadAndCounter)
{
    const Payload p = pack(Heartbeat{1000, 1, 1});
    const Frame f = encodeFrame(ID_HEARTBEAT_SITARA, p, 5);
    EXPECT_EQ(f.dlc, 8U);
    EXPECT_EQ(f.data[6], 5U);

    Payload out{};
    uint8_t counter = 0;
    EXPECT_EQ(verifyFrame(f, ID_HEARTBEAT_SITARA, out, counter), FrameCheck::Ok);
    EXPECT_EQ(counter, 5U);
    EXPECT_EQ(out, p);

    // Same bytes presented under a different ID fail the CRC.
    EXPECT_EQ(verifyFrame(f, ID_HEARTBEAT_MICRO, out, counter), FrameCheck::BadCrc);

    // One flipped payload bit, and a changed counter, also fail.
    Frame flipped = f;
    flipped.data[2] = static_cast<uint8_t>(flipped.data[2] ^ 0x01U);
    EXPECT_EQ(verifyFrame(flipped, ID_HEARTBEAT_SITARA, out, counter), FrameCheck::BadCrc);
    Frame recounted = f;
    recounted.data[6] = 6;
    EXPECT_EQ(verifyFrame(recounted, ID_HEARTBEAT_SITARA, out, counter), FrameCheck::BadCrc);

    // Any DLC other than 8 is rejected before the CRC is looked at.
    Frame shortf = f;
    shortf.dlc = 7;
    EXPECT_EQ(verifyFrame(shortf, ID_HEARTBEAT_SITARA, out, counter), FrameCheck::BadDlc);
}

TEST(Protocol, TransportValidationRejectsMalformedPayloads)
{
    // Enum out of range.
    Payload p = pack(CommandedTarget{});
    p[0] = 3;
    CommandedTarget t;
    EXPECT_FALSE(unpack(p, t));

    // Range limits (A4/A5).
    CommandedTarget big;
    big.current_cA = 30001;
    EXPECT_FALSE(unpack(pack(big), t));
    big.current_cA = 30000;
    EXPECT_TRUE(unpack(pack(big), t));
    big.speed_rpm = -30001;
    EXPECT_FALSE(unpack(pack(big), t));

    DriveActuals da;
    da.current_cA = 30001;
    DriveActuals dback;
    EXPECT_FALSE(unpack(pack(da), dback));

    // Reserved bytes/bits must be zero.
    Payload e = pack(EmergencyStop{});
    e[4] = 1;
    EmergencyStop es;
    EXPECT_FALSE(unpack(e, es));
    Payload ms = pack(MicroStatus{});
    ms[0] = MS_RESERVED_MASK;
    MicroStatus mb;
    EXPECT_FALSE(unpack(ms, mb));
    Payload fs = pack(SitaraFaultStatus{});
    fs[0] = 0x08; // undefined algorithm fault bit
    SitaraFaultStatus fb;
    EXPECT_FALSE(unpack(fs, fb));
}

TEST(Protocol, REQ_CAN_009_ResetRequestTransportVersusParameterValidation)
{
    ResetRequest out;

    // Transport-invalid: request ID 0, or reserved bytes 3-5 non-zero -> dropped.
    EXPECT_FALSE(unpack(pack(ResetRequest{0, 0x01, 1}), out));
    Payload reserved = pack(ResetRequest{5, 0x01, 1});
    reserved[4] = 1;
    EXPECT_FALSE(unpack(reserved, out));

    // Well-formed but bad parameters (mask 0, or mask bits 2-7 set) pass through
    // unchanged so the micro can answer REJECTED_INVALID.
    ASSERT_TRUE(unpack(pack(ResetRequest{5, 0x00, 1}), out));
    EXPECT_EQ(out.target_mask, 0U);
    ASSERT_TRUE(unpack(pack(ResetRequest{5, 0xFC, 1}), out));
    EXPECT_EQ(out.target_mask, 0xFCU);
}

TEST(Protocol, REQ_API_001_InternalStructsAreAtMostSixBytes)
{
    EXPECT_LE(sizeof(sitara::TargetCommand), 6U);
    EXPECT_LE(sizeof(sitara::AlgoCommand), 6U);
    EXPECT_LE(sizeof(sitara::AlgoActuals), 6U);
    EXPECT_LE(sizeof(sitara::AlgoFaults), 6U);
}

TEST(Protocol, REQ_CAN_004_MicroActualsOutOfRangeIsRejected)
{
    MicroActuals m;
    m.current_cA = 30001;
    MicroActuals back;
    EXPECT_FALSE(unpack(pack(m), back));
    m.current_cA = 100;
    m.speed_rpm = 30001;
    EXPECT_FALSE(unpack(pack(m), back));
}

TEST(Protocol, REQ_CAN_004_EachValidatorOperandCanRejectOnItsOwn)
{
    Payload p{};
    SitaraFaultStatus f;
    p = pack(SitaraFaultStatus{}); p[1] = 6; EXPECT_FALSE(unpack(p, f));  // SM state
    p = pack(SitaraFaultStatus{}); p[2] = 5; EXPECT_FALSE(unpack(p, f));  // CMM state
    p = pack(SitaraFaultStatus{}); p[5] = 4; EXPECT_FALSE(unpack(p, f));  // response code
    p = pack(SitaraFaultStatus{}); p[1] = 5; p[2] = 4; p[5] = 3; EXPECT_TRUE(unpack(p, f)); // the limits themselves

    MicroStatus m;
    p = pack(MicroStatus{}); p[1] = 3; EXPECT_FALSE(unpack(p, m));        // current monitor state
    p = pack(MicroStatus{}); p[2] = 3; EXPECT_FALSE(unpack(p, m));        // speed monitor state
    p = pack(MicroStatus{}); p[1] = 2; p[2] = 2; EXPECT_TRUE(unpack(p, m));

    CommandedTarget t;
    p = pack(CommandedTarget{}); p[1] = 1; EXPECT_FALSE(unpack(p, t));    // flags must be 0
    CommandedTarget neg;
    neg.current_cA = -30001;
    EXPECT_FALSE(unpack(pack(neg), t));
    neg.current_cA = -30000;
    EXPECT_TRUE(unpack(pack(neg), t));

    DriveActuals d;
    DriveActuals dr;
    d.speed_rpm = -30001;
    EXPECT_FALSE(unpack(pack(d), dr));
    d.speed_rpm = 30000;
    d.current_cA = 30000;
    EXPECT_TRUE(unpack(pack(d), dr));
}

} // namespace

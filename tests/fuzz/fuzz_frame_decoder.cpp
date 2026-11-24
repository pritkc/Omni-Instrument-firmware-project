// libFuzzer harness for the CAN frame decoder (Gate 11).
//
// Properties checked on arbitrary bytes (a violated property aborts, which the
// fuzzer reports as a crash):
//   P1 verifyFrame() returns Ok only for a frame whose DLC is 8 and whose CRC is
//      exactly the CRC of ID + payload + counter - "never accepts a bad CRC".
//   P2 A frame built by encodeFrame() is accepted, and flipping ANY single bit of
//      it is rejected (CRC-8 detects every single-bit error).
//   P3 unpack() never reads out of range, and an accepted payload is canonical:
//      pack(unpack(p)) == p (reserved bytes/bits are zero).
//   P4 RxChannel accepts a frame only if verifyFrame() and the payload validator
//      both accept it, whatever the frame order, counters and timing.
//
// Build/run: tools/fuzz.sh  (needs a clang with libFuzzer, e.g. Homebrew LLVM).

#include "protocol.hpp"
#include "rx_channel.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdlib>

using namespace omni::can;

namespace {

[[noreturn]] void fail() { std::abort(); }
void require(bool ok)
{
    if (!ok) {
        fail();
    }
}

template <typename T>
void checkCanonical(const Payload& p)
{
    T m{};
    if (unpack(p, m)) {
        require(pack(m) == p);
    }
}

void checkAllMessages(const Payload& p)
{
    checkCanonical<EmergencyStop>(p);
    checkCanonical<SitaraFaultStatus>(p);
    checkCanonical<MicroStatus>(p);
    checkCanonical<CommandedTarget>(p);
    checkCanonical<DriveActuals>(p);
    checkCanonical<MicroActuals>(p);
    checkCanonical<Heartbeat>(p);
    checkCanonical<ResetRequest>(p);
}

constexpr std::size_t REC = 13; // id(2) dlc(1) data(8) dt(2)

Frame frameFrom(const uint8_t* d)
{
    Frame f;
    f.id = static_cast<uint16_t>(d[0] | (d[1] << 8));
    f.dlc = d[2];
    for (std::size_t i = 0; i < 8; ++i) {
        f.data[i] = d[3 + i];
    }
    return f;
}

} // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, std::size_t size)
{
    // P1 + P3 on every full record.
    for (std::size_t off = 0; off + REC <= size; off += REC) {
        const Frame f = frameFrom(data + off);
        Payload p{};
        uint8_t counter = 0;
        const FrameCheck fc = verifyFrame(f, f.id, p, counter);
        if (fc == FrameCheck::Ok) {
            require(f.dlc == 8U);
            require(f.data[7] == frameCrc(f.id, p, counter));
            require(counter == f.data[6]);
            for (std::size_t i = 0; i < PAYLOAD_LEN; ++i) {
                require(p[i] == f.data[i]);
            }
            const Frame again = encodeFrame(f.id, p, counter);
            require(again.data == f.data);
        }
        Payload raw{};
        for (std::size_t i = 0; i < PAYLOAD_LEN; ++i) {
            raw[i] = f.data[i];
        }
        checkAllMessages(raw);

        // P2: a valid frame, then every single-bit flip of its 8 data bytes.
        const Frame good = encodeFrame(f.id, raw, f.data[6]);
        Payload q{};
        uint8_t c = 0;
        require(verifyFrame(good, f.id, q, c) == FrameCheck::Ok);
        for (std::size_t bit = 0; bit < 64; ++bit) {
            Frame bad = good;
            bad.data[bit / 8] = static_cast<uint8_t>(bad.data[bit / 8] ^ (1U << (bit % 8)));
            require(verifyFrame(bad, f.id, q, c) != FrameCheck::Ok);
        }
    }

    // P4: stream the records through a channel.
    RxChannel ch(0x200, 300, &payloadValid<Heartbeat>);
    uint32_t now = 0;
    for (std::size_t off = 0; off + REC <= size; off += REC) {
        Frame f = frameFrom(data + off);
        f.id = 0x200;
        // Make roughly half the frames CRC-valid so the later rules are reached.
        if ((data[off + 2] & 0x80U) != 0U) {
            f.dlc = 8;
            Payload p{};
            for (std::size_t i = 0; i < PAYLOAD_LEN; ++i) {
                p[i] = f.data[i];
            }
            f = encodeFrame(0x200, p, f.data[6]);
        }
        now += static_cast<uint32_t>(data[off + 11] | (data[off + 12] << 8));
        Payload out{};
        const RxResult r = ch.onFrame(f, now, out);
        if (r.accepted) {
            Payload p{};
            uint8_t c = 0;
            require(verifyFrame(f, 0x200, p, c) == FrameCheck::Ok);
            require(payloadValid<Heartbeat>(p));
            require(out == p);
        }
    }
    return 0;
}

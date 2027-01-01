// source/g315_protocol.hpp - the wire between FoxSDR and its WiNRADiO G315 HELPER PROCESS. Pure: no Windows, no threads, no I/O.
//
// WHY A HELPER. WRG315API.DLL is a 32-bit library (the maker's SDK document says so) and FoxSDR on Windows is 64-bit, so the library cannot be
// loaded into this program - the same wall that left the G31DDC unbuilt. A small 32-bit program (tools/g315_helper) loads the DLL the user already
// has installed with the WiNRADiO software, opens the receiver, and forwards the IF sample stream and the controls over a named pipe; this file is
// the vocabulary on that pipe. Everything the helper says is treated as UNTRUSTED here: every length is bounded, every count checked.
//
// THE RECEIVER IS NARROW. The G315 is a dual-conversion superheterodyne with a 20 kHz roofing filter and a 15 kHz maximum IF bandwidth; its IF
// stream is a slice of about that width around the tuned frequency, not a wideband span like an MSI.SDR's. The sample rate is whatever the
// stream callback reports, carried in every Data frame, and the source reports it as its rate.
//
// FRAME: 12 bytes, little endian: u32 magic "FG31", u8 type, u8 zero, u16 zero, u32 payload length; then the payload. (Same shape as the ExtIO
// helper's wire, source/extio_protocol.hpp, whose framing code this reuses in spirit; the vocabulary is this receiver's own.)
//
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
#ifndef CASCADE_SOURCE_G315_PROTOCOL_HPP
#define CASCADE_SOURCE_G315_PROTOCOL_HPP

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace cascade::source::g315 {

inline constexpr std::uint32_t kMagic = 0x31334746u;  // "FG31" as little-endian bytes F G 3 1
inline constexpr std::size_t kHeaderBytes = 12;
inline constexpr std::uint32_t kMaxPayload = 1u * 1024u * 1024u;
inline constexpr std::uint32_t kMaxPairsPerFrame = 64u * 1024u;
inline constexpr double kMinFreqHz = 9000.0;
inline constexpr double kMaxFreqHz = 1800000000.0;
inline constexpr std::uint32_t kIfBandwidthHz = 15000;  // the widest IF the receiver offers: FoxSDR demodulates from the stream

enum class Msg : std::uint8_t {
    // application to helper
    Open = 1,      // load WRG315API.DLL, open the receiver, initialise, start the IF stream. payload: u32 index (0 = next available)
    SetFreq = 2,   // payload: u32 Hz
    SetGain = 3,   // payload: u8 which (0 attenuator, 1 preamplifier, 2 IF gain), i32 value
    Stop = 4,      // stop the IF stream, keep the receiver open
    Start = 5,     // start the IF stream again
    Close = 6,     // close the receiver
    Quit = 7,      // exit
    // helper to application
    Reply = 0x80,  // payload: u8 command, i32 result (1 ok, 0 refused), i32 extra, then command-specific
    Data = 0x81,   // payload: u32 pairs, u32 sampleRateHz, then pairs x (i16 i, i16 q)
    Status = 0x82, // payload: i32 code, i32 value (see kStatus*)
};

// Status codes the helper reports on its own (not replies).
inline constexpr std::int32_t kStatusDropped = 1;    // value: running total of IF callbacks dropped because the pipe could not keep up
inline constexpr std::int32_t kStatusBadCallback = 2; // value: running total of callbacks with a null/short buffer
inline constexpr std::int32_t kStatusRssiDbmX10 = 3; // value: signal strength, tenths of dBm

// Gain selectors for SetGain.
inline constexpr std::uint8_t kGainAtten = 0;   // 0 off, 1 on
inline constexpr std::uint8_t kGainPreamp = 1;  // 0 off, 1 on
inline constexpr std::uint8_t kGainIf = 2;      // 0..100

inline void put32(std::vector<std::uint8_t>& b, std::uint32_t v) {
    for (int i = 0; i < 4; ++i) { b.push_back(static_cast<std::uint8_t>(v >> (8 * i))); }
}
inline std::uint32_t get32(const std::uint8_t* p) {
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) | (static_cast<std::uint32_t>(p[2]) << 16) |
           (static_cast<std::uint32_t>(p[3]) << 24);
}
inline void putStr(std::vector<std::uint8_t>& b, const std::string& s) {
    const std::size_t n = s.size() > 255 ? 255 : s.size();
    b.push_back(static_cast<std::uint8_t>(n));
    b.insert(b.end(), s.begin(), s.begin() + static_cast<std::ptrdiff_t>(n));
}

inline std::vector<std::uint8_t> frame(Msg type, const std::vector<std::uint8_t>& payload = {}) {
    std::vector<std::uint8_t> b;
    b.reserve(kHeaderBytes + payload.size());
    put32(b, kMagic);
    b.push_back(static_cast<std::uint8_t>(type));
    b.push_back(0);
    b.push_back(0);
    b.push_back(0);
    put32(b, static_cast<std::uint32_t>(payload.size()));
    b.insert(b.end(), payload.begin(), payload.end());
    return b;
}

// Reassembles frames from whatever sized pieces the pipe delivers. A violation is permanent.
class FrameReader {
public:
    template <class F>
    bool feed(const std::uint8_t* data, std::size_t n, F&& on) {
        if (!error_.empty()) { return false; }
        buf_.insert(buf_.end(), data, data + n);
        std::size_t at = 0;
        while (buf_.size() - at >= kHeaderBytes) {
            const std::uint8_t* h = buf_.data() + at;
            if (get32(h) != kMagic) { error_ = "bad magic"; return false; }
            if (h[5] != 0 || h[6] != 0 || h[7] != 0) { error_ = "reserved bytes not zero"; return false; }
            const std::uint32_t len = get32(h + 8);
            if (len > kMaxPayload) { error_ = "payload too large"; return false; }
            if (buf_.size() - at < kHeaderBytes + len) { break; }
            on(static_cast<Msg>(h[4]), h + kHeaderBytes, static_cast<std::size_t>(len));
            at += kHeaderBytes + len;
        }
        buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(at));
        return true;
    }
    const std::string& error() const { return error_; }

private:
    std::vector<std::uint8_t> buf_;
    std::string error_;
};

// ---- replies ---------------------------------------------------------------------------------------------------------
// Open reply extra fields: what the helper learned from the receiver. `inverted` is IsSpectrumInverted() at the opening frequency (the helper
// re-reports it after every tune through the SetFreq reply's extra). `if2Hz` is GetIF2Frequency(), reported for diagnosis; the stream is
// treated as baseband I/Q around the tuned frequency (UNVERIFIED ON HARDWARE: the SDK document does not state the stream's centre).
struct OpenReply {
    std::int32_t result = 0;      // 1: receiver open and streaming
    std::uint32_t win32Error = 0; // GetLastError() when the DLL did not load
    std::int32_t inverted = -1;   // -1 unknown, 0 no, 1 yes
    std::int32_t if2Hz = 0;
    std::string detail;           // one sentence from the helper when result is 0 (no path)
};
inline std::vector<std::uint8_t> encodeOpenReply(const OpenReply& r) {
    std::vector<std::uint8_t> b;
    b.push_back(static_cast<std::uint8_t>(Msg::Open));
    put32(b, static_cast<std::uint32_t>(r.result));
    put32(b, r.win32Error);
    put32(b, static_cast<std::uint32_t>(r.inverted));
    put32(b, static_cast<std::uint32_t>(r.if2Hz));
    putStr(b, r.detail);
    return b;
}
inline bool decodeOpenReply(const std::uint8_t* p, std::size_t n, OpenReply& out) {
    if (n < 1 + 4 * 4 + 1 || p[0] != static_cast<std::uint8_t>(Msg::Open)) { return false; }
    out.result = static_cast<std::int32_t>(get32(p + 1));
    out.win32Error = get32(p + 5);
    out.inverted = static_cast<std::int32_t>(get32(p + 9));
    out.if2Hz = static_cast<std::int32_t>(get32(p + 13));
    const std::size_t len = p[17];
    if (18 + len != n) { return false; }
    out.detail.assign(reinterpret_cast<const char*>(p + 18), len);
    return true;
}

// A Reply for any other command: u8 command, i32 result (1 ok, 0 refused), i32 extra (SetFreq: IsSpectrumInverted -1/0/1; SetGain: the value set).
inline std::vector<std::uint8_t> encodeReply(Msg cmd, std::int32_t result, std::int32_t extra = 0) {
    std::vector<std::uint8_t> b;
    b.push_back(static_cast<std::uint8_t>(cmd));
    put32(b, static_cast<std::uint32_t>(result));
    put32(b, static_cast<std::uint32_t>(extra));
    return b;
}
struct SimpleReply {
    Msg cmd{};
    std::int32_t result = 0;
    std::int32_t extra = 0;
};
inline bool decodeSimpleReply(const std::uint8_t* p, std::size_t n, SimpleReply& out) {
    if (n != 9) { return false; }
    out.cmd = static_cast<Msg>(p[0]);
    out.result = static_cast<std::int32_t>(get32(p + 1));
    out.extra = static_cast<std::int32_t>(get32(p + 5));
    return true;
}

// ---- data ------------------------------------------------------------------------------------------------------------
// `pairs` interleaved int16 I/Q pairs at `rateHz`. The helper forwards the receiver's samples as they arrive; conversion to float, and the
// swap/invert corrections, happen on this side so they can be changed without rebuilding the helper.
inline std::vector<std::uint8_t> encodeData(const std::int16_t* iq, std::uint32_t pairs, std::uint32_t rateHz) {
    std::vector<std::uint8_t> b;
    b.reserve(8 + static_cast<std::size_t>(pairs) * 4);
    put32(b, pairs);
    put32(b, rateHz);
    const std::size_t at = b.size();
    b.resize(at + static_cast<std::size_t>(pairs) * 4);
    std::memcpy(b.data() + at, iq, static_cast<std::size_t>(pairs) * 4);
    return b;
}
inline bool decodeData(const std::uint8_t* p, std::size_t n, std::uint32_t& pairs, std::uint32_t& rateHz, const std::uint8_t*& iq) {
    if (n < 8) { return false; }
    pairs = get32(p);
    rateHz = get32(p + 4);
    if (pairs > kMaxPairsPerFrame) { return false; }
    if (n != 8 + static_cast<std::size_t>(pairs) * 4) { return false; }
    iq = p + 8;
    return true;
}

// One int16 pair to float in [-1, 1). `swap` exchanges I and Q (the remedy if the stream turns out Q-first); `invert` conjugates (the remedy
// for a spectrum the receiver reports inverted, or one that looks mirrored with LSB/USB exchanged).
inline std::complex<float> convertPair(const std::uint8_t* p, bool swap, bool invert) {
    const auto rd = [](const std::uint8_t* q) {
        return static_cast<float>(static_cast<std::int16_t>(static_cast<std::uint16_t>(q[0] | (q[1] << 8)))) / 32768.0f;
    };
    float i = rd(p);
    float q = rd(p + 2);
    if (swap) { std::swap(i, q); }
    if (invert) { q = -q; }
    return {i, q};
}

inline std::vector<std::uint8_t> encodeStatus(std::int32_t code, std::int32_t value) {
    std::vector<std::uint8_t> b;
    put32(b, static_cast<std::uint32_t>(code));
    put32(b, static_cast<std::uint32_t>(value));
    return b;
}
inline bool decodeStatus(const std::uint8_t* p, std::size_t n, std::int32_t& code, std::int32_t& value) {
    if (n != 8) { return false; }
    code = static_cast<std::int32_t>(get32(p));
    value = static_cast<std::int32_t>(get32(p + 4));
    return true;
}

// A sample rate the stream may claim: the IF slice is at most ~20 kHz wide, so anything from 8 kHz to 384 kHz is believed; outside that the
// frame is nonsense and the source faults rather than demodulating at a made-up rate.
inline bool plausibleRateHz(std::uint32_t rateHz) { return rateHz >= 8000 && rateHz <= 384000; }

}  // namespace cascade::source::g315

#endif  // CASCADE_SOURCE_G315_PROTOCOL_HPP

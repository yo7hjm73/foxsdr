// test_g315_protocol.cpp - the wire between FoxSDR and the WiNRADiO G315 helper (source/g315_protocol.hpp): framing, the reply/data/status
// codecs, the sample conversion with its swap/invert remedies, and the bounds that keep a misbehaving helper from being believed. Pure:
// runs everywhere. The helper itself and the real WRG315API.DLL are Windows/hardware and are NOT proven here (UNVERIFIED ON HARDWARE).
//
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
#include <cmath>
#include <cstdint>
#include <vector>

#include "source/g315_protocol.hpp"
#include "test_check.hpp"

namespace g = cascade::source::g315;

int main() {
    // Framing round-trip, fed in awkward pieces.
    {
        std::vector<std::uint8_t> payload;
        g::put32(payload, 7100000u);
        const auto bytes = g::frame(g::Msg::SetFreq, payload);
        g::FrameReader fr;
        int seen = 0;
        for (std::size_t i = 0; i < bytes.size(); ++i) {
            CHECK(fr.feed(bytes.data() + i, 1, [&](g::Msg t, const std::uint8_t* p, std::size_t n) {
                ++seen;
                CHECK(t == g::Msg::SetFreq);
                CHECK(n == 4 && g::get32(p) == 7100000u);
            }));
        }
        CHECK(seen == 1);
    }
    // Bad magic and an oversized payload are permanent violations.
    {
        g::FrameReader fr;
        const std::uint8_t junk[12] = {1, 2, 3, 4, 0, 0, 0, 0, 0, 0, 0, 0};
        CHECK(!fr.feed(junk, sizeof junk, [](g::Msg, const std::uint8_t*, std::size_t) {}));
        CHECK(!fr.error().empty());
        g::FrameReader fr2;
        std::vector<std::uint8_t> big;
        g::put32(big, g::kMagic);
        big.insert(big.end(), {1, 0, 0, 0});
        g::put32(big, g::kMaxPayload + 1);
        CHECK(!fr2.feed(big.data(), big.size(), [](g::Msg, const std::uint8_t*, std::size_t) {}));
    }
    // Open reply codec.
    {
        g::OpenReply in;
        in.result = 1;
        in.inverted = 1;
        in.if2Hz = 16000;
        const auto bytes = g::encodeOpenReply(in);
        g::OpenReply out;
        CHECK(g::decodeOpenReply(bytes.data(), bytes.size(), out));
        CHECK(out.result == 1 && out.inverted == 1 && out.if2Hz == 16000 && out.detail.empty());
        CHECK(!g::decodeOpenReply(bytes.data(), bytes.size() - 1, out));
        g::OpenReply refused;
        refused.detail = "no receiver";
        const auto b2 = g::encodeOpenReply(refused);
        CHECK(g::decodeOpenReply(b2.data(), b2.size(), out) && out.result == 0 && out.detail == "no receiver");
    }
    // Simple reply codec.
    {
        const auto bytes = g::encodeReply(g::Msg::SetFreq, 1, 1);
        g::SimpleReply out;
        CHECK(g::decodeSimpleReply(bytes.data(), bytes.size(), out));
        CHECK(out.cmd == g::Msg::SetFreq && out.result == 1 && out.extra == 1);
        CHECK(!g::decodeSimpleReply(bytes.data(), bytes.size() - 1, out));
    }
    // Data codec and its bounds.
    {
        const std::int16_t iq[6] = {16384, -16384, 32767, -32768, 0, 8192};
        const auto bytes = g::encodeData(iq, 3, 48000);
        std::uint32_t pairs = 0, rate = 0;
        const std::uint8_t* raw = nullptr;
        CHECK(g::decodeData(bytes.data(), bytes.size(), pairs, rate, raw));
        CHECK(pairs == 3 && rate == 48000);
        CHECK(!g::decodeData(bytes.data(), bytes.size() - 2, pairs, rate, raw));
        // Conversion: plain, swapped, inverted.
        const auto plain = g::convertPair(raw, false, false);
        CHECK_NEAR(plain.real(), 0.5, 1e-6);
        CHECK_NEAR(plain.imag(), -0.5, 1e-6);
        const auto swapped = g::convertPair(raw, true, false);
        CHECK_NEAR(swapped.real(), -0.5, 1e-6);
        CHECK_NEAR(swapped.imag(), 0.5, 1e-6);
        const auto inverted = g::convertPair(raw, false, true);
        CHECK_NEAR(inverted.real(), 0.5, 1e-6);
        CHECK_NEAR(inverted.imag(), 0.5, 1e-6);
        const auto full = g::convertPair(raw + 4, false, false);
        CHECK(full.real() < 1.0f && full.real() > 0.999f);
        CHECK_NEAR(full.imag(), -1.0, 1e-6);
    }
    // Status codec and the plausible-rate gate.
    {
        const auto bytes = g::encodeStatus(g::kStatusRssiDbmX10, -735);
        std::int32_t code = 0, value = 0;
        CHECK(g::decodeStatus(bytes.data(), bytes.size(), code, value));
        CHECK(code == g::kStatusRssiDbmX10 && value == -735);
        CHECK(g::plausibleRateHz(48000));
        CHECK(g::plausibleRateHz(32000));
        CHECK(!g::plausibleRateHz(0));
        CHECK(!g::plausibleRateHz(2000000));
    }
    return testSummary("test_g315_protocol");
}

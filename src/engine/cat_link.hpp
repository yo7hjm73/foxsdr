// cat_link.hpp - FoxSDR FOLLOWS A RIG over CAT (screen lane S5b, rows G1-16 CAT panadapter, G3-18a OmniRig, G3-18b CAT over a virtual COM port).
//
// Three ways in, one at a time, OFF by default, and every one is receive-side: FoxSDR reads the rig's frequency and mode and (the person's choice) moves its own centre and mode to match, or answers a logging program that
// reads and sets FoxSDR's frequency and mode.
//   follow    a serial port to a rig (Kenwood text commands or Yaesu newcat, source/rig_cat.hpp): FoxSDR asks the rig for its frequency and mode and follows them
//   emulate   a serial port that is one end of a virtual COM pair: FoxSDR answers like a rig to the logging program on the other end (frequency and mode only)
//   omnirig   OmniRig (a free program the person installs): FoxSDR reads the rig OmniRig shows and follows it; with the person's explicit opt-in (driveFrequency/driveMode, both OFF by default) it also
//             sends its own frequency and mode back through OmniRig, so tuning FoxSDR tunes the rig. Only those two values are ever sent, never anything that keys the transmitter. A third opt-in,
//             panadapterCentre (OFF by default), is for a rig whose analogue I/Q output feeds a sound card (e.g. a Xiegu G90): the spectrum centre then follows the rig's dial and the VFO offset
//             resets to 0, instead of the VFO moving inside the card's span; on any other source it changes nothing.
//
// WHAT FOXSDR CAN SEND TO A RIG, the whole list: "FA;" (read the frequency), "MD;" (Kenwood: read the mode) and "MD0;" (Yaesu: read the mode). Nothing else leaves over a serial port: every write to a rig goes through GatedStream, which
// refuses any message not on that list (so a future bug cannot key a transmitter). To OmniRig, nothing is written unless the person switched driveFrequency/driveMode on; then the only writes are the client's
// setFrequency/setMode (the Freq and Mode properties), which refuse while the rig transmits and cannot key it (no Tx setter exists). The emulator's answers are not commands
// to a rig: they are replies to the logging program, built by rig_cat.hpp from FoxSDR's own frequency and mode, and every transmit command a logging program sends is answered "?;".
//
// The serial port and OmniRig are opened by the link's own thread, never by a test: tests hand in stand-ins through CatLinkSeams. Nothing here is downloaded; when OmniRig is absent the sentence says what is needed.
//
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "core/omnirig_client.hpp"
#include "source/rig_cat.hpp"

struct FoxEngineApi;
struct FoxSession;

namespace cascade::engine::wirec {

// ---------------------------------------------------------------------------------------- what may be sent to a rig
// The complete list of messages the link can write to a rig, in every dialect.
const std::vector<std::string>& catCommandsSent();
// True when `message` (one ";"-terminated CAT message) is on that list for the dialect.
bool isCatReadCommand(cascade::source::rigcat::Dialect d, const std::string& message);

// A byte stream that writes only what isCatReadCommand allows. A write carrying anything else is refused whole (nothing reaches the inner stream), counted and remembered.
class GatedStream final : public cascade::source::rigcat::ByteStream {
public:
    GatedStream(cascade::source::rigcat::ByteStream& inner, cascade::source::rigcat::Dialect d) : inner_(inner), dialect_(d) {}
    bool write(const void* data, std::size_t n) override;
    bool read(void* data, std::size_t max, std::size_t& got, std::chrono::milliseconds timeout) override { return inner_.read(data, max, got, timeout); }
    void close() override { inner_.close(); }
    const char* lastError() const override { return inner_.lastError(); }
    std::uint64_t blocked() const { return blocked_; }
    std::uint64_t written() const { return written_; }
    const std::string& lastBlocked() const { return lastBlocked_; }

private:
    cascade::source::rigcat::ByteStream& inner_;
    cascade::source::rigcat::Dialect dialect_;
    std::uint64_t blocked_ = 0, written_ = 0;
    std::string lastBlocked_;
};

// ---------------------------------------------------------------------------------------- the link
struct CatLinkConfig {
    std::string mode = "off";          // off | follow | emulate | omnirig
    std::string port;                  // "COM3" (follow, emulate)
    std::string dialect = "kenwood";   // kenwood | yaesu
    int baud = 0;                      // 0 = not set: nothing is opened (the rig's menu decides, none is assumed)
    int stopBits = 1;
    int rig = 1;                       // OmniRig's Rig1 or Rig2
    bool followFrequency = true;
    bool followMode = true;
    bool driveFrequency = false;   // OmniRig only, opt-in: tuning FoxSDR also tunes the rig (frequency only, never transmit)
    bool driveMode = false;        // OmniRig only, opt-in: changing FoxSDR's mode also sets the rig's mode (modes the rig has not got are not sent)
    bool panadapterCentre = false; // OmniRig only, opt-in: with a sound-card I/Q source (a rig's analogue I/Q output, e.g. a Xiegu G90), the spectrum centre follows the rig's dial and the VFO offset is reset to 0, instead of the VFO moving inside the card's span
    bool operator==(const CatLinkConfig& o) const {
        return mode == o.mode && port == o.port && dialect == o.dialect && baud == o.baud && stopBits == o.stopBits && rig == o.rig && followFrequency == o.followFrequency && followMode == o.followMode &&
               driveFrequency == o.driveFrequency && driveMode == o.driveMode && panadapterCentre == o.panadapterCentre;
    }
};

struct CatLinkSeams {
    const FoxEngineApi* table = nullptr;                 // how the link reaches the engine: the table and ONE internal CAT session (opened by `openSession`, closed by the link)
    std::function<FoxSession*()> openSession;
    // Both are called on the link's own thread. Defaults (empty): rigcat::openSerialByteStream and the Windows COM bridge.
    std::function<std::unique_ptr<cascade::source::rigcat::ByteStream>(const std::string& port, const cascade::source::rigcat::SerialSettings&, std::string& error)> openSerial;
    std::function<std::unique_ptr<cascade::core::rig::OmniRigRigPort>(int rig, std::string& error)> openOmniRig;
    // TRANSMIT (lane E20B, core/tx_program_guard.hpp): why the link's session may not change the receiver now ("" = it may). While it says why, the rig followed
    // is not followed (counted in `refused`) and the logging program being answered is told "?;" / "E;". Empty (no hook) = refused.
    std::function<const char*(FoxSession*)> changeRefusal;
    std::chrono::milliseconds pollEvery{250};
};

struct CatLinkStatus {
    std::string kind = "off";    // the mode that is configured
    std::string state = "off";   // off | opening | following | emulating | error
    std::string error;           // a sentence when state is error (or the last thing that went wrong)
    bool rigKnown = false;       // a frequency was read from the rig
    double rigHz = 0.0;
    std::string rigMode;         // the rig's own mode name, "" when unknown
    std::uint64_t polls = 0, answers = 0, rigErrors = 0, applied = 0, refused = 0, blocked = 0, served = 0, sent = 0;   // sent: frequency/mode values sent to the rig through OmniRig (opt-in)
};

class CatLink {
public:
    CatLink() = default;
    ~CatLink() { stop(); }
    CatLink(const CatLink&) = delete;
    CatLink& operator=(const CatLink&) = delete;

    // Stops whatever runs, then (for a mode other than off with what it needs given) starts a thread that opens the port and runs. Returns at once; the outcome is in status().
    void configure(const CatLinkConfig& cfg, const CatLinkSeams& seams);
    void stop();                 // a hard stop: no thread of the link runs after it returns
    bool running() const;
    CatLinkStatus status() const;

    // The sentence that says what OmniRig is and where it comes from (nothing is downloaded by FoxSDR).
    static std::string omniRigNeededSentence();

    struct Run;   // (public so the thread's helpers in cat_link.cpp can name it; nothing of it is reachable from here)

private:
    std::shared_ptr<Run> run_;
    std::thread thread_;
};

// The FoxSDR mode as the OmniRig mode name to send for it, "" when the rig has no such mode (WFM/DSB/RAW: the mode is not sent, the frequency still is).
inline const char* omniModeNameForFoxMode(const std::string& foxMode) {
    if (foxMode == "USB") { return "USB"; }   // PM_SSB_U
    if (foxMode == "LSB") { return "LSB"; }   // PM_SSB_L
    if (foxMode == "CW") { return "CW"; }     // PM_CW_U
    if (foxMode == "AM") { return "AM"; }     // PM_AM
    if (foxMode == "NFM") { return "FM"; }    // PM_FM
    return "";
}

// FoxSDR -> rig through OmniRig, one poll at a time. Sends only on a change made in FoxSDR since the previous poll, only when the rig differs, and only after the new value has stood for one poll
// (a tuning burst sends its final value once). The first online poll is a baseline and pushes nothing. A value the rig rounds or refuses is not retried until FoxSDR changes again; while the rig
// transmits nothing is attempted (the change is kept and sent when it stops). Frequencies outside 30 kHz..60 MHz are never sent (an HF/VHF transceiver's world; FoxSDR may be listening far outside it).
struct OmniDrive {
    bool driveFrequency = false;
    bool driveMode = false;
    struct Result { bool sentFrequency = false, sentMode = false; };
    Result step(const cascade::core::rig::RigSnapshot& rig, double foxHz, const std::string& foxMode, cascade::core::rig::OmniRigClient& client);

private:
    bool haveBaseline_ = false;
    double lastFoxHz_ = 0.0;          // FoxSDR's frequency at the previous poll
    std::string lastFoxMode_;         // FoxSDR's mode at the previous poll
    std::uint64_t poll_ = 0;
    bool pendingHz_ = false;          // a FoxSDR frequency change standing for one poll before it is sent
    double pendingHzValue_ = 0.0;
    std::uint64_t pendingHzPoll_ = 0;
    bool pendingMode_ = false;
    std::string pendingModeValue_;    // the OmniRig mode name to send
    std::uint64_t pendingModePoll_ = 0;
};

// The Windows COM bridge to OmniRig (omnirig_com.cpp): property GETs, plus PUTs of Freq and Mode only (the link gates those behind the opt-in). Null with the "needed" sentence when OmniRig is not registered on
// this computer; opening it starts the OmniRig program, so it is called only by the link's thread after the person chose OmniRig. Off Windows: null with a sentence.
std::unique_ptr<cascade::core::rig::OmniRigRigPort> openOmniRigCom(int rig, std::string& error);

}  // namespace cascade::engine::wirec

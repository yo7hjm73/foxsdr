// g315_helper.cpp - the WiNRADiO G315 helper process. Loads WRG315API.DLL (32-bit, from the user's own WiNRADiO installation), opens the
// receiver, sets it transparent, and forwards its IF sample stream and the controls to FoxSDR over a named pipe
// (source/g315_protocol.hpp). FoxSDR itself never loads the DLL: it is 64-bit and the library is 32-bit, so this process exists to be the
// 32-bit side - and to be the one that crashes if the maker's library does.
//
//   g315_helper32.exe --pipe \\.\pipe\<name> --dll <path to WRG315API.dll>
//
// THE API IS FROM THE MAKER'S PUBLISHED DOCUMENT: "WiNRADiO G315 SDK - API documentation", https://winradio.com/home/g315_sdk-doc.htm, and
// its structures page (SOFTAGC_DATA). The entry points are declared here from that document, not from the maker's header, and taken by name
// with GetProcAddress. Only receive-side calls are used: open, initialise, tune, attenuator/preamplifier/IF gain, IF bandwidth and the IF
// stream. There is no transmit in this receiver and none is added.
//
// THREADS. The main thread reads commands and makes every API call. The library's IF callback (its own thread) only copies samples into a
// bounded queue; a writer thread puts them on the pipe. A callback that finds the queue full drops (counted and reported), so a slow
// application cannot make this process eat memory.
//
// UNVERIFIED ON HARDWARE (no G315 on the desk).
//
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "source/g315_protocol.hpp"

namespace g = cascade::source::g315;

namespace {

HANDLE g_pipeIn = INVALID_HANDLE_VALUE;   // commands from the application
HANDLE g_pipeOut = INVALID_HANDLE_VALUE;  // samples and replies to the application
std::mutex g_writeMutex;

bool writeAll(const std::vector<std::uint8_t>& bytes) {
    std::lock_guard<std::mutex> lock(g_writeMutex);
    std::size_t at = 0;
    while (at < bytes.size()) {
        DWORD wrote = 0;
        if (!::WriteFile(g_pipeOut, bytes.data() + at, static_cast<DWORD>(bytes.size() - at), &wrote, nullptr) || wrote == 0) { return false; }
        at += wrote;
    }
    return true;
}
void send(g::Msg type, const std::vector<std::uint8_t>& payload) {
    if (!writeAll(g::frame(type, payload))) { ::TerminateProcess(::GetCurrentProcess(), 3); }  // the application is gone
}

// ---- the maker's API, declared from the published document ---------------------------------------------------------------------
#pragma pack(push, 1)
struct SoftAgcData {
    int bLength;
    int iRefLevel;           // dB; the AGC is active while this is below 0
    DWORD dwAttackTime;      // ms
    DWORD dwDecayTime;       // ms
};
#pragma pack(pop)

using StreamHandler = void(__stdcall*)(void*, void*, std::uint32_t, std::uint32_t);
using OpenRadioDeviceFn = int(__stdcall*)(int);
using CloseRadioDeviceFn = BOOL(__stdcall*)(int);
using InitializeDemodulatorFn = BOOL(__stdcall*)(int, const char*);
using SetFrequencyFn = BOOL(__stdcall*)(int, DWORD);
using SetBoolFn = BOOL(__stdcall*)(int, BOOL);
using SetIntFn = BOOL(__stdcall*)(int, int);
using SetUIntFn = BOOL(__stdcall*)(int, unsigned int);
using GetIntFn = int(__stdcall*)(int);
using GetBoolFn = BOOL(__stdcall*)(int);
using SetSoftAgcFn = BOOL(__stdcall*)(int, SoftAgcData*);
using SetupStreamsFn = BOOL(__stdcall*)(int, StreamHandler, void*, StreamHandler, void*);

struct Api {
    HMODULE module = nullptr;
    OpenRadioDeviceFn openRadioDevice = nullptr;
    CloseRadioDeviceFn closeRadioDevice = nullptr;
    InitializeDemodulatorFn initializeDemodulator = nullptr;
    SetFrequencyFn setFrequency = nullptr;
    SetBoolFn setAtten = nullptr, setRfAmp = nullptr;
    SetIntFn setIfGain = nullptr, setAgc = nullptr, setMode = nullptr, setIfShift = nullptr, setPassbandOffset = nullptr;
    SetUIntFn setIfBandwidth = nullptr, setAudioBandwidth = nullptr, setVolume = nullptr;
    GetIntFn getIf2Frequency = nullptr;
    GetBoolFn isSpectrumInverted = nullptr;
    SetSoftAgcFn setSoftAgc = nullptr;
    SetupStreamsFn setupStreams = nullptr;
    // optional, for the signal-strength status
    GetIntFn getSignalStrengthDbm = nullptr;
    SetIntFn setAudioGain = nullptr;  // optional: fixed audio gain, used while the soft AGC is off
    SetBoolFn setPower = nullptr;     // optional: switch the receiver power on explicitly
    SetBoolFn setFmw = nullptr;       // optional: select the narrow-band IF input, not the FMW module
    SetIntFn setRefClock = nullptr;   // optional: 0 = internal reference
    using SetNotchFn = BOOL(__stdcall*)(int, BOOL, int, unsigned int);
    SetNotchFn setNotchFilter = nullptr;  // optional: keep off (SDK takes freq/BW too)
    SetBoolFn setNoiseBlanker = nullptr;  // optional: keep off

    template <class T>
    bool take(T& slot, const char* name) {
        slot = reinterpret_cast<T>(::GetProcAddress(module, name));
        return slot != nullptr;
    }
    // Loads the DLL; on failure returns the Windows error and the names that were missing.
    DWORD load(const std::wstring& path, std::string& missing) {
        module = ::LoadLibraryExW(path.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
        if (module == nullptr) { return ::GetLastError(); }
        const struct {
            bool ok;
            const char* name;
        } want[] = {
            {take(openRadioDevice, "OpenRadioDevice"), "OpenRadioDevice"},
            {take(closeRadioDevice, "CloseRadioDevice"), "CloseRadioDevice"},
            {take(initializeDemodulator, "InitializeDemodulator"), "InitializeDemodulator"},
            {take(setFrequency, "SetFrequency"), "SetFrequency"},
            {take(setAtten, "SetAtten"), "SetAtten"},
            {take(setRfAmp, "SetRFAmp"), "SetRFAmp"},
            {take(setIfGain, "SetIFGain"), "SetIFGain"},
            {take(setAgc, "SetAGC"), "SetAGC"},
            {take(setMode, "SetMode"), "SetMode"},
            {take(setIfShift, "SetIFShift"), "SetIFShift"},
            {take(setPassbandOffset, "SetPassbandOffset"), "SetPassbandOffset"},
            {take(setIfBandwidth, "SetIFBandwidth"), "SetIFBandwidth"},
            {take(setAudioBandwidth, "SetAudioBandwidth"), "SetAudioBandwidth"},
            {take(setVolume, "SetVolume"), "SetVolume"},
            {take(getIf2Frequency, "GetIF2Frequency"), "GetIF2Frequency"},
            {take(isSpectrumInverted, "IsSpectrumInverted"), "IsSpectrumInverted"},
            {take(setSoftAgc, "SetSoftAGC"), "SetSoftAGC"},
            {take(setupStreams, "SetupStreams"), "SetupStreams"},
        };
        for (const auto& w : want) {
            if (!w.ok) { missing += (missing.empty() ? "" : ", ") + std::string(w.name); }
        }
        (void)take(getSignalStrengthDbm, "GetSignalStrengthdBm");  // optional
        (void)take(setAudioGain, "SetAudioGain");  // optional
        (void)take(setPower, "SetPower");          // optional
        (void)take(setFmw, "SetFMW");              // optional
        (void)take(setRefClock, "SetRefClock");    // optional
        (void)take(setNotchFilter, "SetNotchFilter");  // optional
        (void)take(setNoiseBlanker, "SetNoiseBlanker");  // optional
        return 0;
    }
};

Api g_api;
std::mutex g_apiMutex;  // every maker-library call: the main thread's commands and the writer's once-a-second RSSI read
int g_radio = 0;
std::wstring g_dllPath;
std::atomic<bool> g_streaming{false};
std::atomic<std::uint32_t> g_dropped{0};
std::atomic<std::uint32_t> g_badCallbacks{0};

// The bounded queue between the library's callback thread and the pipe writer.
struct Queued {
    std::vector<std::int16_t> iq;
    std::uint32_t rateHz = 0;
};
std::mutex g_queueMutex;
std::condition_variable g_queueCv;
std::deque<Queued> g_queue;
std::atomic<bool> g_writerStop{false};
constexpr std::size_t kQueueMax = 64;

void __stdcall ifHandler(void*, void* buf, std::uint32_t sizeBytes, std::uint32_t rateHz) {
    if (buf == nullptr || sizeBytes < 4 || (sizeBytes % 4) != 0) {
        ++g_badCallbacks;
        return;
    }
    Queued q;
    q.rateHz = rateHz;
    const std::size_t values = sizeBytes / 2;
    q.iq.assign(static_cast<const std::int16_t*>(buf), static_cast<const std::int16_t*>(buf) + values);
    {
        std::lock_guard<std::mutex> lock(g_queueMutex);
        if (g_queue.size() >= kQueueMax) {
            ++g_dropped;
            return;
        }
        g_queue.push_back(std::move(q));
    }
    g_queueCv.notify_one();
}

void writerLoop() {
    std::uint32_t lastDropped = 0, lastBad = 0;
    auto lastStatus = std::chrono::steady_clock::now();
    for (;;) {
        Queued q;
        {
            std::unique_lock<std::mutex> lock(g_queueMutex);
            if (!g_queueCv.wait_for(lock, std::chrono::milliseconds(250), [] { return !g_queue.empty() || g_writerStop.load(); })) {
                // idle tick: fall through to the status report below
            }
            if (g_writerStop.load() && g_queue.empty()) { return; }
            if (!g_queue.empty()) {
                q = std::move(g_queue.front());
                g_queue.pop_front();
            }
        }
        if (!q.iq.empty()) {
            send(g::Msg::Data, g::encodeData(q.iq.data(), static_cast<std::uint32_t>(q.iq.size() / 2), q.rateHz));
        }
        const auto now = std::chrono::steady_clock::now();
        if (now - lastStatus >= std::chrono::seconds(1)) {
            lastStatus = now;
            const std::uint32_t d = g_dropped.load(), b = g_badCallbacks.load();
            if (d != lastDropped) { send(g::Msg::Status, g::encodeStatus(g::kStatusDropped, static_cast<std::int32_t>(d))); lastDropped = d; }
            if (b != lastBad) { send(g::Msg::Status, g::encodeStatus(g::kStatusBadCallback, static_cast<std::int32_t>(b))); lastBad = b; }
            if (g_streaming.load() && g_api.getSignalStrengthDbm != nullptr) {
                std::int32_t rssi = 0;
                bool haveRssi = false;
                {
                    std::lock_guard<std::mutex> apiLock(g_apiMutex);
                    if (g_radio != 0) { rssi = g_api.getSignalStrengthDbm(g_radio); haveRssi = true; }
                }
                if (haveRssi) { send(g::Msg::Status, g::encodeStatus(g::kStatusRssiDbmX10, rssi)); }
            }
        }
    }
}

std::string narrow(const std::wstring& w) {
    if (w.empty()) { return {}; }
    const int n = ::WideCharToMultiByte(CP_ACP, 0, w.data(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
    if (n <= 0) { return {}; }
    std::string s(static_cast<std::size_t>(n), '\0');
    ::WideCharToMultiByte(CP_ACP, 0, w.data(), static_cast<int>(w.size()), s.data(), n, nullptr, nullptr);
    return s;
}

// The calibration file beside the DLL (wrg315.cal in the WiNRADiO program folder), when it is there.
std::string calibrationPath() {
    std::wstring dir = g_dllPath;
    const std::size_t slash = dir.find_last_of(L"\\/");
    if (slash != std::wstring::npos) { dir.resize(slash + 1); }
    for (const wchar_t* name : {L"wrg315.cal", L"WRG315.cal", L"wrg315.CAL"}) {
        const std::wstring p = dir + name;
        if (::GetFileAttributesW(p.c_str()) != INVALID_FILE_ATTRIBUTES) { return narrow(p); }
    }
    return {};
}

void setTransparent() {
    // Narrow-band IF input, not the optional FMW module output: the original WiNRADiO program
    // selects this on start, and a receiver left on the FMW input gives no useful IF stream
    // until that program has run once (observed on a real G315e, 2027-01-01).
    if (g_api.setFmw != nullptr) { g_api.setFmw(g_radio, FALSE); }
    if (g_api.setRefClock != nullptr) { g_api.setRefClock(g_radio, 0); }  // internal reference
    if (g_api.setNotchFilter != nullptr) { g_api.setNotchFilter(g_radio, FALSE, 0, 0); }
    if (g_api.setNoiseBlanker != nullptr) { g_api.setNoiseBlanker(g_radio, FALSE); }
    // Widest IF, a symmetric mode, nothing of the receiver's own processing in the way: FoxSDR demodulates from the IF stream.
    g_api.setMode(g_radio, 13);  // DSB
    g_api.setIfBandwidth(g_radio, g::kIfBandwidthHz);
    g_api.setAudioBandwidth(g_radio, g::kIfBandwidthHz / 2);
    g_api.setIfShift(g_radio, 0);
    g_api.setPassbandOffset(g_radio, 0);
    // The IF stream comes through the receiver's demodulator DSP chain, not a raw DDC: muting that chain
    // (volume 0, soft AGC off with no fixed audio gain, hardware AGC off) left the stream at noise level with
    // no carrier on a real G315e (2027-01-01). Keep the chain alive instead.
    g_api.setAgc(g_radio, 2);  // hardware AGC medium
    SoftAgcData agc{static_cast<int>(sizeof(SoftAgcData)), -15, 10, 250};  // attack/decay ms: 1/1 pumped on voice  // reference -15: soft AGC active (the SDK value for carrier-less modes)
    g_api.setSoftAgc(g_radio, &agc);
    if (g_api.setAudioGain != nullptr) { g_api.setAudioGain(g_radio, 100); }
    g_api.setVolume(g_radio, 20);  // not 0: the IF stream may sit after the volume gain
    g_api.setAtten(g_radio, FALSE);
    g_api.setRfAmp(g_radio, FALSE);
    g_api.setIfGain(g_radio, 50);
}

bool startStream() {
    if (g_radio == 0) { return false; }
    if (!g_api.setupStreams(g_radio, &ifHandler, nullptr, nullptr, nullptr)) { return false; }
    g_streaming = true;
    return true;
}
void stopStream() {
    if (g_radio != 0 && g_streaming.load()) { g_api.setupStreams(g_radio, nullptr, nullptr, nullptr, nullptr); }
    g_streaming = false;
}

g::OpenReply doOpen(std::uint32_t index) {
    g::OpenReply r;
    if (g_api.module == nullptr) {
        std::string missing;
        const DWORD err = g_api.load(g_dllPath, missing);
        if (err != 0) {
            r.win32Error = err;
            r.detail = "WRG315API.dll could not be loaded (Windows error " + std::to_string(err) + ")";
            return r;
        }
        if (!missing.empty()) {
            r.detail = "WRG315API.dll lacks entry points this source needs: " + missing;
            return r;
        }
    }
    if (g_radio != 0) {  // already open: report the same facts again
        r.result = 1;
        r.inverted = g_api.isSpectrumInverted(g_radio) ? 1 : 0;
        r.if2Hz = g_api.getIf2Frequency(g_radio);
        return r;
    }
    g_radio = g_api.openRadioDevice(static_cast<int>(index));
    if (g_radio == 0) {
        r.detail = "no WiNRADiO G315 receiver answered (is it plugged in, and is the WiNRADiO program closed? only one program can hold it)";
        return r;
    }
    const std::string cal = calibrationPath();
    if (!g_api.initializeDemodulator(g_radio, cal.empty() ? nullptr : cal.c_str())) {
        g_api.closeRadioDevice(g_radio);
        g_radio = 0;
        r.detail = "the WiNRADiO G315 demodulator could not be initialised";
        return r;
    }
    // Power and input selection AFTER demodulator initialisation, with the results checked:
    // initialising the DSP may reset both, and calling SetPower before it (build #14) still
    // left the IF stream at noise level until the original WiNRADiO program had run once
    // (observed on a real G315e, 2027-01-02). Optional entry points, reported if they fail.
    if (g_api.setPower != nullptr && !g_api.setPower(g_radio, TRUE)) {
        r.detail = "the WiNRADiO G315 refused SetPower(TRUE)";
    }
    setTransparent();
    if (!startStream()) {
        g_api.closeRadioDevice(g_radio);
        g_radio = 0;
        r.detail = "the WiNRADiO G315 IF stream could not be started";
        return r;
    }
    r.result = 1;
    r.inverted = g_api.isSpectrumInverted(g_radio) ? 1 : 0;
    r.if2Hz = g_api.getIf2Frequency(g_radio);
    return r;
}

void doClose() {
    stopStream();
    if (g_radio != 0) {
        g_api.closeRadioDevice(g_radio);
        g_radio = 0;
    }
}

bool handle(g::Msg type, const std::uint8_t* p, std::size_t n) {
    std::lock_guard<std::mutex> apiLock(g_apiMutex);
    switch (type) {
        case g::Msg::Open: {
            const std::uint32_t index = n >= 4 ? g::get32(p) : 0;
            send(g::Msg::Reply, g::encodeOpenReply(doOpen(index)));
            return true;
        }
        case g::Msg::SetFreq: {
            const std::uint32_t hz = n >= 4 ? g::get32(p) : 0;
            const bool ok = g_radio != 0 && hz >= 9000 && hz <= 1800000000u && g_api.setFrequency(g_radio, hz) != FALSE;
            const std::int32_t inverted = ok ? (g_api.isSpectrumInverted(g_radio) ? 1 : 0) : -1;
            send(g::Msg::Reply, g::encodeReply(type, ok ? 1 : 0, inverted));
            return true;
        }
        case g::Msg::SetGain: {
            bool ok = false;
            std::int32_t value = 0;
            if (g_radio != 0 && n >= 5) {
                value = static_cast<std::int32_t>(g::get32(p + 1));
                switch (p[0]) {
                    case g::kGainAtten: ok = g_api.setAtten(g_radio, value != 0 ? TRUE : FALSE) != FALSE; break;
                    case g::kGainPreamp: ok = g_api.setRfAmp(g_radio, value != 0 ? TRUE : FALSE) != FALSE; break;
                    case g::kGainIf:
                        value = value < 0 ? 0 : (value > 100 ? 100 : value);
                        ok = g_api.setIfGain(g_radio, value) != FALSE;
                        break;
                    default: break;
                }
            }
            send(g::Msg::Reply, g::encodeReply(type, ok ? 1 : 0, value));
            return true;
        }
        case g::Msg::Start: {
            const bool ok = g_streaming.load() || startStream();
            send(g::Msg::Reply, g::encodeReply(type, ok ? 1 : 0));
            return true;
        }
        case g::Msg::Stop: {
            stopStream();
            send(g::Msg::Reply, g::encodeReply(type, 1));
            return true;
        }
        case g::Msg::Close: {
            doClose();
            send(g::Msg::Reply, g::encodeReply(type, 1));
            return true;
        }
        case g::Msg::Quit:
            doClose();
            return false;
        default:
            return true;  // unknown command: ignore, the application is ours
    }
}

}  // namespace

int wmain(int argc, wchar_t** argv) {
    std::wstring pipe;
    for (int i = 1; i + 1 < argc; i += 2) {
        if (std::wstring(argv[i]) == L"--pipe") { pipe = argv[i + 1]; }
        if (std::wstring(argv[i]) == L"--dll") { g_dllPath = argv[i + 1]; }
    }
    if (pipe.empty() || g_dllPath.empty()) { return 2; }
    g_pipeIn = ::CreateFileW((pipe + L"-c").c_str(), GENERIC_READ, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    g_pipeOut = ::CreateFileW((pipe + L"-d").c_str(), GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
    if (g_pipeIn == INVALID_HANDLE_VALUE || g_pipeOut == INVALID_HANDLE_VALUE) { return 3; }

    std::thread writer(writerLoop);
    g::FrameReader fr;
    std::uint8_t buf[65536];
    bool running = true;
    while (running) {
        DWORD got = 0;
        if (!::ReadFile(g_pipeIn, buf, sizeof buf, &got, nullptr) || got == 0) { break; }  // the application went away
        if (!fr.feed(buf, got, [&](g::Msg t, const std::uint8_t* p, std::size_t n) { running = handle(t, p, n) && running; })) { break; }
    }
    {
        std::lock_guard<std::mutex> apiLock(g_apiMutex);
        doClose();
    }
    g_writerStop = true;
    g_queueCv.notify_all();
    writer.join();
    return 0;
}

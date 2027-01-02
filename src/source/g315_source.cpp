// g315_source.cpp - see g315_source.hpp.
//
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
#include "source/g315_source.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <mutex>
#include <random>
#include <thread>

#include "core/file_kind.hpp"
#include "source/g315_protocol.hpp"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace cascade::source {
namespace g = g315;
using Clock = std::chrono::steady_clock;

namespace {

int argInt(const std::string& args, const char* key, int fallback) {
    const std::string v = argValue(args, key);
    if (v.empty()) { return fallback; }
    char* end = nullptr;
    const long n = std::strtol(v.c_str(), &end, 10);
    return end != v.c_str() ? static_cast<int>(n) : fallback;
}

#if defined(_WIN32)
std::wstring wideOf(const std::string& utf8) {
    std::error_code ec;
    const std::filesystem::path p = core::fsPathFromUtf8(utf8);
    const std::filesystem::path a = std::filesystem::absolute(p, ec);
    std::filesystem::path r = ec ? p : a;
    r.make_preferred();
    return r.native();
}
std::string utf8Of(const std::filesystem::path& p) {
    const std::u8string u = p.u8string();
    return std::string(u.begin(), u.end());
}
bool existsFile(const std::filesystem::path& p) {
    std::error_code ec;
    return std::filesystem::is_regular_file(p, ec);
}

// Where WRG315API.dll is: the folder or file the user gave (lib=), else the folders the WiNRADiO installer uses, else the PATH. The file is
// only ever handed to the 32-bit helper; this program reads nothing of it but its existence.
std::string findDll(const std::string& libArg) {
    namespace fs = std::filesystem;
    const char* const file = "WRG315API.dll";
    if (!libArg.empty()) {
        const fs::path p = core::fsPathFromUtf8(libArg);
        if (existsFile(p)) { return utf8Of(p); }
        if (existsFile(p / file)) { return utf8Of(p / file); }
        return {};
    }
    std::vector<fs::path> dirs;
    for (const char* env : {"ProgramFiles(x86)", "ProgramFiles"}) {
        wchar_t buf[MAX_PATH];
        const DWORD n = ::GetEnvironmentVariableW(std::wstring(env, env + std::strlen(env)).c_str(), buf, MAX_PATH);
        if (n == 0 || n >= MAX_PATH) { continue; }
        const fs::path base(buf);
        for (const char* sub : {"WiNRADiO\\G315", "WiNRADiO\\WR-G315", "WiNRADiO", "WR-G315", "G315"}) { dirs.push_back(base / sub); }
    }
    const DWORD need = ::GetEnvironmentVariableW(L"PATH", nullptr, 0);
    if (need != 0) {
        std::wstring path(need, L'\0');
        if (::GetEnvironmentVariableW(L"PATH", path.data(), need) != 0) {
            std::size_t at = 0;
            while (at <= path.size()) {
                const std::size_t end = path.find(L';', at);
                const std::wstring one = path.substr(at, end == std::wstring::npos ? std::wstring::npos : end - at);
                if (!one.empty() && one.size() > 2 && one[1] == L':') { dirs.emplace_back(one); }  // absolute entries only
                if (end == std::wstring::npos) { break; }
                at = end + 1;
            }
        }
    }
    for (const fs::path& d : dirs) {
        if (existsFile(d / file)) { return utf8Of(d / file); }
    }
    return {};
}

std::string defaultHelperPath() {
    wchar_t buf[MAX_PATH];
    const DWORD n = ::GetModuleFileNameW(nullptr, buf, MAX_PATH);
    if (n == 0 || n >= MAX_PATH) { return "g315_helper32.exe"; }
    return utf8Of(std::filesystem::path(buf).parent_path() / "g315_helper32.exe");
}
#endif  // _WIN32

}  // namespace

#if defined(_WIN32)

struct G315Source::Impl {
    // options
    std::string dllPath, helperPath;
    int index = 0;
    bool swap = false;
    int invertArg = -1;  // -1 follow the receiver
    int offsetArg = INT32_MIN;  // unset = automatic, from GetIF2Frequency
    int mono = 0;               // 1 = I channel only as real, 2 = Q only
    int rateArg = 0;            // 0 = rate reported by the callback
    double ncoPhase = 0.0;
    int timeoutMs = 10000;
    int silenceMs = 5000;
    // process and pipe (two pipes, one per direction, as in the ExtIO client)
    HANDLE pipeIn = INVALID_HANDLE_VALUE;
    HANDLE pipeOut = INVALID_HANDLE_VALUE;
    HANDLE process = nullptr;
    HANDLE job = nullptr;
    std::thread reader;
    std::mutex writeMutex;
    // shared state, under m
    mutable std::mutex m;
    std::condition_variable cv;
    bool opened = false;
    bool started = false;
    bool readerDone = false;
    bool pipeBad = false;
    bool closing = false;
    std::string error;       // the first (root) failure sentence
    std::string faultWhile;
    bool haveReply = false;
    g::Msg replyCmd{};
    std::vector<std::uint8_t> replyPayload;
    // stream
    std::vector<std::complex<float>> ring;
    std::size_t head = 0, count = 0;
    std::uint32_t rateHz = 0;
    std::int32_t inverted = -1;
    std::int32_t if2Hz = 0;
    double centerHz = 7100000.0;
    double atten = 0.0, preamp = 0.0, ifGain = 50.0;
    G315Stats st;
    Clock::time_point lastData{};
    Clock::time_point windowStart{};
    std::uint64_t windowPairs = 0;
    std::atomic<bool> killedByUs{false};

    void fail(std::string text, const char* whileWhat) {  // m held; first failure wins
        if (error.empty()) {
            error = std::move(text);
            faultWhile = whileWhat;
        }
    }
    bool failed() const { return !error.empty(); }
    bool helperAlive() const { return process != nullptr && ::WaitForSingleObject(process, 0) == WAIT_TIMEOUT; }
    void killHelper() {
        killedByUs = true;
        if (process != nullptr) {
            ::TerminateProcess(process, 1);
            ::WaitForSingleObject(process, 3000);
        }
    }
    void raiseExit() {  // m held
        if (killedByUs || closing) { return; }
        DWORD code = 0;
        if (process != nullptr) {
            ::WaitForSingleObject(process, 2000);
            ::GetExitCodeProcess(process, &code);
        }
        char buf[192];
        std::snprintf(buf, sizeof buf,
                      "the WiNRADiO G315 helper process ended (exit code 0x%08lX); the maker's library may have crashed - reopen the source",
                      static_cast<unsigned long>(code));
        fail(buf, "streaming");
    }
    bool invertNow() const { return invertArg >= 0 ? invertArg != 0 : inverted == 1; }

    void onFrame(g::Msg type, const std::uint8_t* p, std::size_t n) {
        std::unique_lock<std::mutex> lock(m);
        if (type == g::Msg::Reply) {
            replyCmd = n > 0 ? static_cast<g::Msg>(p[0]) : g::Msg::Reply;
            replyPayload.assign(p, p + n);
            haveReply = true;
            cv.notify_all();
        } else if (type == g::Msg::Data) {
            std::uint32_t pairs = 0, rate = 0;
            const std::uint8_t* iq = nullptr;
            if (!g::decodeData(p, n, pairs, rate, iq)) { fail("the G315 helper sent a malformed data frame", "streaming"); cv.notify_all(); return; }
            if (!g::plausibleRateHz(rate)) {
                fail("the G315 stream reports an implausible sample rate (" + std::to_string(rate) + " Hz)", "streaming");
                cv.notify_all();
                return;
            }
            if (rateArg > 0) { rate = static_cast<std::uint32_t>(rateArg); }
            rateHz = rate;
            st.sampleRateHz = rate;
            const auto now = Clock::now();
            lastData = now;
            st.pairsReceived += pairs;
            // flood: far more pairs than the stream's own rate over a one-second window
            windowPairs += pairs;
            if (now - windowStart >= std::chrono::seconds(1)) {
                const double secs = std::chrono::duration<double>(now - windowStart).count();
                if (secs > 0.0 && static_cast<double>(windowPairs) / secs > static_cast<double>(rate) * 4.0) {
                    fail("the G315 stream delivers samples far faster than its own sample rate", "streaming");
                    cv.notify_all();
                }
                windowStart = now;
                windowPairs = 0;
            }
            if (failed() || !started) { return; }  // before start(): the rate is learned, the samples are not kept
            const bool inv = invertNow();
            // The IF stream is centred on IF2 (~12 kHz), not on the tuned frequency:
            // demodulating it as baseband centred on 0 put the station at +12 kHz from
            // the VFO, visible in the waterfall but unintelligible (real G315e,
            // 2027-01-02). Shift it down by IF2; offset/mono/rate args override for tests.
            const double shiftHz = offsetArg != INT32_MIN ? offsetArg : if2Hz;
            const double step = rate != 0 ? -2.0 * 3.141592653589793 * shiftHz / rate : 0.0;
            for (std::uint32_t i = 0; i < pairs; ++i) {
                if (count == ring.size()) { st.pairsDropped += pairs - i; break; }
                std::complex<float> z = g::convertPair(iq + static_cast<std::size_t>(i) * 4, swap, false);
                if (mono == 1) { z = {z.real(), 0.0f}; }
                if (mono == 2) { z = {z.imag(), 0.0f}; }
                if (shiftHz != 0.0) {
                    z *= std::polar(1.0f, static_cast<float>(ncoPhase));
                    ncoPhase += step;
                    if (ncoPhase > 3.141592653589793) { ncoPhase -= 2.0 * 3.141592653589793; }
                    if (ncoPhase < -3.141592653589793) { ncoPhase += 2.0 * 3.141592653589793; }
                }
                if (inv) { z = std::conj(z); }
                ring[(head + count) % ring.size()] = z;
                ++count;
            }
        } else if (type == g::Msg::Status) {
            std::int32_t code = 0, value = 0;
            if (!g::decodeStatus(p, n, code, value)) { return; }
            if (code == g::kStatusDropped) { st.helperDropped = static_cast<std::uint32_t>(value); }
        }
    }

    void readerLoop() {
        g::FrameReader fr;
        std::uint8_t buf[65536];
        for (;;) {
            DWORD got = 0;
            if (!::ReadFile(pipeIn, buf, sizeof buf, &got, nullptr) || got == 0) { break; }
            if (!fr.feed(buf, got, [this](g::Msg t, const std::uint8_t* p, std::size_t n) { onFrame(t, p, n); })) {
                std::lock_guard<std::mutex> lock(m);
                pipeBad = true;
                fail("the G315 helper sent something that is not the protocol (" + fr.error() + ")", "streaming");
                break;
            }
        }
        {
            std::lock_guard<std::mutex> lock(m);
            readerDone = true;
            if (!pipeBad) { raiseExit(); }
        }
        cv.notify_all();
        if (pipeBad) { killHelper(); }
    }

    bool call(g::Msg cmd, const std::vector<std::uint8_t>& payload, int waitMs, std::vector<std::uint8_t>& reply) {
        {
            std::lock_guard<std::mutex> lock(m);
            haveReply = false;
            if (readerDone) { raiseExit(); return false; }
        }
        {
            std::lock_guard<std::mutex> wl(writeMutex);
            const std::vector<std::uint8_t> bytes = g::frame(cmd, payload);
            std::size_t at = 0;
            while (at < bytes.size()) {
                DWORD wrote = 0;
                if (!::WriteFile(pipeOut, bytes.data() + at, static_cast<DWORD>(bytes.size() - at), &wrote, nullptr) || wrote == 0) {
                    std::lock_guard<std::mutex> lock(m);
                    raiseExit();
                    return false;
                }
                at += wrote;
            }
        }
        std::unique_lock<std::mutex> lock(m);
        const bool got = cv.wait_for(lock, std::chrono::milliseconds(waitMs),
                                     [&] { return (haveReply && replyCmd == cmd) || readerDone || failed(); });
        if (haveReply && replyCmd == cmd) {
            reply = replyPayload;
            haveReply = false;
            return true;
        }
        if (readerDone) { raiseExit(); return false; }
        if (!got) {
            fail("the WiNRADiO G315 did not answer within " + std::to_string(waitMs) + " ms; its helper was stopped", "command");
            lock.unlock();
            killHelper();
        }
        return false;
    }

    void teardown() {
        if (process != nullptr && helperAlive()) { ::TerminateProcess(process, 1); }
        if (pipeIn != INVALID_HANDLE_VALUE) { ::CancelIoEx(pipeIn, nullptr); }
        if (pipeOut != INVALID_HANDLE_VALUE) { ::CancelIoEx(pipeOut, nullptr); }
        if (reader.joinable()) { reader.join(); }
        if (pipeIn != INVALID_HANDLE_VALUE) { ::CloseHandle(pipeIn); pipeIn = INVALID_HANDLE_VALUE; }
        if (pipeOut != INVALID_HANDLE_VALUE) { ::CloseHandle(pipeOut); pipeOut = INVALID_HANDLE_VALUE; }
        if (process != nullptr) { ::CloseHandle(process); process = nullptr; }
        if (job != nullptr) { ::CloseHandle(job); job = nullptr; }
    }
};

G315Source::G315Source() : p_(std::make_unique<Impl>()) { p_->ring.assign(1u << 18, {}); }
G315Source::~G315Source() { closeDevice(); }

bool G315Source::open(const std::string& args) {
    Impl& I = *p_;
    {
        std::lock_guard<std::mutex> lock(I.m);
        if (I.opened) { return true; }
        if (I.failed()) { return false; }
    }
    I.index = std::clamp(argInt(args, "index", 0), 0, 255);
    I.swap = argInt(args, "swap", 0) != 0;
    I.invertArg = argInt(args, "invert", -1);
    I.offsetArg = argInt(args, "offset", INT32_MIN);
    I.mono = argInt(args, "mono", 0);
    I.rateArg = argInt(args, "rate", 0);
    I.timeoutMs = std::clamp(argInt(args, "timeout", 10000), 500, 60000);
    I.silenceMs = std::clamp(argInt(args, "silence", 5000), 500, 60000);
    const std::string libArg = argValue(args, "lib");
    I.dllPath = findDll(libArg);
    if (I.dllPath.empty()) {
        std::lock_guard<std::mutex> lock(I.m);
        I.fail(libArg.empty() ? "WRG315API.dll was not found in the WiNRADiO program folders or on the PATH; install the WiNRADiO G315 software, "
                                "or give its folder as lib=<folder> in the source arguments"
                              : "WRG315API.dll was not found in the folder given as lib=; check the folder of the WiNRADiO G315 program",
               "opening");
        return false;
    }
    const std::string helperArg = argValue(args, "helper");
    I.helperPath = helperArg.empty() ? defaultHelperPath() : helperArg;
    if (!existsFile(core::fsPathFromUtf8(I.helperPath))) {
        std::lock_guard<std::mutex> lock(I.m);
        I.fail("g315_helper32.exe (the 32-bit helper this source needs) is not installed beside FoxSDR", "opening");
        return false;
    }
    std::random_device rd;
    wchar_t name[160];
    std::swprintf(name, 160, L"\\\\.\\pipe\\foxsdr-g315-%lu-%08x%08x", ::GetCurrentProcessId(), rd(), rd());
    const std::wstring base = name;
    const DWORD pmode = PIPE_TYPE_BYTE | PIPE_READMODE_BYTE | PIPE_WAIT | PIPE_REJECT_REMOTE_CLIENTS;
    I.pipeOut = ::CreateNamedPipeW((base + L"-c").c_str(), PIPE_ACCESS_OUTBOUND | FILE_FLAG_FIRST_PIPE_INSTANCE, pmode, 1, 1u << 16, 1u << 16, 0, nullptr);
    I.pipeIn = ::CreateNamedPipeW((base + L"-d").c_str(), PIPE_ACCESS_INBOUND | FILE_FLAG_FIRST_PIPE_INSTANCE, pmode, 1, 1u << 16, 1u << 20, 0, nullptr);
    if (I.pipeIn == INVALID_HANDLE_VALUE || I.pipeOut == INVALID_HANDLE_VALUE) {
        std::lock_guard<std::mutex> lock(I.m);
        I.fail("the pipe to the G315 helper could not be created", "opening");
        I.teardown();
        return false;
    }
    I.job = ::CreateJobObjectW(nullptr, nullptr);
    if (I.job != nullptr) {
        JOBOBJECT_EXTENDED_LIMIT_INFORMATION li{};
        li.BasicLimitInformation.LimitFlags = JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE;
        ::SetInformationJobObject(I.job, JobObjectExtendedLimitInformation, &li, sizeof li);
    }
    std::wstring cmd = L"\"" + wideOf(I.helperPath) + L"\" --pipe " + name + L" --dll \"" + wideOf(I.dllPath) + L"\"";
    STARTUPINFOW si{};
    si.cb = sizeof si;
    PROCESS_INFORMATION pi{};
    if (!::CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_SUSPENDED | CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) {
        std::lock_guard<std::mutex> lock(I.m);
        I.fail("the G315 helper process could not be started (Windows error " + std::to_string(::GetLastError()) + ")", "opening");
        I.teardown();
        return false;
    }
    I.process = pi.hProcess;
    if (I.job != nullptr) { ::AssignProcessToJobObject(I.job, pi.hProcess); }
    ::ResumeThread(pi.hThread);
    ::CloseHandle(pi.hThread);

    std::atomic<int> connected{-1};
    std::thread connector([&] {
        BOOL ok = ::ConnectNamedPipe(I.pipeOut, nullptr);
        if (ok || ::GetLastError() == ERROR_PIPE_CONNECTED) {
            ok = ::ConnectNamedPipe(I.pipeIn, nullptr);
            connected = (ok || ::GetLastError() == ERROR_PIPE_CONNECTED) ? 1 : 0;
        } else {
            connected = 0;
        }
    });
    const auto deadline = Clock::now() + std::chrono::milliseconds(I.timeoutMs);
    while (connected.load() < 0 && Clock::now() < deadline && I.helperAlive()) { std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
    if (connected.load() < 0) { ::CancelSynchronousIo(connector.native_handle()); }
    connector.join();
    if (connected.load() != 1) {
        std::lock_guard<std::mutex> lock(I.m);
        I.fail("the G315 helper process did not connect", "opening");
        I.teardown();
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(I.m);
        I.windowStart = I.lastData = Clock::now();
    }
    I.reader = std::thread([&I] { I.readerLoop(); });

    std::vector<std::uint8_t> payload, reply;
    g::put32(payload, static_cast<std::uint32_t>(I.index));
    if (!I.call(g::Msg::Open, payload, I.timeoutMs, reply)) { I.teardown(); return false; }
    g::OpenReply orp;
    if (!g::decodeOpenReply(reply.data(), reply.size(), orp)) {
        { std::lock_guard<std::mutex> lock(I.m); I.fail("the G315 helper's answer to the open call was malformed", "opening"); }
        I.teardown();
        return false;
    }
    if (orp.result != 1) {
        std::lock_guard<std::mutex> lock(I.m);
        I.fail(orp.detail.empty() ? "the WiNRADiO G315 could not be opened (is it plugged in, and is the WiNRADiO program closed?)"
                                  : orp.detail,
               "opening");
        I.teardown();
        return false;
    }
    double centre;
    double gainValues[3];
    {
        std::lock_guard<std::mutex> lock(I.m);
        I.inverted = orp.inverted;
        I.if2Hz = orp.if2Hz;
        I.st.inverted = orp.inverted;
        I.st.if2Hz = orp.if2Hz;
        I.opened = true;
        centre = I.centerHz;
        gainValues[0] = I.atten;
        gainValues[1] = I.preamp;
        gainValues[2] = I.ifGain;
    }
    // The receiver powers up wherever it was left; tune it to the centre this source already reports (set before open, or the 7.1 MHz
    // default) and apply any gains chosen before open, so the spectrum label and the hardware agree from the first sample.
    {
        std::vector<std::uint8_t> tune;
        g::put32(tune, static_cast<std::uint32_t>(std::llround(centre)));
        g::SimpleReply sr;
        if (!I.call(g::Msg::SetFreq, tune, I.timeoutMs, reply) || !g::decodeSimpleReply(reply.data(), reply.size(), sr) || sr.result != 1) {
            { std::lock_guard<std::mutex> lock(I.m); if (!I.failed()) { I.fail("the WiNRADiO G315 refused its opening frequency", "opening"); } I.opened = false; }
            I.teardown();
            return false;
        }
        if (sr.extra >= 0) {
            std::lock_guard<std::mutex> lock(I.m);
            I.inverted = sr.extra;
            I.st.inverted = sr.extra;
        }
        const std::uint8_t which[3] = {g::kGainAtten, g::kGainPreamp, g::kGainIf};
        for (int i = 0; i < 3; ++i) {
            std::vector<std::uint8_t> gp;
            gp.push_back(which[i]);
            g::put32(gp, static_cast<std::uint32_t>(static_cast<std::int32_t>(gainValues[i])));
            if (!I.call(g::Msg::SetGain, gp, I.timeoutMs, reply)) { break; }  // a refused gain is not fatal; the panel can set it again
        }
    }
    // Learn the stream's real rate before returning, so the engine sizes its chain from the truth and not from a guess. The stream is already
    // running; samples before start() are counted and dropped.
    std::unique_lock<std::mutex> lock(I.m);
    const bool gotRate = I.cv.wait_for(lock, std::chrono::milliseconds(I.timeoutMs), [&] { return I.rateHz != 0 || I.readerDone || I.failed(); });
    if (!gotRate || I.rateHz == 0) {
        if (!I.failed()) { I.fail("the WiNRADiO G315 opened but its IF stream delivered nothing", "opening"); }
        lock.unlock();
        I.teardown();
        std::lock_guard<std::mutex> lock2(I.m);
        I.opened = false;
        return false;
    }
    return true;
}

void G315Source::closeDevice() {
    Impl& I = *p_;
    if (I.process == nullptr && !I.reader.joinable()) { return; }
    std::vector<std::uint8_t> reply;
    {
        std::lock_guard<std::mutex> lock(I.m);
        I.started = false;
        I.closing = true;
    }
    if (I.helperAlive()) {
        bool failed;
        { std::lock_guard<std::mutex> lock(I.m); failed = I.failed(); }
        if (!failed) { I.call(g::Msg::Close, {}, 2000, reply); }
        std::lock_guard<std::mutex> wl(I.writeMutex);
        const auto q = g::frame(g::Msg::Quit);
        DWORD w = 0;
        ::WriteFile(I.pipeOut, q.data(), static_cast<DWORD>(q.size()), &w, nullptr);
        ::WaitForSingleObject(I.process, 1000);
    }
    I.killedByUs = true;
    I.teardown();
    std::lock_guard<std::mutex> lock(I.m);
    I.opened = false;
}

bool G315Source::isOpen() const { std::lock_guard<std::mutex> lock(p_->m); return p_->opened && !p_->failed(); }

bool G315Source::start() {
    Impl& I = *p_;
    if (!isOpen()) { return false; }
    std::lock_guard<std::mutex> lock(I.m);
    if (I.started) { return true; }
    I.head = I.count = 0;
    I.windowStart = I.lastData = Clock::now();
    I.windowPairs = 0;
    I.started = true;
    return true;
}
void G315Source::stop() {
    std::lock_guard<std::mutex> lock(p_->m);
    p_->started = false;
    p_->head = p_->count = 0;
}
bool G315Source::running() const { std::lock_guard<std::mutex> lock(p_->m); return p_->started && !p_->failed(); }

std::size_t G315Source::read(std::complex<float>* dst, std::size_t n) {
    Impl& I = *p_;
    std::lock_guard<std::mutex> lock(I.m);
    if (I.started && !I.failed() && I.count == 0 && Clock::now() - I.lastData > std::chrono::milliseconds(I.silenceMs)) {
        I.fail("the WiNRADiO G315 has delivered no samples for " + std::to_string(I.silenceMs) + " ms (unplugged?)", "streaming");
    }
    if (I.failed()) {
        if (I.process != nullptr && I.helperAlive()) {
            ::TerminateProcess(I.process, 1);
            ::WaitForSingleObject(I.process, 3000);
            I.killedByUs = true;
        }
        return 0;
    }
    const std::size_t take = std::min(n, I.count);
    for (std::size_t i = 0; i < take; ++i) { dst[i] = I.ring[(I.head + i) % I.ring.size()]; }
    I.head = (I.head + take) % I.ring.size();
    I.count -= take;
    return take;
}
bool G315Source::faulted() const { std::lock_guard<std::mutex> lock(p_->m); return p_->failed(); }
const char* G315Source::lastError() const {
    // The engine reads this from the thread that saw faulted(); the string is only ever set under m and never cleared, so returning its
    // storage is the same bargain the other bridges make. A thread-local copy keeps it exact.
    thread_local std::string copy;
    std::lock_guard<std::mutex> lock(p_->m);
    copy = p_->error;
    return copy.c_str();
}

double G315Source::sampleRateHz() const {
    std::lock_guard<std::mutex> lock(p_->m);
    return p_->rateHz != 0 ? static_cast<double>(p_->rateHz) : 48000.0;
}
bool G315Source::setSampleRateHz(double hz) {
    // The rate is the receiver stream's own; there is nothing to set. Accept the readback, refuse a different rate with the reason, so the
    // panel shows the truth instead of a coerced number.
    if (std::fabs(hz - sampleRateHz()) < 1.0) { return true; }
    std::lock_guard<std::mutex> lock(p_->m);
    if (p_->error.empty()) { /* a rate refusal is not a device fault: keep it out of the latched error */ }
    return false;
}
double G315Source::centerFrequencyHz() const { std::lock_guard<std::mutex> lock(p_->m); return p_->centerHz; }
bool G315Source::setCenterFrequencyHz(double hz) {
    Impl& I = *p_;
    if (hz < g::kMinFreqHz || hz > g::kMaxFreqHz) { return false; }
    {
        std::lock_guard<std::mutex> lock(I.m);
        if (std::fabs(hz - I.centerHz) < 0.5 && I.opened) { return true; }
        I.centerHz = hz;
        if (!I.opened) { return true; }  // applied when the helper opens (it tunes to its own start; the engine retunes after open)
    }
    std::vector<std::uint8_t> payload, reply;
    g::put32(payload, static_cast<std::uint32_t>(std::llround(hz)));
    if (!I.call(g::Msg::SetFreq, payload, I.timeoutMs, reply)) { return false; }
    g::SimpleReply sr;
    if (!g::decodeSimpleReply(reply.data(), reply.size(), sr) || sr.result != 1) { return false; }
    std::lock_guard<std::mutex> lock(I.m);
    if (sr.extra >= 0) { I.inverted = sr.extra; I.st.inverted = sr.extra; }
    return true;
}

std::vector<GainInfo> G315Source::gains() const {
    return {{"ATT", 0.0, 1.0, 1.0, GainUnit::Steps}, {"PREAMP", 0.0, 1.0, 1.0, GainUnit::Steps}, {"IF", 0.0, 100.0, 1.0, GainUnit::Steps}};
}
bool G315Source::setGainDb(const std::string& name, double db) {
    Impl& I = *p_;
    std::uint8_t which;
    double value;
    if (name == "ATT") { which = g::kGainAtten; value = db >= 0.5 ? 1.0 : 0.0; }
    else if (name == "PREAMP") { which = g::kGainPreamp; value = db >= 0.5 ? 1.0 : 0.0; }
    else if (name == "IF") { which = g::kGainIf; value = std::clamp(std::round(db), 0.0, 100.0); }
    else { return false; }
    {
        std::lock_guard<std::mutex> lock(I.m);
        if (which == g::kGainAtten) { I.atten = value; }
        if (which == g::kGainPreamp) { I.preamp = value; }
        if (which == g::kGainIf) { I.ifGain = value; }
        if (!I.opened) { return true; }
    }
    std::vector<std::uint8_t> payload, reply;
    payload.push_back(which);
    g::put32(payload, static_cast<std::uint32_t>(static_cast<std::int32_t>(value)));
    if (!I.call(g::Msg::SetGain, payload, I.timeoutMs, reply)) { return false; }
    g::SimpleReply sr;
    return g::decodeSimpleReply(reply.data(), reply.size(), sr) && sr.result == 1;
}
double G315Source::gainDb(const std::string& name) const {
    std::lock_guard<std::mutex> lock(p_->m);
    if (name == "ATT") { return p_->atten; }
    if (name == "PREAMP") { return p_->preamp; }
    if (name == "IF") { return p_->ifGain; }
    return 0.0;
}
std::vector<double> G315Source::supportedSampleRatesHz() const { return {sampleRateHz()}; }
bool G315Source::frequencyRangeHz(double& loHz, double& hiHz) const {
    loHz = g::kMinFreqHz;
    hiHz = g::kMaxFreqHz;
    return true;
}
bool G315Source::deviceDead() const { return faulted(); }
std::string G315Source::faultedWhile() const {
    std::lock_guard<std::mutex> lock(p_->m);
    return p_->faultWhile;
}
G315Stats G315Source::stats() const {
    std::lock_guard<std::mutex> lock(p_->m);
    return p_->st;
}

#else  // not Windows: the maker's library and the helper are Windows programs

struct G315Source::Impl {
    std::string error = "the WiNRADiO G315 source needs Windows (the maker's library is a Windows DLL)";
    double centerHz = 7100000.0;
};
G315Source::G315Source() : p_(std::make_unique<Impl>()) {}
G315Source::~G315Source() = default;
bool G315Source::open(const std::string&) { return false; }
void G315Source::closeDevice() {}
bool G315Source::isOpen() const { return false; }
bool G315Source::start() { return false; }
void G315Source::stop() {}
bool G315Source::running() const { return false; }
std::size_t G315Source::read(std::complex<float>*, std::size_t) { return 0; }
bool G315Source::faulted() const { return true; }
const char* G315Source::lastError() const { return p_->error.c_str(); }
double G315Source::sampleRateHz() const { return 48000.0; }
bool G315Source::setSampleRateHz(double) { return false; }
double G315Source::centerFrequencyHz() const { return p_->centerHz; }
bool G315Source::setCenterFrequencyHz(double hz) { p_->centerHz = hz; return true; }
std::vector<GainInfo> G315Source::gains() const {
    return {{"ATT", 0.0, 1.0, 1.0, GainUnit::Steps}, {"PREAMP", 0.0, 1.0, 1.0, GainUnit::Steps}, {"IF", 0.0, 100.0, 1.0, GainUnit::Steps}};
}
bool G315Source::setGainDb(const std::string&, double) { return false; }
double G315Source::gainDb(const std::string&) const { return 0.0; }
std::vector<double> G315Source::supportedSampleRatesHz() const { return {48000.0}; }
bool G315Source::frequencyRangeHz(double& loHz, double& hiHz) const { loHz = g::kMinFreqHz; hiHz = g::kMaxFreqHz; return true; }
bool G315Source::deviceDead() const { return true; }
std::string G315Source::faultedWhile() const { return "opening"; }
G315Stats G315Source::stats() const { return {}; }

#endif

}  // namespace cascade::source

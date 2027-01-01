// g315_source.hpp - WiNRADiO WR-G315 receivers (G315e USB / G315i PCI) through the maker's own 32-bit library, WRG315API.DLL, which the USER
// has installed with the WiNRADiO software. FoxSDR never loads that library: a 32-bit helper process (tools/g315_helper, shipped beside this
// program as g315_helper32.exe) loads it and forwards the IF stream over a named pipe (source/g315_protocol.hpp) - the ExtIO helper's pattern,
// because a 32-bit file cannot be loaded into this 64-bit program.
//
// THE RECEIVER IS NARROW, AND THE SOURCE SAYS SO. A dual-conversion superheterodyne with a 20 kHz roofing filter and at most 15 kHz of IF
// bandwidth: what arrives is a slice of about that width around the tuned frequency, at whatever rate the stream callback reports. The helper
// sets the receiver transparent (widest IF, DSB, no notch/noise blanker, soft AGC off, volume 0) and FoxSDR demodulates from the stream, so
// every mode FoxSDR has works on the slice. Tuning moves the receiver itself; there is no wide span to move a VFO inside.
//
// ARGS ("key=value,key=value"): lib=<folder or file> (where WRG315API.dll is; default: the usual WiNRADiO install folders, then the PATH),
// helper=<file> (default: g315_helper32.exe beside this program), index=<n> (0 = next available receiver, the default), swap=1 (exchange I and
// Q, if the stream proves Q-first), invert=0|1 (force spectrum-inversion correction; default: follow the receiver's IsSpectrumInverted),
// timeout=<ms> (default 10000), silence=<ms> (default 5000).
//
// GAINS: "ATT" and "PREAMP" as 0/1 steps, "IF" as 0..100 steps - the receiver's own units, not decibels (GainUnit::Steps).
//
// UNVERIFIED ON HARDWARE (no G315 on the desk): the stream's exact format. The SDK document does not state the sample order or the stream's
// centre; interleaved I/Q centred on the tuned frequency is assumed, with swap=/invert= as the remedies if a real receiver disagrees (a mirrored
// spectrum with LSB and USB exchanged is the symptom).
//
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
#ifndef CASCADE_SOURCE_G315_SOURCE_HPP
#define CASCADE_SOURCE_G315_SOURCE_HPP

#include <memory>
#include <string>
#include <vector>

#include "source/device_source.hpp"

namespace cascade::source {

struct G315Stats {
    std::uint64_t pairsReceived = 0;
    std::uint64_t pairsDropped = 0;
    std::uint32_t helperDropped = 0;
    std::uint32_t sampleRateHz = 0;
    std::int32_t if2Hz = 0;
    std::int32_t inverted = -1;
};

class G315Source : public DeviceSource {
public:
    G315Source();
    ~G315Source() override;
    G315Source(const G315Source&) = delete;
    G315Source& operator=(const G315Source&) = delete;

    const char* driverKey() const override { return "g315"; }
    bool open(const std::string& args) override;
    void closeDevice() override;
    bool isOpen() const override;

    bool start() override;
    void stop() override;
    bool running() const override;
    bool selfPaced() const override { return true; }
    std::size_t read(std::complex<float>* dst, std::size_t n) override;
    bool faulted() const override;
    const char* name() const override { return "WiNRADiO G315"; }
    const char* lastError() const override;

    double sampleRateHz() const override;
    bool setSampleRateHz(double hz) override;
    double centerFrequencyHz() const override;
    bool setCenterFrequencyHz(double hz) override;

    std::vector<GainInfo> gains() const override;
    bool setGainDb(const std::string& name, double db) override;
    double gainDb(const std::string& name) const override;
    bool autoGainSupported() const override { return false; }
    bool setAutoGain(bool) override { return false; }
    bool autoGain() const override { return false; }
    std::vector<std::string> antennas() const override { return {"RF"}; }
    bool setAntenna(const std::string& name) override { return name == "RF"; }
    std::string antenna() const override { return "RF"; }
    std::vector<double> supportedSampleRatesHz() const override;
    bool frequencyRangeHz(double& loHz, double& hiHz) const override;
    bool deviceDead() const override;
    std::string faultedWhile() const override;

    G315Stats stats() const;

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}  // namespace cascade::source

#endif  // CASCADE_SOURCE_G315_SOURCE_HPP

#pragma once

#include <jack/jack.h>

#include <atomic>
#include <chrono>
#include <deque>

#include "AudioDevice.h"

namespace livewdf::io {

/// JACK client; PipeWire serves the same API. The server owns the rate and block
/// size, and changing them would hit every other client, so requests for them
/// are ignored.
class JackDevice final : public AudioDevice {
public:
    ~JackDevice() override { close(); }

    void open(const StreamConfig& request, AudioCallback& callback) override;
    void start() override;
    void stop() override;

    DeviceState state() const override;
    StreamConfig stream() const override;
    std::uint64_t xruns() const override { return xruns_.load(std::memory_order_relaxed); }
    std::uint64_t backendXruns() const override { return serverXruns_.load(std::memory_order_relaxed); }

    std::vector<std::string> availablePorts(PortKind kind) const override;
    bool connect(PortKind kind, std::uint32_t channel, const std::string& port) override;

private:
    using Clock = std::chrono::steady_clock;

    struct Channel {
        jack_port_t* port;
        std::vector<float> faded;
        std::atomic<std::uint32_t> framesSinceLinked{0};
    };

    void close();
    void prepare();
    jack_port_t* registerPort(const std::string& name, const char* type, unsigned long flags);
    bool fading(const Channel& channel) const noexcept;
    void fade(Channel& channel, const float* from, float* to, jack_nframes_t frames) noexcept;
    void process(jack_nframes_t frames) noexcept;

    jack_client_t* client_ = nullptr;
    AudioCallback* callback_ = nullptr;
    std::deque<Channel> inputChannels_, outputChannels_;
    jack_port_t* midiPort_ = nullptr;
    std::vector<const float*> inputs_;
    std::vector<float*> outputs_;
    std::vector<MidiEvent> midi_;
    std::atomic<std::uint32_t> sampleRate_{0}, blockSize_{0};
    std::atomic<std::uint64_t> xruns_{0}, serverXruns_{0};
    std::atomic<Clock::time_point> lastCycle_{};
    std::atomic<bool> lost_{false};
    bool active_ = false;

    // Held by prepare() or process(). process() never waits for it: that cycle is silent.
    std::atomic_flag callbackInUse_;
    std::uint32_t preparedFrames_ = 0;
};

}  // namespace livewdf::io

#pragma once

#include <jack/jack.h>

#include <atomic>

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

    bool running() const override { return running_; }
    StreamConfig stream() const override;
    std::uint64_t xruns() const override { return xruns_.load(std::memory_order_relaxed); }

    std::vector<std::string> availablePorts(PortKind kind) const override;
    bool connect(PortKind kind, std::uint32_t channel, const std::string& port) override;

private:
    void close();
    jack_port_t* registerPort(const std::string& name, const char* type, unsigned long flags);
    void process(jack_nframes_t frames) noexcept;

    jack_client_t* client_ = nullptr;
    AudioCallback* callback_ = nullptr;
    std::vector<jack_port_t*> inputPorts_, outputPorts_;
    jack_port_t* midiPort_ = nullptr;
    std::vector<const float*> inputs_;
    std::vector<float*> outputs_;
    std::vector<MidiEvent> midi_;
    std::atomic<std::uint32_t> sampleRate_{0}, blockSize_{0};
    std::atomic<std::uint64_t> xruns_{0};
    std::atomic<bool> running_{false};
};

}  // namespace livewdf::io

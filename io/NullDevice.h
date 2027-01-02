#pragma once

#include <atomic>
#include <thread>

#include "AudioDevice.h"

namespace livewdf::io {

/// Silence in, output discarded, one block per block period from its own thread.
class NullDevice final : public AudioDevice {
public:
    struct ScriptedMidi {
        std::uint64_t frame;  ///< counted from start()
        std::vector<std::uint8_t> bytes;
    };

    explicit NullDevice(std::vector<ScriptedMidi> midi = {});

    void open(const StreamConfig& request, AudioCallback& callback) override;
    void start() override;
    void stop() override;

    DeviceState state() const override { return thread_.joinable() ? DeviceState::running : DeviceState::stopped; }
    StreamConfig stream() const override { return stream_; }
    std::uint64_t xruns() const override { return xruns_.load(std::memory_order_relaxed); }
    std::uint64_t backendXruns() const override { return lateBlocks_.load(std::memory_order_relaxed); }

    std::vector<std::string> availablePorts(PortKind) const override { return {}; }
    bool connect(PortKind, std::uint32_t, const std::string&) override { return false; }

private:
    void run(std::stop_token stopping);

    std::vector<ScriptedMidi> midi_;
    StreamConfig stream_;
    AudioCallback* callback_ = nullptr;
    std::vector<float> silence_, discarded_;
    std::vector<const float*> inputs_;
    std::vector<float*> outputs_;
    std::vector<MidiEvent> blockMidi_;
    std::atomic<std::uint64_t> xruns_{0}, lateBlocks_{0};
    std::jthread thread_;  // last, so it has stopped before the buffers go
};

}  // namespace livewdf::io

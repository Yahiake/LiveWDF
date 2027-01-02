#pragma once

// Sound and MIDI input/output, free of any GUI toolkit.
//
// An AudioDevice calls an AudioCallback from its audio thread. process() must
// not allocate, lock or wait, and the devices hold themselves to the same rule
// around it.

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace livewdf::io {

struct MidiEvent {
    std::uint32_t frame;                  ///< offset into the current block
    std::span<const std::uint8_t> bytes;  ///< valid only during process()
};

struct StreamConfig {
    std::uint32_t sampleRate = 48000;
    std::uint32_t blockSize = 128;
    std::uint32_t inputs = 1;
    std::uint32_t outputs = 2;
};

class AudioCallback {
public:
    virtual ~AudioCallback() = default;

    /// Never runs alongside process(). Called before the first block and again,
    /// possibly from a backend's own thread, when the sound server changes its
    /// rate or block size; may allocate.
    virtual void prepare(const StreamConfig& stream) = 0;

    /// Outputs arrive uninitialised, so every sample has to be written.
    virtual void process(const float* const* inputs, float* const* outputs, std::uint32_t frames,
                         std::span<const MidiEvent> midi) noexcept = 0;
};

enum class PortKind { audioInput, audioOutput, midiInput };

enum class DeviceState {
    stopped,
    running,
    stalled,  ///< no block for two seconds; running again once blocks return
    lost,     ///< the sound server went away; only open() gets past this
};

/// Everything here belongs to one control thread, never to a callback.
class AudioDevice {
public:
    virtual ~AudioDevice() = default;

    /// Throws std::runtime_error with a readable reason. Rate and block size are
    /// requests; stream() tells what the device really runs at.
    virtual void open(const StreamConfig& request, AudioCallback& callback) = 0;
    /// Ports start unconnected, also after a stop().
    virtual void start() = 0;
    virtual void stop() = 0;

    virtual DeviceState state() const = 0;
    virtual StreamConfig stream() const = 0;

    /// Blocks whose process() took longer than the block lasts, since start().
    virtual std::uint64_t xruns() const = 0;
    /// What the backend itself reports, which also covers other clients and late wake-ups.
    virtual std::uint64_t backendXruns() const = 0;

    /// Ports elsewhere that our input, output or MIDI port can be connected to.
    virtual std::vector<std::string> availablePorts(PortKind kind) const = 0;

    /// Replaces the channel's current connection; an empty name only disconnects.
    /// The device has to be started.
    virtual bool connect(PortKind kind, std::uint32_t channel, const std::string& port) = 0;
};

/// The backends in this build, preferred one first.
std::vector<std::string> backendNames();

/// Throws std::runtime_error for a name that is not in backendNames().
std::unique_ptr<AudioDevice> makeDevice(std::string_view backend);

}  // namespace livewdf::io

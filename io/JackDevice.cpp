#include "JackDevice.h"

#include <jack/midiport.h>

#include <algorithm>
#include <stdexcept>
#include <thread>
#include <utility>

namespace livewdf::io {

namespace {
constexpr std::size_t maxMidiEventsPerBlock = 4096;

JackDevice& self(void* device) {
    return *static_cast<JackDevice*>(device);
}
}  // namespace

void JackDevice::open(const StreamConfig& request, AudioCallback& callback) {
    close();
    callback_ = &callback;
    lost_ = false;
    callbackInUse_.clear();
    client_ = jack_client_open("LiveWDF", JackNoStartServer, nullptr);
    if (client_ == nullptr)
        throw std::runtime_error("No JACK or PipeWire server is reachable");

    sampleRate_ = jack_get_sample_rate(client_);
    blockSize_ = jack_get_buffer_size(client_);
    for (std::uint32_t i = 0; i < request.inputs; ++i)
        inputChannels_.emplace_back(registerPort("in_" + std::to_string(i + 1), JACK_DEFAULT_AUDIO_TYPE, JackPortIsInput));
    for (std::uint32_t i = 0; i < request.outputs; ++i)
        outputChannels_.emplace_back(registerPort("out_" + std::to_string(i + 1), JACK_DEFAULT_AUDIO_TYPE, JackPortIsOutput));
    midiPort_ = registerPort("midi_in", JACK_DEFAULT_MIDI_TYPE, JackPortIsInput);
    inputs_.resize(request.inputs);
    outputs_.resize(request.outputs);
    midi_.reserve(maxMidiEventsPerBlock);

    jack_set_process_callback(client_, [](jack_nframes_t frames, void* device) {
        self(device).process(frames);
        return 0;
    }, this);
    jack_set_buffer_size_callback(client_, [](jack_nframes_t frames, void* device) {
        auto& jack = self(device);
        if (jack.blockSize_.exchange(frames) != frames)
            jack.prepare();
        return 0;
    }, this);
    jack_set_sample_rate_callback(client_, [](jack_nframes_t rate, void* device) {
        auto& jack = self(device);
        if (jack.sampleRate_.exchange(rate) != rate)
            jack.prepare();
        return 0;
    }, this);
    jack_set_xrun_callback(client_, [](void* device) {
        self(device).serverXruns_.fetch_add(1, std::memory_order_relaxed);
        return 0;
    }, this);
    jack_on_shutdown(client_, [](void* device) { self(device).lost_ = true; }, this);
}

jack_port_t* JackDevice::registerPort(const std::string& name, const char* type, unsigned long flags) {
    auto* port = jack_port_register(client_, name.c_str(), type, flags, 0);
    if (port == nullptr)
        throw std::runtime_error("JACK refused the port " + name);
    return port;
}

void JackDevice::prepare() {
    while (callbackInUse_.test_and_set(std::memory_order_acquire))
        std::this_thread::sleep_for(std::chrono::microseconds(100));
    const auto now = stream();
    for (auto& channel : inputChannels_)
        channel.faded.resize(now.blockSize);
    preparedFrames_ = now.blockSize;
    callback_->prepare(now);
    callbackInUse_.clear(std::memory_order_release);
}

void JackDevice::start() {
    stop();
    xruns_ = serverXruns_ = 0;
    prepare();
    lastCycle_ = Clock::now();
    if (lost_ || jack_activate(client_) != 0)
        throw std::runtime_error("JACK refused to start the client");
    active_ = true;
}

void JackDevice::stop() {
    // A lost server can't answer, and waiting for it could take forever.
    if (active_ && !lost_)
        jack_deactivate(client_);
    active_ = false;
}

DeviceState JackDevice::state() const {
    if (lost_)
        return DeviceState::lost;
    if (!active_)
        return DeviceState::stopped;
    return Clock::now() - lastCycle_.load() > std::chrono::seconds(2) ? DeviceState::stalled : DeviceState::running;
}

void JackDevice::close() {
    stop();
    if (client_ != nullptr)
        jack_client_close(client_);
    client_ = nullptr;
    inputChannels_.clear();
    outputChannels_.clear();
}

StreamConfig JackDevice::stream() const {
    return {sampleRate_, blockSize_, std::uint32_t(inputChannels_.size()), std::uint32_t(outputChannels_.size())};
}

std::vector<std::string> JackDevice::availablePorts(PortKind kind) const {
    const char* type = kind == PortKind::midiInput ? JACK_DEFAULT_MIDI_TYPE : JACK_DEFAULT_AUDIO_TYPE;
    const auto flags = kind == PortKind::audioOutput ? JackPortIsInput : JackPortIsOutput;
    std::vector<std::string> names;
    if (lost_)
        return names;
    if (const char** ports = jack_get_ports(client_, nullptr, type, flags)) {
        for (auto port = ports; *port != nullptr; ++port)
            if (const auto* found = jack_port_by_name(client_, *port); found && !jack_port_is_mine(client_, found))
                names.emplace_back(*port);
        jack_free(ports);
    }
    return names;
}

bool JackDevice::connect(PortKind kind, std::uint32_t channel, const std::string& port) {
    if (lost_)
        return false;
    Channel* audio = kind == PortKind::midiInput    ? nullptr
                     : kind == PortKind::audioInput ? &inputChannels_.at(channel)
                                                    : &outputChannels_.at(channel);
    jack_port_t* ours = audio ? audio->port : midiPort_;
    jack_port_disconnect(client_, ours);
    if (port.empty())
        return true;
    const char* source = port.c_str();
    const char* destination = jack_port_name(ours);
    if (kind == PortKind::audioOutput)
        std::swap(source, destination);
    // Silent while connecting, and then the fade counts from the finished link.
    if (audio)
        audio->framesSinceLinked = 0;
    const bool connected = jack_connect(client_, source, destination) == 0;
    if (audio)
        audio->framesSinceLinked = 0;
    return connected;
}

bool JackDevice::fading(const Channel& channel) const noexcept {
    return channel.framesSinceLinked.load(std::memory_order_relaxed) < sampleRate_ / 4;
}

/// A new link is reported before the far side delivers, so an eighth of a second
/// stays silent and the next one fades in.
void JackDevice::fade(Channel& channel, const float* from, float* to, jack_nframes_t frames) noexcept {
    const auto start = channel.framesSinceLinked.fetch_add(frames, std::memory_order_relaxed);
    const float eighth = float(sampleRate_) / 8.0f;
    for (jack_nframes_t i = 0; i < frames; ++i)
        to[i] = from[i] * std::clamp(float(start + i) / eighth - 1.0f, 0.0f, 1.0f);
}

void JackDevice::process(jack_nframes_t frames) noexcept {
    const auto began = Clock::now();
    lastCycle_.store(began, std::memory_order_relaxed);
    for (std::size_t i = 0; i < outputs_.size(); ++i)
        outputs_[i] = static_cast<float*>(jack_port_get_buffer(outputChannels_[i].port, frames));

    const bool free = !callbackInUse_.test_and_set(std::memory_order_acquire);
    if (!free || frames > preparedFrames_) {
        for (auto* output : outputs_)
            std::fill_n(output, frames, 0.0f);
        if (free)
            callbackInUse_.clear(std::memory_order_release);
        return;
    }

    for (std::size_t i = 0; i < inputs_.size(); ++i) {
        auto& channel = inputChannels_[i];
        inputs_[i] = static_cast<const float*>(jack_port_get_buffer(channel.port, frames));
        if (fading(channel)) {
            fade(channel, inputs_[i], channel.faded.data(), frames);
            inputs_[i] = channel.faded.data();
        }
    }

    void* midiBuffer = jack_port_get_buffer(midiPort_, frames);
    const auto count = std::min<std::size_t>(jack_midi_get_event_count(midiBuffer), maxMidiEventsPerBlock);
    midi_.clear();
    for (std::uint32_t i = 0; i < count; ++i)
        if (jack_midi_event_t event; jack_midi_event_get(&event, midiBuffer, i) == 0)
            midi_.push_back({event.time, {event.buffer, event.size}});

    callback_->process(inputs_.data(), outputs_.data(), frames, midi_);
    callbackInUse_.clear(std::memory_order_release);

    for (std::size_t i = 0; i < outputs_.size(); ++i)
        if (fading(outputChannels_[i]))
            fade(outputChannels_[i], outputs_[i], outputs_[i], frames);

    if (Clock::now() - began > std::chrono::duration<double>(double(frames) / sampleRate_))
        xruns_.fetch_add(1, std::memory_order_relaxed);
}

}  // namespace livewdf::io

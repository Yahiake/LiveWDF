#include "JackDevice.h"

#include <jack/midiport.h>

#include <algorithm>
#include <stdexcept>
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
    client_ = jack_client_open("LiveWDF", JackNoStartServer, nullptr);
    if (client_ == nullptr)
        throw std::runtime_error("No JACK or PipeWire server is reachable");

    sampleRate_ = jack_get_sample_rate(client_);
    blockSize_ = jack_get_buffer_size(client_);
    for (std::uint32_t i = 0; i < request.inputs; ++i)
        inputPorts_.push_back(registerPort("in_" + std::to_string(i + 1), JACK_DEFAULT_AUDIO_TYPE, JackPortIsInput));
    for (std::uint32_t i = 0; i < request.outputs; ++i)
        outputPorts_.push_back(registerPort("out_" + std::to_string(i + 1), JACK_DEFAULT_AUDIO_TYPE, JackPortIsOutput));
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
            jack.callback_->prepare(jack.stream());
        return 0;
    }, this);
    jack_set_sample_rate_callback(client_, [](jack_nframes_t rate, void* device) {
        auto& jack = self(device);
        if (jack.sampleRate_.exchange(rate) != rate)
            jack.callback_->prepare(jack.stream());
        return 0;
    }, this);
    jack_set_xrun_callback(client_, [](void* device) {
        self(device).xruns_.fetch_add(1, std::memory_order_relaxed);
        return 0;
    }, this);
    jack_on_shutdown(client_, [](void* device) { self(device).running_ = false; }, this);
}

jack_port_t* JackDevice::registerPort(const std::string& name, const char* type, unsigned long flags) {
    auto* port = jack_port_register(client_, name.c_str(), type, flags, 0);
    if (port == nullptr)
        throw std::runtime_error("JACK refused the port " + name);
    return port;
}

void JackDevice::start() {
    stop();
    xruns_ = 0;
    callback_->prepare(stream());
    running_ = true;
    if (jack_activate(client_) != 0) {
        running_ = false;
        throw std::runtime_error("JACK refused to start the client");
    }
}

void JackDevice::stop() {
    if (running_.exchange(false))
        jack_deactivate(client_);
}

void JackDevice::close() {
    stop();
    if (client_ != nullptr)
        jack_client_close(client_);
    client_ = nullptr;
    inputPorts_.clear();
    outputPorts_.clear();
}

StreamConfig JackDevice::stream() const {
    return {sampleRate_, blockSize_, std::uint32_t(inputPorts_.size()), std::uint32_t(outputPorts_.size())};
}

std::vector<std::string> JackDevice::availablePorts(PortKind kind) const {
    const char* type = kind == PortKind::midiInput ? JACK_DEFAULT_MIDI_TYPE : JACK_DEFAULT_AUDIO_TYPE;
    const auto flags = kind == PortKind::audioOutput ? JackPortIsInput : JackPortIsOutput;
    std::vector<std::string> names;
    if (const char** ports = jack_get_ports(client_, nullptr, type, flags)) {
        for (auto port = ports; *port != nullptr; ++port)
            if (!jack_port_is_mine(client_, jack_port_by_name(client_, *port)))
                names.emplace_back(*port);
        jack_free(ports);
    }
    return names;
}

bool JackDevice::connect(PortKind kind, std::uint32_t channel, const std::string& port) {
    jack_port_t* ours = kind == PortKind::midiInput    ? midiPort_
                        : kind == PortKind::audioInput ? inputPorts_.at(channel)
                                                       : outputPorts_.at(channel);
    jack_port_disconnect(client_, ours);
    if (port.empty())
        return true;
    const char* source = port.c_str();
    const char* destination = jack_port_name(ours);
    if (kind == PortKind::audioOutput)
        std::swap(source, destination);
    return jack_connect(client_, source, destination) == 0;
}

void JackDevice::process(jack_nframes_t frames) noexcept {
    for (std::size_t i = 0; i < inputs_.size(); ++i)
        inputs_[i] = static_cast<const float*>(jack_port_get_buffer(inputPorts_[i], frames));
    for (std::size_t i = 0; i < outputs_.size(); ++i)
        outputs_[i] = static_cast<float*>(jack_port_get_buffer(outputPorts_[i], frames));

    void* midiBuffer = jack_port_get_buffer(midiPort_, frames);
    const auto count = std::min<std::size_t>(jack_midi_get_event_count(midiBuffer), maxMidiEventsPerBlock);
    midi_.clear();
    for (std::uint32_t i = 0; i < count; ++i)
        if (jack_midi_event_t event; jack_midi_event_get(&event, midiBuffer, i) == 0)
            midi_.push_back({event.time, {event.buffer, event.size}});

    callback_->process(inputs_.data(), outputs_.data(), frames, midi_);
}

}  // namespace livewdf::io

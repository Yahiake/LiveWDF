#include "NullDevice.h"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <utility>

namespace livewdf::io {

NullDevice::NullDevice(std::vector<ScriptedMidi> midi) : midi_(std::move(midi)) {
    std::ranges::stable_sort(midi_, {}, &ScriptedMidi::frame);
    blockMidi_.reserve(midi_.size());
}

void NullDevice::open(const StreamConfig& request, AudioCallback& callback) {
    if (request.sampleRate == 0 || request.blockSize == 0)
        throw std::runtime_error("Sample rate and block size must be above zero");
    stop();
    stream_ = request;
    callback_ = &callback;
    silence_.assign(stream_.blockSize, 0.0f);
    discarded_.resize(stream_.blockSize);
    inputs_.assign(stream_.inputs, silence_.data());
    outputs_.assign(stream_.outputs, discarded_.data());
}

void NullDevice::start() {
    stop();
    xruns_ = lateBlocks_ = 0;
    callback_->prepare(stream_);
    thread_ = std::jthread([this](std::stop_token stopping) { run(stopping); });
}

void NullDevice::stop() {
    thread_ = {};
}

void NullDevice::run(std::stop_token stopping) {
    using Clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(double(stream_.blockSize) / stream_.sampleRate));

    auto nextMidi = midi_.cbegin();
    auto due = Clock::now();
    for (std::uint64_t blockStart = 0; !stopping.stop_requested(); blockStart += stream_.blockSize) {
        blockMidi_.clear();
        for (; nextMidi != midi_.cend() && nextMidi->frame < blockStart + stream_.blockSize; ++nextMidi)
            blockMidi_.push_back({std::uint32_t(nextMidi->frame - blockStart), nextMidi->bytes});

        const auto began = Clock::now();
        callback_->process(inputs_.data(), outputs_.data(), stream_.blockSize, blockMidi_);

        const auto ended = Clock::now();
        if (ended - began > period)
            xruns_.fetch_add(1, std::memory_order_relaxed);

        due += period;
        if (ended > due) {
            lateBlocks_.fetch_add(1, std::memory_order_relaxed);
            due = ended;
        }
        std::this_thread::sleep_until(due);
    }
}

}  // namespace livewdf::io

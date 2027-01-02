#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>

#include "AudioDevice.h"

/// Silence, or input copied to output, with the callback time measured.
class ThroughProcessor final : public livewdf::io::AudioCallback {
public:
    std::atomic<bool> through{false};

    std::atomic<std::uint64_t> blocks{0}, midiEvents{0};
    std::atomic<std::int64_t> averageNs{0}, worstNs{0};  ///< over the last full second

    void prepare(const livewdf::io::StreamConfig& stream) override {
        stream_ = stream;
        frames_ = blocksInSecond_ = totalNs_ = worstSoFarNs_ = 0;
    }

    void process(const float* const* inputs, float* const* outputs, std::uint32_t frames,
                 std::span<const livewdf::io::MidiEvent> midi) noexcept override {
        const auto began = std::chrono::steady_clock::now();

        const bool copy = through.load(std::memory_order_relaxed) && stream_.inputs > 0;
        for (std::uint32_t out = 0; out < stream_.outputs; ++out) {
            if (copy)
                std::copy_n(inputs[std::min(out, stream_.inputs - 1)], frames, outputs[out]);
            else
                std::fill_n(outputs[out], frames, 0.0f);
        }
        blocks.fetch_add(1, std::memory_order_relaxed);
        midiEvents.fetch_add(midi.size(), std::memory_order_relaxed);

        measure(std::chrono::nanoseconds(std::chrono::steady_clock::now() - began).count(), frames);
    }

private:
    void measure(std::int64_t ns, std::uint32_t frames) noexcept {
        totalNs_ += ns;
        worstSoFarNs_ = std::max(worstSoFarNs_, ns);
        ++blocksInSecond_;
        frames_ += frames;
        if (frames_ >= stream_.sampleRate) {
            averageNs.store(totalNs_ / blocksInSecond_, std::memory_order_relaxed);
            worstNs.store(worstSoFarNs_, std::memory_order_relaxed);
            frames_ = blocksInSecond_ = totalNs_ = worstSoFarNs_ = 0;
        }
    }

    livewdf::io::StreamConfig stream_;
    std::int64_t frames_ = 0, blocksInSecond_ = 0, totalNs_ = 0, worstSoFarNs_ = 0;
};

#include <catch2.hpp>

#include <semaphore>

#include "NullDevice.h"

using namespace livewdf::io;

namespace {

struct Recorder final : AudioCallback {
    std::uint64_t framesSeen = 0;
    std::vector<std::pair<std::uint64_t, std::uint8_t>> notes;
    std::binary_semaphore done{0};

    void prepare(const StreamConfig&) override {}
    void process(const float* const*, float* const*, std::uint32_t frames,
                 std::span<const MidiEvent> midi) noexcept override {
        for (const auto& event : midi)
            notes.emplace_back(event.frame < frames ? framesSeen + event.frame : 0, event.bytes[1]);
        framesSeen += frames;
        if (framesSeen == 64 * 4)
            done.release();
    }
};

}  // namespace

TEST_CASE("Null device hands each scripted MIDI event to the block that covers its frame", "[io]") {
    Recorder recorder;
    NullDevice device({{130, {0x90, 3, 1}}, {63, {0x90, 1, 1}}, {64, {0x90, 2, 1}}, {130, {0x80, 4, 0}}});
    device.open({.sampleRate = 48000, .blockSize = 64}, recorder);
    device.start();
    recorder.done.acquire();
    device.stop();

    const decltype(recorder.notes) expected{{63, 1}, {64, 2}, {130, 3}, {130, 4}};
    CHECK(recorder.notes == expected);
}

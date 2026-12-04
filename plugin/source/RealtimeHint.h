#pragma once
// Tells the OS which of our threads do the block's work and by when, so it keeps their clock up between blocks.

#include <juce_audio_basics/juce_audio_basics.h>

#include <chrono>
#include <utility>

namespace livewdf::RealtimeHint {

// Cheap enough to call before every job: the first call joins, later ones follow a changed workgroup.
void join() noexcept;
void report(long long workNs, long long periodNs) noexcept;
void setWorkgroup(const juce::AudioWorkgroup& workgroup);

// Reports the outermost processBlock on its thread only, so nested slot and rig processors are part of its time.
class Block {
public:
    explicit Block(double periodNs) noexcept : outer_(!std::exchange(inside(), true)), periodNs_(periodNs) {}
    ~Block() {
        if (!outer_) return;
        inside() = false;
        report(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - begin_).count(),
               static_cast<long long>(periodNs_));
    }

private:
    static bool& inside() noexcept {
        thread_local bool open = false;
        return open;
    }
    const bool outer_;
    const double periodNs_;
    const std::chrono::steady_clock::time_point begin_ = std::chrono::steady_clock::now();
};

} // namespace livewdf::RealtimeHint

#pragma once

#include <juce_core/juce_core.h>

#include <array>
#include <atomic>
#include <thread>

namespace livewdf {

/// How fast each core of this computer runs circuits next to the machine the cost table was timed on, measured one
/// core at a time off the audio thread and stored. Chain helpers are pinned to the fastest cores the audio thread is
/// not on, and every budget figure is scaled by the speed of the core that plays it.
class Calibration {
public:
    /// Table microseconds times this is what a circuit costs on logical `cpu`; an unknown one is costed as the slowest.
    static double factor(int cpu) noexcept;
    /// The fastest core's factor.
    static double factor() noexcept;
    /// Cores that carry a stage within its budget, one per physical core.
    static int threads() noexcept;
    static bool running() noexcept { return running_.load(std::memory_order_relaxed); }

    /// Loads the stored result, or measures when there is none or when asked to again.
    static void start(bool again = false);

    /// Audio thread, once calibrated: in our own app first pins it to the best core, then remembers its core,
    /// which no helper is pinned to. A host's audio thread is never moved.
    static void noteAudioCpu(bool ownApp) noexcept;
    /// Where our own app pins its audio thread: the best core, the fast class (with the next class when the fast
    /// class is one core), or nowhere. Android shares the best core with the UI, which can preempt the audio thread.
    enum class AudioCores { one, fast, free };
#if JUCE_ANDROID
    static inline std::atomic<AudioCores> audioCores{AudioCores::fast};
#else
    static inline std::atomic<AudioCores> audioCores{AudioCores::one};
#endif
    static int audioCpu() noexcept { return audioCpu_.load(std::memory_order_relaxed); }
    /// Whether this thread has been noted; a host or PipeWire can swap its audio thread, and the new one is noted again.
    static bool notedHere() noexcept;
    /// The core chain helper `index` is pinned to: the index-th best beside the audio thread's, or -1.
    static int helperCpu(int index) noexcept;
    static bool pin(std::thread::native_handle_type thread, int cpu) noexcept;

private:
    static bool before(int a, int b) noexcept;
    static void measure();
    static juce::File store();
    static inline std::array<std::atomic<double>, 64> factors_{}; // per logical cpu; 0: unusable or a sibling
    static inline std::atomic<int> audioCpu_{-1};
    static inline std::atomic<bool> running_{false};
};

} // namespace livewdf

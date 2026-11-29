#pragma once

#include <juce_core/juce_core.h>

#include <atomic>

namespace livewdf {

/// How fast this computer runs circuits next to the machine the cost table was timed on, and how many threads keep
/// that speed side by side. Measured once off the audio thread and stored; every budget figure is scaled by it.
class Calibration {
public:
    /// Table microseconds times this is what a circuit costs here.
    static double factor() noexcept { return factor_.load(std::memory_order_relaxed); }
    static int threads() noexcept { return threads_.load(std::memory_order_relaxed); }
    static bool running() noexcept { return running_.load(std::memory_order_relaxed); }

    /// Loads the stored result, or measures when there is none or when asked to again.
    static void start(bool again = false);

private:
    static void measure();
    static juce::File store();
    static inline std::atomic<double> factor_{1.0};
    static inline std::atomic<int> threads_{0};
    static inline std::atomic<bool> running_{false};
};

} // namespace livewdf

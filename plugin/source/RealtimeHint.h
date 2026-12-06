#pragma once
// Tells the OS that the audio thread does periodic work with a deadline, so it keeps the clock up between blocks.

#include <chrono>
#include <utility>

namespace livewdf::RealtimeHint {

void report(long long workNs, long long periodNs) noexcept;
// Message thread: sets up what the audio thread reports into.
void refresh() noexcept;
// A helper thread sharing the audio thread's deadline, on itself: true when the OS made it real-time.
bool beginHelper() noexcept;
void endHelper() noexcept;

// Helper threads that asked for the audio priority, how many got it, the last refusal's errno, and whether the hint session exists.
struct Helpers { int asked = 0, raised = 0, error = 0; bool session = false; };
Helpers helpers() noexcept;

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

#pragma once
// The CPU clock drops between audio blocks and the next block then starts slow, so an idle-priority thread spins on the audio core while blocks arrive.

#include "BlockWorker.h"
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <mutex>
#include <unistd.h>
#include <utility>

namespace livewdf {
#if defined(__linux__) && !defined(__ANDROID__)
class KeepAwake {
public:
    ~KeepAwake() {
        std::lock_guard lock(mutex_);
        if (!held_ || --users_ > 0) return;
        wake();
        thread_.join();
    }
    void prepare() {
        static const bool enabled = [] { const char* e = std::getenv("LIVEWDF_KEEP_AWAKE"); return !e || std::strcmp(e, "off") != 0; }();
        std::lock_guard lock(mutex_);
        if (!enabled) return;
        // Awake for a second from here, so the first blocks do not start on a cold clock; on the last audio core if known.
        last_ = std::chrono::steady_clock::now().time_since_epoch().count() + 1'000'000'000;
        if (const int cpu = Calibration::audioCpu(); cpu >= 0) cpu_.store(cpu, std::memory_order_relaxed);
        if (!held_) {
            held_ = true;
            if (users_++ == 0) thread_ = std::thread(loop);
        }
        wake();
    }
    static void block() noexcept {
        if (users_.load(std::memory_order_relaxed) == 0) return;
        last_ = std::chrono::steady_clock::now().time_since_epoch().count();
        cpu_.store(sched_getcpu(), std::memory_order_relaxed);
        if (!awake_) wake();
    }
private:
    static bool idle() noexcept { return std::chrono::steady_clock::now().time_since_epoch().count() - last_ > 100'000'000; }
    static void wake() noexcept { awake_ = true; awake_.notify_one(); }
    // A core in deep sleep wakes a third of a millisecond late for the sound server's timer and the interface's interrupt,
    // on every core, not only ours: while blocks arrive the kernel is asked for light sleep only, as Ardour does.
    static void sleepLightly(bool lightly) noexcept {
        static int request = -1;
        const std::int32_t microseconds = 20;
        if (!lightly) {
            if (request >= 0) ::close(std::exchange(request, -1));
        } else if (request < 0 && (request = ::open("/dev/cpu_dma_latency", O_WRONLY | O_CLOEXEC)) >= 0
                   && ::write(request, &microseconds, sizeof microseconds) != sizeof microseconds) {
            ::close(std::exchange(request, -1));
        }
    }
    static void loop() noexcept {
        sched_param lowest{};
        pthread_setschedparam(pthread_self(), SCHED_IDLE, &lowest);
        sleepLightly(true);
        for (int pinned = -1; users_ > 0;) {
            if (idle()) {
                awake_ = false;
                sleepLightly(false);
                if (users_ > 0 && idle()) awake_.wait(false);
                awake_ = true;
                sleepLightly(true);
            } else if (const int cpu = cpu_.load(std::memory_order_relaxed); cpu != pinned) {
                Calibration::pin(pthread_self(), pinned = cpu);
            } else {
                for (int i = 0; i < 64; ++i) cpuRelax();
            }
        }
        sleepLightly(false);
    }
    static inline std::mutex mutex_;
    static inline std::thread thread_;
    static inline std::atomic<int> users_{0}, cpu_{-1};
    static inline std::atomic<bool> awake_{true};
    static inline std::atomic<long long> last_{0};
    bool held_ = false;
};
#else
struct KeepAwake { void prepare() noexcept {} static void block() noexcept {} };
#endif
} // namespace livewdf

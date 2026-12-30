#pragma once
// The CPU clock drops between audio blocks and the next block then starts slow, so an idle-priority thread spins on the audio core while blocks arrive.

#include "BlockWorker.h"
#include <algorithm>
#include <mutex>

namespace livewdf {
enum class Awake { pause, off, work, mix, prewarm };
inline constexpr std::array awakeNames{"pause", "off", "work", "mix", "prewarm"};
inline const Awake awakeMode = [] {
    const char* e = std::getenv("LIVEWDF_KEEP_AWAKE");
    const auto name = std::ranges::find(awakeNames, std::string_view(e ? e : "pause"));
    return name == awakeNames.end() ? Awake::pause : static_cast<Awake>(name - awakeNames.begin());
}();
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
        std::lock_guard lock(mutex_);
        if (awakeMode == Awake::off) return;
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
        const long long now = nowNs();
        if (const long long gap = now - last_, mean = period_; awakeMode == Awake::prewarm && gap > 0 && gap < 100'000'000)
            period_ = mean ? mean + (gap - mean) / 8 : gap;
        last_ = now;
        cpu_.store(sched_getcpu(), std::memory_order_relaxed);
        if (!awake_) wake();
    }
private:
    static long long nowNs() noexcept { return std::chrono::steady_clock::now().time_since_epoch().count(); }
    static bool idle() noexcept { return nowNs() - last_ > 100'000'000; }
    // Sleeps until 300 us before the next block is due; false when that has passed or no block has set the pace yet.
    static bool sleepToPrewarm() noexcept {
        const long long now = nowNs(), last = last_, left = last + period_ - 300'000 - now;
        if (last > now || period_ == 0 || left <= 0) return false;
        std::this_thread::sleep_for(std::chrono::nanoseconds(left));
        return true;
    }
    static void wake() noexcept { awake_ = true; awake_.notify_one(); }
    static void loop() noexcept {
        sched_param lowest{};
        pthread_setschedparam(pthread_self(), SCHED_IDLE, &lowest);
        if (awakeMode == Awake::prewarm) prctl(PR_SET_TIMERSLACK, 1);
        for (int pinned = -1; users_ > 0;) {
            if (idle()) {
                awake_ = false;
                if (users_ > 0 && idle()) awake_.wait(false);
                awake_ = true;
            } else if (const int cpu = cpu_.load(std::memory_order_relaxed); cpu != pinned) {
                Calibration::pin(pthread_self(), pinned = cpu);
            } else if (awakeMode == Awake::pause) {
                for (int i = 0; i < 64; ++i) cpuRelax();
            } else if (awakeMode == Awake::mix) {
                for (int i = 0; i < 64; ++i) i % 8 ? spinWork(8) : cpuRelax();
            } else if (awakeMode == Awake::work || !sleepToPrewarm()) {
                spinWork(2048);
            }
        }
    }
    static inline std::mutex mutex_;
    static inline std::thread thread_;
    static inline std::atomic<int> users_{0}, cpu_{-1};
    static inline std::atomic<bool> awake_{true};
    static inline std::atomic<long long> last_{0}, period_{0};
    bool held_ = false;
};
#else
struct KeepAwake { void prepare() noexcept {} static void block() noexcept {} };
#endif
} // namespace livewdf

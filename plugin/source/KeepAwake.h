#pragma once
// Experiment, default off: LIVEWDF_KEEP_AWAKE=spin|follow|uclamp|pad keeps the audio core's clock up.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string_view>
#include <thread>
#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#include <sys/syscall.h>
#include <unistd.h>
#elif defined(_WIN32)
extern "C" __declspec(dllimport) void* __stdcall GetCurrentThread();
extern "C" __declspec(dllimport) int __stdcall SetThreadPriority(void*, int);
#else
#include <pthread.h>
#endif
#if defined(__x86_64__) || defined(_M_X64)
#include <immintrin.h>
#endif

namespace livewdf {

class KeepAwake {
public:
    enum Mode { off, spin, follow, uclamp, pad };
    static inline std::atomic<int> mode{off};

    void prepare(double blockSeconds) {
        const char* env = std::getenv("LIVEWDF_KEEP_AWAKE");
        const std::string_view m = env ? env : "";
        mode = m == "spin" ? spin : m == "follow" ? follow : m == "uclamp" ? uclamp : m == "pad" ? pad : off;
        const char* share = std::getenv("LIVEWDF_KEEP_AWAKE_PAD");
        padNs_ = static_cast<long long>(blockSeconds * 1e9 * (share ? std::atof(share) : 0.6));
        if ((mode == spin || mode == follow) && !thread_.joinable())
            thread_ = std::thread([this] { loop(); });
    }
    ~KeepAwake() {
        stop_ = true;
        awake_ = true;
        awake_.notify_one();
        if (thread_.joinable()) thread_.join();
    }

    long long begin() noexcept {
        const long long t = now();
        last_.store(t, std::memory_order_relaxed);
#if defined(__linux__)
        cpu_.store(sched_getcpu(), std::memory_order_relaxed);
#endif
        claim();
        if (!awake_.load(std::memory_order_relaxed)) {
            awake_ = true;
            awake_.notify_one();
        }
        return t;
    }
    void end(long long start) const noexcept {
        if (mode.load(std::memory_order_relaxed) == pad)
            while (now() - start < padNs_) relax();
    }

    static void claim() noexcept {
#if defined(__linux__)
        thread_local bool done = false;
        if (done || mode.load(std::memory_order_relaxed) != uclamp) return;
        done = true;
        struct { std::uint32_t size, policy; std::uint64_t flags; std::int32_t nice; std::uint32_t priority;
                 std::uint64_t runtime, deadline, period; std::uint32_t utilMin, utilMax; } attr{};
        attr.size = sizeof attr;
        attr.flags = 0x08 | 0x10 | 0x20; // keep policy, keep params, util clamp min
        attr.utilMin = 1024;
        const bool ok = syscall(SYS_sched_setattr, 0, &attr, 0) == 0;
        static std::atomic<bool> told{false};
        if (!told.exchange(true)) std::fprintf(stderr, "keep-awake uclamp %s\n", ok ? "accepted" : "refused");
#endif
    }

private:
    static long long now() noexcept {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    static void relax() noexcept {
#if defined(__x86_64__) || defined(_M_X64)
        _mm_pause();
#endif
    }
    void loop() noexcept {
#if defined(__linux__)
        sched_param lowest{};
        pthread_setschedparam(pthread_self(), SCHED_IDLE, &lowest);
#elif defined(_WIN32)
        SetThreadPriority(GetCurrentThread(), -15);
#else
        sched_param lowest{sched_get_priority_min(SCHED_OTHER)};
        pthread_setschedparam(pthread_self(), SCHED_OTHER, &lowest);
#endif
        [[maybe_unused]] int pinned = -1;
        while (!stop_) {
            if (now() - last_.load(std::memory_order_relaxed) > 200'000'000) {
                awake_ = false;
                awake_.wait(false);
                continue;
            }
#if defined(__linux__)
            if (const int cpu = cpu_.load(std::memory_order_relaxed); mode == follow && cpu >= 0 && cpu != pinned) {
                cpu_set_t set;
                CPU_ZERO(&set);
                CPU_SET(cpu, &set);
                sched_setaffinity(0, sizeof set, &set);
                pinned = cpu;
            }
#endif
            for (int i = 0; i < 64; ++i) relax();
        }
    }

    std::thread thread_;
    std::atomic<bool> stop_{false}, awake_{true};
    std::atomic<long long> last_{0};
    std::atomic<int> cpu_{-1};
    long long padNs_ = 0;
};

} // namespace livewdf

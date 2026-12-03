#pragma once

#include <juce_audio_basics/juce_audio_basics.h>

#include "Calibration.h"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <thread>
#include <type_traits>
#if !JUCE_WINDOWS
#include <pthread.h>
#endif
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__)
#include <immintrin.h>
#endif
#if defined(__APPLE__)
#include <Availability.h>
#endif
// std::atomic wait/notify needs macOS 11; a build that targets an older macOS runs without the worker.
#if defined(__APPLE__) && __MAC_OS_X_VERSION_MIN_REQUIRED < 110000
#define LIVEWDF_BLOCK_WORKER 0
#else
#define LIVEWDF_BLOCK_WORKER 1
#endif

namespace livewdf {

inline void cpuRelax() noexcept {
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__)
    _mm_pause();
#elif defined(__aarch64__)
    asm volatile("yield");
#endif
}

// One persistent thread that runs a job beside the audio thread. The audio
// thread posts the job, does its own part and then joins; when the worker has
// not claimed the job by then the audio thread runs it itself, so a late,
// descheduled or missing worker never makes the callback slower than serial.
class BlockWorker {
public:
    ~BlockWorker() {
        if (!thread_.joinable()) return;
        state_.store(stopping, std::memory_order_release);
        wake();
        thread_.join();
    }

    // Message thread only. A chain helper passes its index and is pinned to its calibrated core.
    void start(int helper = -1) {
#if LIVEWDF_BLOCK_WORKER
        if (started_.load(std::memory_order_relaxed)) return;
        helper_ = helper;
        thread_ = std::thread([this] { loop(); });
        started_.store(true, std::memory_order_release);
#endif
    }

    template <class Mine, class Theirs>
    void runBeside(Mine&& mine, Theirs&& theirs) noexcept {
        if (!post(theirs)) {
            mine();
            theirs();
            return;
        }
        mine();
        if (takeBack())
            theirs();
        join();
    }

    // Audio thread: hand `job` over; false when there is no worker to take it. A job the caller never joins while
    // it runs may go to a worker at normal priority.
    template <class Job>
    bool post(Job& job, bool joined = true) noexcept {
        if (joined ? !canPost() : !started_.load(std::memory_order_acquire))
            return false;
        job_ = [](void* context) { (*static_cast<Job*>(context))(); };
        context_ = &job;
        postedNs_.store(nowNs(), std::memory_order_relaxed);
        state_.store(posted, std::memory_order_release);
        wake();
        return true;
    }

    bool canPost() noexcept {
        if (!started_.load(std::memory_order_acquire))
            return false;
        if (!priorityMatched_) {
            priorityMatched_ = true;
            realtime_ = matchCallerPriority();
        }
        return realtime_;
    }

    bool claimed() const noexcept { return state_.load(std::memory_order_acquire) != posted; }
    bool finished() const noexcept { return state_.load(std::memory_order_acquire) == done; }

    // True when the worker had not started the job: the caller runs it.
    bool takeBack() noexcept {
        int state = posted;
        return state_.compare_exchange_strong(state, callerRuns, std::memory_order_acquire);
    }

    void join() noexcept {
        const long long begin = nowNs();
        int state;
        while ((state = state_.load(std::memory_order_acquire)) == running)
            sleepWhile(running);
        state_.store(idle, std::memory_order_relaxed);
        joinNs_.fetch_add(nowNs() - begin, std::memory_order_relaxed);
    }

    // The longest post-to-claim delay and the summed join wait since the last call, in nanoseconds.
    std::pair<long long, long long> takeTimes() noexcept {
        return {wakeNs_.exchange(0, std::memory_order_relaxed), joinNs_.exchange(0, std::memory_order_relaxed)};
    }

    // The worker runs at realtime priority just below the audio thread.
    bool realtime() const noexcept { return realtime_; }

private:
    enum : int { idle, posted, running, callerRuns, done, stopping };

    static long long nowNs() noexcept {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }
    static long long spinNs() noexcept {
        static const long long ns = std::getenv("LIVEWDF_WORKER_SPIN") ? std::atoll(std::getenv("LIVEWDF_WORKER_SPIN")) * 1000 : 0;
        return ns;
    }

    // Just below the audio thread when it is realtime and the system allows it.
    bool matchCallerPriority() noexcept {
#if !JUCE_WINDOWS
        int policy = 0;
        sched_param param{};
        if (pthread_getschedparam(pthread_self(), &policy, &param) == 0 &&
            (policy == SCHED_FIFO || policy == SCHED_RR) &&
            param.sched_priority > sched_get_priority_min(policy)) {
            --param.sched_priority;
            return pthread_setschedparam(thread_.native_handle(), policy, &param) == 0;
        }
#endif
        return false;
    }

    void wake() noexcept {
#if LIVEWDF_BLOCK_WORKER
        state_.notify_one();
#endif
    }
    void sleepWhile([[maybe_unused]] int state) noexcept {
#if LIVEWDF_BLOCK_WORKER
        state_.wait(state, std::memory_order_acquire);
#endif
    }

    void loop() noexcept {
        juce::ScopedNoDenormals noDenormals;
        for (int state = state_.load(std::memory_order_acquire); state != stopping;
             state = state_.load(std::memory_order_acquire)) {
            if (state == posted && state_.compare_exchange_strong(state, running, std::memory_order_acquire)) {
                for (long long d = nowNs() - postedNs_.load(std::memory_order_relaxed), m = wakeNs_.load(std::memory_order_relaxed);
                     d > m && !wakeNs_.compare_exchange_weak(m, d, std::memory_order_relaxed);) {}
                // Here rather than in canPost, so the audio thread does not read the cpu topology or make the syscall.
                if (helper_ >= 0 && Calibration::audioCpu() >= 0) {
                    Calibration::pin(thread_.native_handle(), Calibration::helperCpu(helper_));
                    helper_ = -1;
                }
                job_(context_);
                state_.store(done, std::memory_order_release);
                wake();
                // Polling for the next job keeps this core out of its deeper idle states between blocks.
                for (const long long until = nowNs() + spinNs(); spinNs() > 0 && nowNs() < until &&
                     (state = state_.load(std::memory_order_acquire)) != posted && state != stopping;)
                    cpuRelax();
            } else {
                sleepWhile(state);
            }
        }
    }

    std::atomic<int> state_{idle};
    std::atomic<long long> postedNs_{0}, wakeNs_{0}, joinNs_{0};
    std::atomic<bool> started_{false};
    bool priorityMatched_ = false, realtime_ = false;
    int helper_ = -1;
    void (*job_)(void*) = nullptr;
    void* context_ = nullptr;
    std::thread thread_;
};

} // namespace livewdf

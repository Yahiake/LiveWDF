#pragma once

#include <juce_audio_basics/juce_audio_basics.h>

#include "Calibration.h"

#include <array>
#include <atomic>
#include <chrono>
#include <thread>
#include <type_traits>
#if !JUCE_WINDOWS
#include <pthread.h>
#include <sched.h>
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

// MEASUREMENT ONLY (exp/thread-audit, not for merge): bench switches and per-block timings of the chain pipeline.
namespace audit {
enum : int { spin = 1, neverTake = 2, takeNow = 4, noLiteShare = 8, serial = 16 };
inline int mode = 0, chunk = 0, helperCpuBase = -1;
inline long long nowNs() noexcept { return std::chrono::steady_clock::now().time_since_epoch().count(); }
struct Block {
    int workers = 0, takeovers = 0, handWaits = 0;
    long long ownNs = 0, takeNs = 0, waitNs = 0, joinNs = 0, startNs = 0, endNs = 0;
    std::array<long long, 8> postNs{}, claimNs{}, doneNs{}, busyNs{}, spinNs{};
    std::array<int, 8> cpu{};
};
inline Block block;
}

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

    // Message thread only.
    void start() {
#if LIVEWDF_BLOCK_WORKER
        if (started_.load(std::memory_order_relaxed)) return;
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
        postNs_ = audit::nowNs();
        claimNs_ = 0;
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

    // Audio thread: a chain helper's rank among the playing helpers, heaviest first; its next job moves it to that core.
    void place(int rank) noexcept { rank_.store(rank, std::memory_order_relaxed); }

    bool claimed() const noexcept { return state_.load(std::memory_order_acquire) != posted; }
    bool finished() const noexcept { return state_.load(std::memory_order_acquire) == done; }

    // True when the worker had not started the job: the caller runs it.
    bool takeBack() noexcept {
        int state = posted;
        return state_.compare_exchange_strong(state, callerRuns, std::memory_order_acquire);
    }

    void join() noexcept {
        int state;
        while ((state = state_.load(std::memory_order_acquire)) == running)
            sleepWhile(running);
        state_.store(idle, std::memory_order_relaxed);
    }

    long long postNs_ = 0, claimNs_ = 0, doneNs_ = 0;
    int cpu_ = -1;

    // The worker runs at realtime priority just below the audio thread.
    bool realtime() const noexcept { return realtime_; }

private:
    enum : int { idle, posted, running, callerRuns, done, stopping };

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
                claimNs_ = audit::nowNs();
                // Here rather than in canPost, so the audio thread does not read the cpu topology or make the syscall.
                if (const int rank = rank_.load(std::memory_order_relaxed), audio = Calibration::audioCpu();
                    rank >= 0 && audio >= 0 && (rank != placedRank_ || audio != placedAudio_)) {
                    Calibration::pin(thread_.native_handle(), audit::helperCpuBase >= 0 ? audit::helperCpuBase + rank : Calibration::helperCpu(rank));
                    placedRank_ = rank;
                    placedAudio_ = audio;
                }
                job_(context_);
                cpu_ = sched_getcpu();
                doneNs_ = audit::nowNs();
                state_.store(done, std::memory_order_release);
                wake();
            } else if (audit::mode & audit::spin && placedRank_ >= 0 && state != stopping) {
                while (state_.load(std::memory_order_acquire) == state)
                    cpuRelax();
            } else {
                sleepWhile(state);
            }
        }
    }

    std::atomic<int> state_{idle};
    std::atomic<bool> started_{false};
    bool priorityMatched_ = false, realtime_ = false;
    std::atomic<int> rank_{-1};
    int placedRank_ = -1, placedAudio_ = -1;
    void (*job_)(void*) = nullptr;
    void* context_ = nullptr;
    std::thread thread_;
};

} // namespace livewdf

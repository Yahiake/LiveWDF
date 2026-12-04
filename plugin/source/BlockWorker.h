#pragma once

#include <juce_audio_basics/juce_audio_basics.h>

#include "Calibration.h"
#include "HelperDiag.h"

#include <array>
#include <atomic>
#include <chrono>
#include <thread>
#include <ctime>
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
        if (diag::threadsOn()) diagPostNs_.store(nowNs(), std::memory_order_relaxed);
        context_ = &job;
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

    long long diagLoopNs = 0; // diag: when the worker claimed its last job, before pinning
    void diagKind(const char* kind) noexcept { diagKind_ = kind; }
    // The worker runs at realtime priority just below the audio thread.
    bool realtime() const noexcept { return realtime_; }
    // Wall and thread cpu time spent in jobs so far, so a bench can tell a descheduled worker from a busy one.
    std::array<long long, 2> jobTimes() const noexcept {
        return {jobWallNs_.load(std::memory_order_relaxed), jobCpuNs_.load(std::memory_order_relaxed)};
    }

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

    static long long nowNs() noexcept { return std::chrono::steady_clock::now().time_since_epoch().count(); }
    static long long threadCpuNs() noexcept {
#if !JUCE_WINDOWS
        timespec t{};
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
        return t.tv_sec * 1'000'000'000LL + t.tv_nsec;
#else
        return 0;
#endif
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
        diag::Worker* dw = nullptr;
        if (diag::threadsOn()) {
            dw = &diag::workers[static_cast<size_t>(diag::workerCount++ % 64)];
            dw->kind = diagKind_;
            dw->tid.store(static_cast<int>(syscall(SYS_gettid)), std::memory_order_relaxed);
        }
        long long parkNs = 0, endNs = 0;
        diag::Sched lastSched = dw ? diag::readSched() : diag::Sched{};
        for (int state = state_.load(std::memory_order_acquire); state != stopping;
             state = state_.load(std::memory_order_acquire)) {
            if (state == posted && state_.compare_exchange_strong(state, running, std::memory_order_acquire)) {
                diagLoopNs = nowNs();
                diag::Sched atClaim{};
                std::array<long long, 2> switched{};
                long long spun = 0;
                int claimCpu = -1;
                if (dw) {
                    atClaim = diag::readSched();
                    const long long post = diagPostNs_.load(std::memory_order_relaxed), wakeNs = diagLoopNs - post;
                    dw->wakeNs += wakeNs;
                    if (wakeNs > dw->wakeMaxNs.load(std::memory_order_relaxed)) dw->wakeMaxNs = wakeNs;
                    if (parkNs > endNs && parkNs < post) dw->parkedNs += post - parkNs; else ++dw->notParked;
                    dw->wakeQueuedNs += atClaim.queuedNs - lastSched.queuedNs;
                    switched = diag::switches();
                    spun = diag::spinNs;
                    claimCpu = sched_getcpu();
                    if (const long long last = dw->lastCpu.load(std::memory_order_relaxed); last >= 0 && last != claimCpu) ++dw->migrations;
                    dw->firstCpu = claimCpu;
                }
                // Here rather than in canPost, so the audio thread does not read the cpu topology or make the syscall.
                if (const int rank = rank_.load(std::memory_order_relaxed), audio = Calibration::audioCpu();
                    rank >= 0 && audio >= 0 && (rank != placedRank_ || audio != placedAudio_)) {
                    Calibration::pin(thread_.native_handle(), Calibration::helperCpu(rank));
                    placedRank_ = rank;
                    placedAudio_ = audio;
                }
                const long long wall = nowNs(), cpu = threadCpuNs();
                job_(context_);
                jobWallNs_.fetch_add(nowNs() - wall, std::memory_order_relaxed);
                jobCpuNs_.fetch_add(threadCpuNs() - cpu, std::memory_order_relaxed);
                if (dw) {
                    lastSched = diag::readSched();
                    const auto now = diag::switches();
                    endNs = nowNs();
                    dw->wallNs += endNs - diagLoopNs;
                    dw->cpuNs += lastSched.cpuNs - atClaim.cpuNs;
                    dw->queuedNs += lastSched.queuedNs - atClaim.queuedNs;
                    dw->voluntary += now[0] - switched[0];
                    dw->involuntary += now[1] - switched[1];
                    dw->spin += diag::spinNs - spun;
                    const int at = sched_getcpu();
                    dw->migrations += at != claimCpu;
                    dw->lastCpu = at;
                    ++dw->jobs;
                }
                state_.store(done, std::memory_order_release);
                wake();
            } else {
                parkNs = dw ? nowNs() : 0;
                sleepWhile(state);
            }
        }
    }

    std::atomic<int> state_{idle};
    std::atomic<long long> jobWallNs_{0}, jobCpuNs_{0};
    std::atomic<bool> started_{false};
    bool priorityMatched_ = false, realtime_ = false;
    std::atomic<int> rank_{-1};
    std::atomic<long long> diagPostNs_{0};
    const char* diagKind_ = "worker";
    int placedRank_ = -1, placedAudio_ = -1;
    void (*job_)(void*) = nullptr;
    void* context_ = nullptr;
    std::thread thread_;
};

} // namespace livewdf

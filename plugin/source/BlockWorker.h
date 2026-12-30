#pragma once

#include <juce_audio_basics/juce_audio_basics.h>

#include "Calibration.h"
#include "CpuMeter.h"
#include "RealtimeHint.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <string_view>
#include <thread>
#include <ctime>
#include <type_traits>
#if !JUCE_WINDOWS
#include <pthread.h>
#endif
#if JUCE_LINUX
#include <sys/prctl.h>
#include <unistd.h>
#endif
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__)
#include <immintrin.h>
#endif
#if defined(_M_ARM64)
#include <intrin.h>
#endif
#if JUCE_MAC
#include <mach/mach.h>
// std::atomic wait/notify is unavailable to a build targeting macOS 10.15; these are the calls libc++ makes for it on 11+.
extern "C" int __ulock_wait(uint32_t operation, void* address, uint64_t value, uint32_t timeoutUs);
extern "C" int __ulock_wake(uint32_t operation, void* address, uint64_t value);
constexpr uint32_t UL_COMPARE_AND_WAIT = 1;
#endif

namespace livewdf {

inline void cpuRelax() noexcept {
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__)
    _mm_pause();
#elif defined(__aarch64__)
    asm volatile("yield");
#elif defined(_M_ARM64)
    __yield();
#endif
}

// A core that mostly executes PAUSE may be clocked down, so a spin can run integer work without it instead.
inline void spinWork(int steps) noexcept {
    volatile uint64_t sink = 88172645463325252ull;
    uint64_t x = sink;
    for (int i = 0; i < steps; ++i)
        x ^= x << 13, x ^= x >> 7, x ^= x << 17;
    sink = x;
}

inline const bool waitWorks = [] { const char* e = std::getenv("LIVEWDF_WAIT"); return e && std::string_view(e) == "work"; }();

inline void waitRelax() noexcept {
    if (waitWorks)
        spinWork(8);
    else
        cpuRelax();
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

    // Message thread only. A worker that only gets jobs nobody joins stays at normal priority.
    void start(bool joined = true) {
#if JUCE_MAC
        if (__builtin_available(macOS 11, *)) {} else return;
#endif
        if (thread_.joinable()) return;
        thread_ = std::thread([this, joined] {
            ownRealtime_ = joined && RealtimeHint::beginHelper();
#if JUCE_LINUX
            tid_.store(gettid(), std::memory_order_relaxed);
#endif
#if !JUCE_WINDOWS
            handle_ = pthread_self();
#endif
            started_.store(true, std::memory_order_release);
            loop();
            if (ownRealtime_) RealtimeHint::endHelper();
        });
    }

    // Audio thread: the workgroup of the device or host context it renders in; macOS only.
    static juce::AudioWorkgroup& callerWorkgroup() noexcept {
        thread_local juce::AudioWorkgroup workgroup;
        return workgroup;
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
#if JUCE_MAC
        if (joined && workgroup_ != callerWorkgroup()) workgroup_ = callerWorkgroup();
#endif
        job_ = [](void* context) { (*static_cast<Job*>(context))(); };
        context_ = &job;
        postedNs_ = nowNs();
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

    bool started() const noexcept { return started_.load(std::memory_order_acquire); }
    bool claimed() const noexcept { return state_.load(std::memory_order_acquire) != posted; }
    bool finished() const noexcept { return state_.load(std::memory_order_acquire) == done; }
    bool busy() const noexcept { return state_.load(std::memory_order_acquire) == running; }

    // True when the worker had not started the job: the caller runs it.
    bool takeBack() noexcept {
        int state = posted;
        return state_.compare_exchange_strong(state, callerRuns, std::memory_order_acquire);
    }

    void join() noexcept {
        int state;
        const long long from = state_.load(std::memory_order_acquire) == running ? nowNs() : 0;
        while ((state = state_.load(std::memory_order_acquire)) == running)
            sleepWhile(running);
        if (from != 0)
            CpuMeter::waitedNs() += nowNs() - from;
        state_.store(idle, std::memory_order_relaxed);
    }

    // The worker runs at realtime priority just below the audio thread.
    bool realtime() const noexcept { return realtime_; }
    // Summed time from posting a job to a worker starting it.
    long long wakeNs() const noexcept { return wakeNs_.load(std::memory_order_relaxed); }
    // Wall and thread cpu time spent in jobs so far, so a bench can tell a descheduled worker from a busy one.
    std::array<long long, 2> jobTimes() const noexcept {
        return {jobWallNs_.load(std::memory_order_relaxed), jobCpuNs_.load(std::memory_order_relaxed)};
    }

private:
    enum : int { idle, posted, running, callerRuns, done, stopping };

    // Just below the audio thread when it is realtime and the system allows it; Windows and Android helpers register themselves.
    bool matchCallerPriority() noexcept {
#if JUCE_WINDOWS || JUCE_ANDROID
        return ownRealtime_;
#else
#if JUCE_MAC
        thread_time_constraint_policy_data_t constraint{};
        mach_msg_type_number_t count = THREAD_TIME_CONSTRAINT_POLICY_COUNT;
        boolean_t callerDefault = false;
        if (thread_policy_get(pthread_mach_thread_np(pthread_self()), THREAD_TIME_CONSTRAINT_POLICY,
                              reinterpret_cast<thread_policy_t>(&constraint), &count, &callerDefault) == KERN_SUCCESS
            && !callerDefault)
            return thread_policy_set(pthread_mach_thread_np(handle_), THREAD_TIME_CONSTRAINT_POLICY,
                                     reinterpret_cast<thread_policy_t>(&constraint), THREAD_TIME_CONSTRAINT_POLICY_COUNT) == KERN_SUCCESS;
#endif
        int policy = 0;
        sched_param param{};
        if (pthread_getschedparam(pthread_self(), &policy, &param) == 0 &&
            (policy == SCHED_FIFO || policy == SCHED_RR) &&
            param.sched_priority > sched_get_priority_min(policy)) {
            --param.sched_priority;
#if JUCE_LINUX && defined(PR_SCHED_CORE_SCOPE_THREAD)
            // Pushed, as the worker started before the audio thread made its cookie and so did not inherit it.
            prctl(PR_SCHED_CORE, PR_SCHED_CORE_SHARE_TO, tid_.load(std::memory_order_acquire), PR_SCHED_CORE_SCOPE_THREAD, 0);
#endif
            return pthread_setschedparam(handle_, policy, &param) == 0;
        }
        return false;
#endif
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
#if JUCE_MAC
        __ulock_wake(UL_COMPARE_AND_WAIT, &state_, 0);
#else
        state_.notify_one();
#endif
    }
    void sleepWhile(int state) noexcept {
#if JUCE_MAC
        __ulock_wait(UL_COMPARE_AND_WAIT, &state_, static_cast<uint32_t>(state), 0);
#else
        state_.wait(state, std::memory_order_acquire);
#endif
    }

    void loop() noexcept {
        juce::ScopedNoDenormals noDenormals;
#if JUCE_MAC
        juce::AudioWorkgroup joined;
        juce::WorkgroupToken token;
#endif
        for (int state = state_.load(std::memory_order_acquire); state != stopping;
             state = state_.load(std::memory_order_acquire)) {
            if (state == posted && state_.compare_exchange_strong(state, running, std::memory_order_acquire)) {
#if JUCE_MAC
                if (workgroup_ != joined) {
                    token.reset();
                    joined = workgroup_;
                    joined.join(token);
                    callerWorkgroup() = joined;
                }
#endif
#if !JUCE_WINDOWS && !JUCE_ANDROID
                // Here rather than in canPost, so the audio thread does not read the cpu topology or make the syscall.
                if (const int rank = rank_.load(std::memory_order_relaxed), audio = Calibration::audioCpu();
                    rank >= 0 && audio >= 0 && (rank != placedRank_ || audio != placedAudio_)) {
                    Calibration::pin(handle_, Calibration::helperCpu(rank));
                    placedRank_ = rank;
                    placedAudio_ = audio;
                }
#endif
                const long long wall = nowNs(), cpu = threadCpuNs();
                wakeNs_.fetch_add(wall - postedNs_, std::memory_order_relaxed);
                job_(context_);
                jobWallNs_.fetch_add(nowNs() - wall, std::memory_order_relaxed);
                jobCpuNs_.fetch_add(threadCpuNs() - cpu, std::memory_order_relaxed);
                state_.store(done, std::memory_order_release);
                wake();
            } else {
                sleepWhile(state);
            }
        }
    }

    std::atomic<int> state_{idle};
    std::atomic<long long> jobWallNs_{0}, jobCpuNs_{0}, wakeNs_{0};
    long long postedNs_ = 0;
    std::atomic<bool> started_{false};
    bool priorityMatched_ = false, realtime_ = false, ownRealtime_ = false;
    std::atomic<int> rank_{-1}, tid_{-1};
    int placedRank_ = -1, placedAudio_ = -1;
    void (*job_)(void*) = nullptr;
    void* context_ = nullptr;
#if JUCE_MAC
    juce::AudioWorkgroup workgroup_;
#endif
#if !JUCE_WINDOWS
    pthread_t handle_{}; // set by the worker before started_: thread_ itself may still be unassigned then
#endif
    std::thread thread_;
};

} // namespace livewdf

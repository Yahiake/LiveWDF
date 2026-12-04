#pragma once
// Diag only (bench, never merged): per pipelined block, each chain helper's wake-up, clock, time off its core and
// longest chunk, and where the audio thread waited for them.

#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#if defined(__linux__) && !defined(__ANDROID__)
#include <fcntl.h>
#include <linux/perf_event.h>
#include <sched.h>
#include <sys/syscall.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>
#endif

namespace livewdf::diag {

inline long long nowNs() noexcept { return std::chrono::steady_clock::now().time_since_epoch().count(); }

// The calling thread's user cycles (a perf counter opened on first use) and its cpu time, as the bench reads the audio thread's.
struct Perf { long long cycles = -1, taskNs = -1; };
inline Perf readPerf() noexcept {
#if defined(__linux__) && !defined(__ANDROID__)
    thread_local int fd = [] {
        perf_event_attr attr{};
        attr.size = sizeof attr;
        attr.type = PERF_TYPE_HARDWARE;
        attr.config = PERF_COUNT_HW_CPU_CYCLES;
        attr.exclude_kernel = 1;
        attr.exclude_hv = 1;
        return static_cast<int>(syscall(SYS_perf_event_open, &attr, 0, -1, -1, 0));
    }();
    unsigned long long cycles = 0;
    timespec t{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    const long long task = t.tv_sec * 1'000'000'000LL + t.tv_nsec;
    return {fd >= 0 && ::read(fd, &cycles, sizeof cycles) == static_cast<long>(sizeof cycles) ? static_cast<long long>(cycles) : -1, task};
#else
    return {};
#endif
}

inline long long involuntarySwitches() noexcept {
#if defined(__linux__) && !defined(__ANDROID__)
    rusage usage{};
    getrusage(RUSAGE_THREAD, &usage);
    return usage.ru_nivcsw;
#else
    return 0;
#endif
}

inline int cpuNow() noexcept {
#if defined(__linux__)
    return sched_getcpu();
#else
    return -1;
#endif
}

// LIVEWDF_DIAG_THREADS=1: every BlockWorker keeps the counters below; the bench logs them per block.
inline bool threadsOn() noexcept {
    static const bool on = [] { const char* e = std::getenv("LIVEWDF_DIAG_THREADS"); return e && *e == '1'; }();
    return on;
}

// Time this thread spent in cpuRelax loops waiting on another thread.
inline thread_local long long spinNs = 0;
struct Spin {
    long long began = threadsOn() ? nowNs() : 0;
    ~Spin() { if (began) spinNs += nowNs() - began; }
};

// /proc/thread-self/schedstat: on-cpu ns and ns runnable on a run queue without a cpu.
struct Sched { long long cpuNs = 0, queuedNs = 0; };
inline Sched readSched() noexcept {
#if defined(__linux__) && !defined(__ANDROID__)
    thread_local int fd = ::open("/proc/thread-self/schedstat", O_RDONLY | O_CLOEXEC);
    char text[96]{};
    if (fd < 0 || ::pread(fd, text, sizeof text - 1, 0) <= 0) return {};
    Sched s{};
    std::sscanf(text, "%lld %lld", &s.cpuNs, &s.queuedNs);
    return s;
#else
    return {};
#endif
}

inline std::array<long long, 2> switches() noexcept { // voluntary, involuntary
#if defined(__linux__) && !defined(__ANDROID__)
    rusage usage{};
    getrusage(RUSAGE_THREAD, &usage);
    return {usage.ru_nvcsw, usage.ru_nivcsw};
#else
    return {0, 0};
#endif
}

// One per BlockWorker, written only by its thread; sums since start, so the bench diffs them per block.
struct Worker {
    std::atomic<int> tid{0};
    const char* kind = "worker";
    std::atomic<long long> jobs{0}, wakeNs{0}, wakeMaxNs{0}, wakeQueuedNs{0}, parkedNs{0}, wallNs{0}, cpuNs{0}, queuedNs{0},
        voluntary{0}, involuntary{0}, migrations{0}, spin{0}, notParked{0}, lastCpu{-1}, firstCpu{-1};
};
inline std::array<Worker, 64> workers{};
inline std::atomic<int> workerCount{0};

struct Job {
    long long postNs = 0, loopNs = 0, startNs = 0, endNs = 0, joinNs = 0;
    long long spinNs = 0, runNs = 0, runTaskNs = 0, runCycles = 0, switches = 0, taskNs = 0, cycles = 0;
    long long firstNs = -1, firstTaskNs = 0, firstCycles = 0;
    long long maxNs = 0, maxTaskNs = 0, maxCycles = 0, maxFrom = -1;
    int lo = 0, hi = 0, chunks = 0, cpu = -1;
    unsigned units = 0;
    bool started = false, taken = false;
    void chunk(long long wallNs, const Perf& a, const Perf& b, int from) noexcept {
        const long long task = b.taskNs - a.taskNs, cyc = b.cycles - a.cycles;
        runNs += wallNs;
        runTaskNs += task;
        runCycles += cyc;
        if (firstNs < 0)
            firstNs = wallNs, firstTaskNs = task, firstCycles = cyc;
        if (wallNs > maxNs)
            maxNs = wallNs, maxTaskNs = task, maxCycles = cyc, maxFrom = from;
        ++chunks;
    }
};

struct Block {
    long long startNs = 0, cutoffNs = 0;
    long long waitNs = 0, outputWaitNs = 0, inflightNs = 0, takeoverNs = 0, ownNs = 0, finalOutputNs = 0, joinNs = 0;
    long long takeAtNs = -1;
    int workers = 0, takenJob = -1, takenStages = 0;
    bool late = false, unclaimed = false;
    std::array<Job, 8> jobs{};
};

} // namespace livewdf::diag

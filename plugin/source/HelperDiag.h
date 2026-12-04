#pragma once
// Diag only (bench, never merged): per pipelined block, each chain helper's wake-up, clock, time off its core and
// longest chunk, and where the audio thread waited for them.

#include <array>
#include <chrono>
#if defined(__linux__) && !defined(__ANDROID__)
#include <linux/perf_event.h>
#include <sched.h>
#include <sys/syscall.h>
#include <sys/resource.h>
#include <unistd.h>
#endif

namespace livewdf::diag {

inline long long nowNs() noexcept { return std::chrono::steady_clock::now().time_since_epoch().count(); }

// The calling thread's user cycles and on-cpu time, one read of a perf group opened on first use.
struct Perf { long long cycles = -1, taskNs = -1; };
inline Perf readPerf() noexcept {
#if defined(__linux__) && !defined(__ANDROID__)
    thread_local int leader = [] {
        const auto open = [](unsigned type, unsigned long long config, int group) {
            perf_event_attr attr{};
            attr.size = sizeof attr;
            attr.type = type;
            attr.config = config;
            attr.exclude_kernel = 1;
            attr.exclude_hv = 1;
            attr.read_format = PERF_FORMAT_GROUP;
            return static_cast<int>(syscall(SYS_perf_event_open, &attr, 0, -1, group, 0));
        };
        const int fd = open(PERF_TYPE_HARDWARE, PERF_COUNT_HW_CPU_CYCLES, -1);
        return fd >= 0 && open(PERF_TYPE_SOFTWARE, PERF_COUNT_SW_TASK_CLOCK, fd) >= 0 ? fd : -1;
    }();
    struct { unsigned long long n, v[2]; } values{};
    if (leader < 0 || ::read(leader, &values, sizeof values) != static_cast<long>(sizeof values) || values.n != 2)
        return {};
    return {static_cast<long long>(values.v[0]), static_cast<long long>(values.v[1])};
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

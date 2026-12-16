#include "../source/BlockWorker.h"

#include <cstdio>
#if JUCE_MAC
#include <mach/mach_time.h>
#endif

// The worker pins itself through Calibration, which pulls in the whole engine; the test runs unpinned.
int livewdf::Calibration::helperCpu(int) noexcept { return -1; }
bool livewdf::Calibration::pin(std::thread::native_handle_type, int) noexcept { return false; }

// Makes the calling thread the kind an audio callback runs on; false where the system refuses.
static bool callerRealtime() {
#if JUCE_MAC
    mach_timebase_info_data_t timebase{};
    mach_timebase_info(&timebase);
    const auto period = static_cast<uint32_t>(256.0 / 48000.0 * 1e9 * timebase.denom / timebase.numer);
    thread_time_constraint_policy_data_t policy{period, period / 2, period, true};
    return thread_policy_set(pthread_mach_thread_np(pthread_self()), THREAD_TIME_CONSTRAINT_POLICY,
                             reinterpret_cast<thread_policy_t>(&policy), THREAD_TIME_CONSTRAINT_POLICY_COUNT) == KERN_SUCCESS;
#elif JUCE_WINDOWS
    return true;
#else
    sched_param param{sched_get_priority_min(SCHED_FIFO) + 10};
    return pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0;
#endif
}

// A joined job runs on the worker when the caller is real-time, and never goes to a worker that could not match it.
int main() {
    const bool realtime = callerRealtime();
    livewdf::BlockWorker worker;
    worker.start();
    while (!worker.started())
        std::this_thread::yield();
    std::thread::id ranOn;
    auto job = [&ranOn] { ranOn = std::this_thread::get_id(); };
    const bool posted = worker.post(job);
    if (posted) {
        for (const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(1);
             !worker.claimed() && std::chrono::steady_clock::now() < until;)
            std::this_thread::yield();
        if (worker.takeBack())
            job();
        worker.join();
    }
    const bool onWorker = posted && ranOn != std::this_thread::get_id();
    std::printf("caller realtime %d, posted %d, worker realtime %d, ran on worker %d\n", realtime, posted, worker.realtime(), onWorker);
    return realtime ? !(worker.realtime() && onWorker) : posted;
}

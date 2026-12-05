#pragma once
// Diagnostic only (LIVEWDF_DIAG_STARTUP): timestamps of the first callbacks and of prepare/state loads, dumped once to stderr.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <sys/syscall.h>
#include <unistd.h>

namespace startupdiag {
inline const bool on = std::getenv("LIVEWDF_DIAG_STARTUP") != nullptr;
inline std::int64_t now() { return std::chrono::steady_clock::now().time_since_epoch().count(); }
struct Event { std::int64_t t; char kind; int tid; int info; };
inline std::array<Event, 4096> events{};
inline std::atomic<int> eventCount{0};
inline void event(char kind, int info = 0) {
    if (!on) return;
    if (const int i = eventCount.fetch_add(1); i < static_cast<int>(events.size()))
        events[static_cast<size_t>(i)] = {now(), kind, static_cast<int>(syscall(SYS_gettid)), info};
}
inline std::array<std::int64_t, 12000> enter{}, leave{};
inline int blocks = 0;  // audio thread only
inline std::atomic<bool> dumped{false};
inline void dumpOnce() {
    if (!on || blocks < static_cast<int>(enter.size()) || dumped.exchange(true)) return;
    timespec real{};
    clock_gettime(CLOCK_REALTIME, &real);
    const auto steady = now();
    std::fprintf(stderr, "DIAG clock steady %lld real %lld.%09ld\n", (long long)steady, (long long)real.tv_sec, real.tv_nsec);
    for (int i = 0; i < std::min(eventCount.load(), static_cast<int>(events.size())); ++i)
        std::fprintf(stderr, "DIAG ev %lld %c %d %d\n", (long long)events[i].t, events[i].kind, events[i].tid, events[i].info);
    for (size_t i = 0; i < enter.size(); ++i)
        std::fprintf(stderr, "DIAG blk %zu %lld %lld\n", i, (long long)enter[i], (long long)leave[i]);
    std::fflush(stderr);
}
}

#pragma once

#include "ChainSlots.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <utility>

namespace livewdf {

// Busy time per block as a share of the block's real-time budget, waits for other threads left out: slot 0 is the
// callback's thread, the others are the pipeline workers; `right` is the right engines' time of the units a thread plays,
// each on a worker of its own. `whole` is the whole callback, waits included.
// The audio thread writes, except slot 0's units, which the message thread finds; the editor reads.
struct CpuMeter {
    struct Thread {
        std::atomic<float> load{0}, peak{0}, right{0}; // the last block, and the worst one since the editor last took it
        std::atomic<float> budget{0};        // what the table expects of the units it plays
        std::atomic<unsigned> units{0};      // bit per chain unit the thread plays; the cab's bit is the amp's power section
        std::atomic<int> misses{0};
    };
    std::array<Thread, chain::circuitSlots.size() + 2> thread; // the callback, one per worker
    std::atomic<float> whole{0}, wholePeak{0};
    std::atomic<int> active{1};
    std::atomic<int> cuts{0}; // blocks a unit was cut short or played its stand-in in

    void publish(int i, double busyNs, double budgetNs, unsigned units = 0) noexcept {
        auto& t = thread[static_cast<size_t>(i)];
        const auto share = static_cast<float>(busyNs / budgetNs);
        t.load.store(share, std::memory_order_relaxed);
        if (share > t.peak.load(std::memory_order_relaxed))
            t.peak.store(share, std::memory_order_relaxed);
        if (i > 0)
            t.units.store(units, std::memory_order_relaxed);
    }
    void miss(int i) noexcept { thread[static_cast<size_t>(i)].misses.fetch_add(1, std::memory_order_relaxed); }
    void cut(int unit, std::chrono::steady_clock::time_point cutoff) noexcept {
        cuts.fetch_add(1, std::memory_order_relaxed);
        if (int none = -1; cutUnit.compare_exchange_strong(none, unit))
            cutoffAt = cutoff;
    }

    // What one late callback did. The audio thread fills the ring, the processor's timer empties it.
    struct Late {
        double gapNs, ranNs, cycleNs, pastCutoffNs;
        long long capped;
        int cutUnit;
        bool armed, locked;
        const char* cause() const noexcept {
            return locked ? "skipped a circuit the control side held" : ranNs <= cycleNs ? "started late" : cutUnit >= 0 ? "ran long after falling back" : capped > 0 ? "work cap" : "ran long, no fallback";
        }
    };
    std::array<Late, 64> late{};
    std::atomic<unsigned> lateWritten{0}, lateRead{0};
    const char* lastCause = nullptr; // message thread
    static inline bool keepLog = true; // off in the bench, whose late blocks are not the user's
    // This callback's, from every thread playing it.
    std::atomic<bool> armed{false};
    std::atomic<int> cutUnit{-1};
    std::atomic<long long> capped{0};
    std::atomic<int> locked{0}; // so far: blocks, or chunks of one, a circuit was skipped in for the control side's lock
    int lockedBefore = 0;
    std::atomic<std::chrono::steady_clock::time_point> cutoffAt{};
    std::chrono::steady_clock::time_point entered{};
    bool ranLong = true; // the callback before, or it never reached the meter
    double lastLagNs = 0, lastCycleNs = 0;

    void note(std::chrono::steady_clock::time_point start, double ranNs, double cycleNs, bool ownDevice) noexcept {
        using Ns = std::chrono::duration<double, std::nano>;
        const double gapNs = Ns(start - entered).count();
        // The device gives no cycle start, so an entry is late by its gap over the cycle, less what the entries before
        // came early in a burst. A host's own schedule, a pause and the wake after an overrun say nothing.
        const double lagNs = ownDevice && !ranLong && gapNs < 5e8 ? gapNs - lastCycleNs : 0.;
        lastLagNs = std::min(0., .9 * lastLagNs) + lagNs;
        ranLong = ranNs > cycleNs;
        const unsigned at = lateWritten.load(std::memory_order_relaxed);
        const int lockedNow = locked.load(std::memory_order_relaxed);
        const bool skipped = std::exchange(lockedBefore, lockedNow) != lockedNow;
        if ((skipped || std::max(0., lastLagNs) + ranNs > cycleNs) && at - lateRead.load(std::memory_order_acquire) < late.size()) {
            late[at % late.size()] = {gapNs, ranNs, cycleNs, std::max(0., Ns(start - cutoffAt.load()).count() + ranNs), capped, cutUnit, armed, skipped};
            lateWritten.store(at + 1, std::memory_order_release);
        }
        entered = start;
        lastCycleNs = cycleNs;
        armed = false;
        cutUnit = -1;
        capped = 0;
    }

    // This thread's time spent waiting for other threads, so far.
    static long long& waitedNs() noexcept {
        thread_local long long ns = 0;
        return ns;
    }

    // The whole callback; a late finish is a miss.
    struct Scope {
        Scope(CpuMeter& m, bool on, double budget, bool live, bool device) noexcept
            : meter(on ? &m : nullptr), budgetNs(budget), realtime(live), ownDevice(device), waited(waitedNs()), start(std::chrono::steady_clock::now()) {}
        ~Scope() {
            if (!meter)
                return;
            const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - start).count();
            meter->publish(0, ns - static_cast<double>(waitedNs() - waited), budgetNs);
            const auto share = static_cast<float>(ns / budgetNs);
            meter->whole.store(share, std::memory_order_relaxed);
            if (share > meter->wholePeak.load(std::memory_order_relaxed))
                meter->wholePeak.store(share, std::memory_order_relaxed);
            if (ns > budgetNs)
                meter->miss(0);
            if (realtime)
                meter->note(start, ns, budgetNs, ownDevice);
        }
        CpuMeter* meter;
        double budgetNs;
        bool realtime, ownDevice;
        long long waited;
        std::chrono::steady_clock::time_point start;
    };
};

} // namespace livewdf

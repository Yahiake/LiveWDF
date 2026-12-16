#pragma once

#include "ChainSlots.h"

#include <array>
#include <atomic>
#include <chrono>

namespace livewdf {

// Busy time per block as a share of the block's real-time budget: slot 0 is the whole callback, the others are the
// pipeline workers. The audio thread writes, except slot 0's units, which the message thread finds; the editor reads.
struct CpuMeter {
    struct Thread {
        std::atomic<float> load{0}, peak{0}; // the last block, and the worst one since the editor last took it
        std::atomic<float> budget{0};        // what the table expects of the units it plays
        std::atomic<unsigned> units{0};      // bit per chain unit the thread plays; the cab's bit is the amp's power section
        std::atomic<int> misses{0};
    };
    std::array<Thread, chain::circuitSlots.size() + 3> thread; // the callback, one per worker, the amp's right engine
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
    void cut() noexcept { cuts.fetch_add(1, std::memory_order_relaxed); }

    // The whole callback; a late finish is a miss.
    struct Scope {
        Scope(CpuMeter& m, bool on, double budget) noexcept
            : meter(on ? &m : nullptr), budgetNs(budget), start(std::chrono::steady_clock::now()) {}
        ~Scope() {
            if (!meter)
                return;
            const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - start).count();
            meter->publish(0, ns, budgetNs);
            if (ns > budgetNs)
                meter->miss(0);
        }
        CpuMeter* meter;
        double budgetNs;
        std::chrono::steady_clock::time_point start;
    };
};

} // namespace livewdf

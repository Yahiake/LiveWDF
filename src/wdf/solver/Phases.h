#pragma once
// DIAGNOSTIC ONLY (diag/block-route-breakdown): LIVEWDF_PHASES=<N> times every phase of 1 in N engine steps with rdtsc,
// and every step, exactStep and bench block in full; the bench arms it after warm-up and the table prints at exit.
#include <x86intrin.h>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace wdf::phases {

enum P : int {
    Top, Sources, ExactAffine, Drive, OpenCircuit, LampCensus, RouteTry, BlockWrap, Predict, LagIn, PinBefore,
    Blk0, Blk1, Blk2, Blk3, Blk4, Blk5, Blk6, Blk7, Resolve, VerifyCurrents, VerifyResidual, Repair, LagOut, PinAfter,
    Accept, Fallback, OtherSolve, AfterSolve, Reconstruct, RangeChecks, DeviceState, ReactiveCommit, Tail, Count
};
inline const char* name(int p) {
    static const char* n[] = {"top (resets, safe copies)", "sources (eoff/roff/isrc)", "exact/affine route checks",
        "assembleDrive (u = Xe w)", "openCircuitVoltages (vOc)", "lamp fold + census gate", "solveRootByRoute tries",
        "block-route wrapper (contexts, view)", "predictLaterGrids", "laggedIntoOpenCircuit(-1)", "pinTriodeDomains before",
        "block 0", "block 1", "block 2", "block 3", "block 4", "block 5", "block 6", "block 7", "resolveMissedGrids",
        "verify currentsOnlyInto", "verify residualInto+fixups+maxAbs", "repair sweeps", "laggedIntoOpenCircuit(+1)",
        "pinTriodeDomains after", "accept (vvPrev copies)", "fallback joint Newton", "other root solve (joint/groups)",
        "after solve (retries, cooldown)", "reconstructNodes", "finishStep range checks", "finishStep device states",
        "finishStep reactive commit", "tail"};
    return n[p];
}

struct Engine {
    int K = 0;
    std::string partition;
    std::uint64_t cyc[Count] = {}, stepCycAll = 0, stepCycSampled = 0;
    long long hits[Count] = {}, steps = 0, sampled = 0;
    long long blkScalar[8] = {}, blkNewton[8] = {}, blkIters[8] = {}, blkEvals[8] = {};
    long long blockRoute = 0, resolveConducts = 0, resolveRedo = 0, verifies = 0, verifySkipCurrents = 0, repairSweeps = 0,
              pinChanged = 0, fallbacks = 0, otherSolve = 0, routed = 0;
};

struct Global {
    std::mutex mu;
    std::vector<std::unique_ptr<Engine>> all;
    bool armed = false;
    std::chrono::steady_clock::time_point t0;
    std::uint64_t c0 = 0;
    std::uint64_t blockCyc = 0, exactCyc = 0;
    long long blocks = 0, exactSteps = 0;
};
inline Global& g() { static Global* G = new Global; return *G; }
inline int every() {
    static const int n = [] { const char* e = std::getenv("LIVEWDF_PHASES"); return e ? std::max(1, std::atoi(e)) : 0; }();
    return n;
}
inline thread_local Engine* cur = nullptr;
inline thread_local std::uint64_t last = 0;

inline void mark(int p) noexcept {
    if (!cur) return;
    const std::uint64_t t = __rdtsc();
    cur->cyc[p] += t - last;
    ++cur->hits[p];
    last = t;
}

inline void dump() {
    auto& G = g();
    std::lock_guard<std::mutex> lock(G.mu);
    const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - G.t0).count();
    const double nsPerCyc = ns / static_cast<double>(__rdtsc() - G.c0);
    std::fprintf(stderr, "PHASES every %d, tsc %.4f ns/cycle, bench blocks %lld: block total %.1f us/block, exactStep %.3f us x %lld\n",
                 every(), nsPerCyc, G.blocks, G.blocks ? G.blockCyc * nsPerCyc / 1e3 / G.blocks : 0.0,
                 G.exactSteps ? G.exactCyc * nsPerCyc / 1e3 / G.exactSteps : 0.0, G.exactSteps);
    for (auto& e : G.all) {
        if (e->steps == 0) continue;
        const double s = static_cast<double>(e->sampled);
        std::fprintf(stderr, "ENGINE K=%d steps %lld sampled %lld: step mean all %.4f us, sampled %.4f us, unsampled %.4f us\n  partition: %s\n",
                     e->K, e->steps, e->sampled, e->stepCycAll * nsPerCyc / 1e3 / e->steps,
                     s ? e->stepCycSampled * nsPerCyc / 1e3 / s : 0.0,
                     e->steps > e->sampled ? (e->stepCycAll - e->stepCycSampled) * nsPerCyc / 1e3 / (e->steps - e->sampled) : 0.0,
                     e->partition.c_str());
        std::uint64_t sum = 0;
        for (int p = 0; p < Count; ++p) sum += e->cyc[p];
        for (int p = 0; p < Count; ++p)
            if (e->hits[p])
                std::fprintf(stderr, "  ROW %-2d %-38s %8.4f us/sample  %5.1f %%  hits/sample %.3f\n", p, name(p),
                             s ? e->cyc[p] * nsPerCyc / 1e3 / s : 0.0, 100.0 * e->cyc[p] / std::max<std::uint64_t>(sum, 1), e->hits[p] / s);
        std::fprintf(stderr, "  ROWSUM %.4f us/sample (sampled step total %.4f)\n", sum * nsPerCyc / 1e3 / s,
                     e->stepCycSampled * nsPerCyc / 1e3 / s);
        for (int b = 0; b < 8; ++b)
            if (e->blkScalar[b] + e->blkNewton[b])
                std::fprintf(stderr, "  BLOCK %d scalar %.3f newton %.3f iters %.3f evals %.3f per sample\n", b, e->blkScalar[b] / s,
                             e->blkNewton[b] / s, e->blkIters[b] / s, e->blkEvals[b] / s);
        std::fprintf(stderr, "  COUNTS per sample: blockRoute %.4f routed %.4f other %.4f resolveConducts %.4f resolveRedoBlocks %.4f "
                     "verifies %.4f verifySkipCurrents %.4f repairSweeps %.5f pinChanged %.5f fallbacks %.5f\n",
                     e->blockRoute / s, e->routed / s, e->otherSolve / s, e->resolveConducts / s, e->resolveRedo / s, e->verifies / s,
                     e->verifySkipCurrents / s, e->repairSweeps / s, e->pinChanged / s, e->fallbacks / s);
    }
}

inline Engine* make() {
    auto& G = g();
    std::lock_guard<std::mutex> lock(G.mu);
    static const bool registered = (std::atexit(dump), true);
    (void)registered;
    G.all.push_back(std::make_unique<Engine>());
    return G.all.back().get();
}

inline void arm() {
    auto& G = g();
    if (G.armed || !every()) return;
    G.t0 = std::chrono::steady_clock::now();
    G.c0 = __rdtsc();
    G.armed = true;
}

struct Handle {
    Engine* e = nullptr;
    long long n = 0;
    Handle() = default;
    Handle(const Handle&) {}
    Handle& operator=(const Handle&) { return *this; }
};

// One engine step: total always, phases on 1 in N.
struct Step {
    Engine* e = nullptr;
    std::uint64_t t0 = 0;
    bool sampled = false;
    explicit Step(Handle& h, int K) noexcept {
        if (!every() || !g().armed) return;
        if (!h.e) { h.e = make(); h.e->K = K; }
        e = h.e;
        sampled = (h.n++ % every()) == 0;
        t0 = __rdtsc();
        if (sampled) { cur = e; last = t0; }
    }
    ~Step() {
        if (!e) return;
        if (sampled) mark(Tail);
        const std::uint64_t dt = __rdtsc() - t0;
        ++e->steps;
        e->stepCycAll += dt;
        if (sampled) { ++e->sampled; e->stepCycSampled += dt; cur = nullptr; }
    }
};

}  // namespace wdf::phases

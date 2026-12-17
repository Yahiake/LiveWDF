#pragma once
// DIAGNOSTIC ONLY (perf/amp-section-coupling census): LIVEWDF_CENSUS=1 prints per-engine solve counters at exit.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace wdf::census {

struct Engine {
    std::string partition, lagPartition;
    int K = 0, nRed = 0;
    long long steps = 0, routed = 0, explicitG = 0, blocks = 0, lagBlocks = 0, joint = 0, cooldown = 0, other = 0;
    long long fallbacks = 0, failedFallbacks = 0, verify = 0, repairs = 0, resolves = 0;
    long long iters = 0, evals = 0, jointIters = 0, jointEvals = 0, jointLu = 0, blockLu = 0, blockLuN3 = 0;
    double prepNs = 0, pinNs = 0, stepNs = 0, routeNs = 0, passNs = 0, resolveNs = 0, verifyNs = 0, repairNs = 0, fallbackNs = 0, jointNs = 0;
    long long fbIters = 0, fbEvals = 0;
    std::vector<long long> blkCalls, blkIters, blkEvals;
    std::vector<double> blkNs;
    std::vector<float> chunkUs;
    std::vector<int> chunkEvals, chunkFallbacks;
    double curNs = 0;
    long long curEvals = 0, curFb = 0;
    int inChunk = 0;
    void slot(int s) {
        if (static_cast<int>(blkCalls.size()) <= s) {
            blkCalls.resize(s + 1); blkIters.resize(s + 1); blkEvals.resize(s + 1); blkNs.resize(s + 1);
        }
    }
};

struct Handle {
    Engine* e = nullptr;
    Handle() = default;
    Handle(const Handle&) {}
    Handle& operator=(const Handle&) { return *this; }
};

inline bool on() {
    static const bool o = std::getenv("LIVEWDF_CENSUS") != nullptr;
    return o;
}
inline double now() {
    return static_cast<double>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
}
inline thread_local Engine* current = nullptr;

inline std::mutex& mu() { static std::mutex m; return m; }
inline std::vector<std::unique_ptr<Engine>>& all() { static std::vector<std::unique_ptr<Engine>> v; return v; }

inline double pct(std::vector<double> v, double p) {
    if (v.empty()) return 0;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, static_cast<size_t>(p * v.size()))];
}

inline void dump() {
    std::lock_guard<std::mutex> lock(mu());
    for (auto& e : all()) {
        if (e->steps < 1000) continue;
        const double n = static_cast<double>(e->steps);
        std::fprintf(stderr, "CENSUS K=%d nRed=%d steps=%lld\n  partition: %s\n  lag partition: %s\n", e->K, e->nRed, e->steps,
                     e->partition.c_str(), e->lagPartition.c_str());
        std::fprintf(stderr, "  route share: routed %.3f explicit %.3f blocks %.3f lagBlocks %.3f joint %.3f cooldown %.3f other %.3f\n",
                     e->routed / n, e->explicitG / n, e->blocks / n, e->lagBlocks / n, e->joint / n, e->cooldown / n, e->other / n);
        std::fprintf(stderr, "  per sample: ns %.0f (route-try %.0f pass %.0f resolve %.0f verify %.0f repair %.0f fallback %.0f joint %.0f)\n",
                     e->stepNs / n, e->routeNs / n, e->passNs / n, e->resolveNs / n, e->verifyNs / n, e->repairNs / n,
                     e->fallbackNs / n, e->jointNs / n);
        std::fprintf(stderr, "  per sample: prep ns %.0f pin ns %.0f\n", e->prepNs / n, e->pinNs / n);
        std::fprintf(stderr, "  per sample: iters %.2f evals %.2f | joint(non-block) iters %.2f evals %.2f LU %.3f | fallback iters %.2f evals %.2f\n",
                     e->iters / n, e->evals / n, e->jointIters / n, e->jointEvals / n, e->jointLu / n, e->fbIters / n, e->fbEvals / n);
        std::fprintf(stderr, "  per sample: fallbacks %.4f failedBlock %.4f verify %.3f repairs %.4f resolves %.4f blockLU %.3f (mean n^3 %.0f)\n",
                     e->fallbacks / n, e->failedFallbacks / n, e->verify / n, e->repairs / n, e->resolves / n, e->blockLu / n,
                     e->blockLu ? double(e->blockLuN3) / e->blockLu : 0.0);
        for (size_t s = 0; s < e->blkCalls.size(); ++s)
            std::fprintf(stderr, "    block pos %zu: calls/sample %.3f iters/sample %.2f evals/sample %.2f ns/sample %.0f\n", s,
                         e->blkCalls[s] / n, e->blkIters[s] / n, e->blkEvals[s] / n, e->blkNs[s] / n);
        std::vector<double> us(e->chunkUs.begin(), e->chunkUs.end()), ev(e->chunkEvals.begin(), e->chunkEvals.end()),
            fb(e->chunkFallbacks.begin(), e->chunkFallbacks.end());
        std::fprintf(stderr, "  per 128 block p50/p99: solve us %.0f/%.0f evals %.0f/%.0f fallbacks %.0f/%.0f\n", pct(us, 0.5),
                     pct(us, 0.99), pct(ev, 0.5), pct(ev, 0.99), pct(fb, 0.5), pct(fb, 0.99));
    }
}

inline Engine* make() {
    std::lock_guard<std::mutex> lock(mu());
    all();
    static const bool registered = (std::atexit(dump), true);
    (void)registered;
    all().push_back(std::make_unique<Engine>());
    return all().back().get();
}

struct Timer {
    double Engine::*m;
    Engine* e = current;
    double t0 = e ? now() : 0;
    ~Timer() { if (e) e->*m += now() - t0; }
};

}  // namespace wdf::census

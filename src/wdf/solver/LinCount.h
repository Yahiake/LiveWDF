#pragma once
// DIAGNOSTIC ONLY (diag/linstart-counts): LIVEWDF_LINCOUNT=1 prints per-engine Newton iterations and law evaluations per
// sample and per 128-sample block, and how often the kept-Jacobian start was tried and missed, at exit.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace wdf::lincount {

inline bool on() { static const bool o = std::getenv("LIVEWDF_LINCOUNT") != nullptr; return o; }
inline thread_local long long jointTry = 0, jointMiss = 0, blockTry = 0, blockMiss = 0;
constexpr int kDev = 24;
// per root device: kind, how often it carried the largest start error |v0 - root| on a miss / a hit, summed squared start error
inline thread_local int nDev = 0, kinds[kDev];
inline thread_local long long missArg[kDev], hitArg[kDev];
inline thread_local double missErr[kDev], hitErr[kDev];
inline thread_local std::vector<double> v0, i0;
// per root device: samples where it changed conduction (a port current crossed between ~0 and on) on a miss / a hit
inline thread_local long long missFlip[kDev], hitFlip[kDev];

struct Rec {
    int K = 0;
    long long skip = 0, jt = 0, jm = 0, bt = 0, bm = 0, rej0 = -1, rej = 0;
    std::vector<int> it, ev;
    int nd = 0, kd[kDev] = {}, shape = 0;
    long long ma[kDev] = {}, ha[kDev] = {}, mf[kDev] = {}, hf[kDev] = {};
    double me[kDev] = {}, he[kDev] = {};
};
struct Handle {  // an engine copy counts on its own
    Rec* r = nullptr;
    Handle() = default;
    Handle(const Handle&) {}
    Handle& operator=(const Handle&) { return *this; }
};
inline std::mutex& mu() { static std::mutex m; return m; }
inline std::vector<std::unique_ptr<Rec>>& all() { static std::vector<std::unique_ptr<Rec>> v; return v; }

inline void report() {
    std::lock_guard<std::mutex> l(mu());
    const auto q = [](std::vector<double> v, double p) {
        if (v.empty()) return 0.0;
        std::sort(v.begin(), v.end());
        return v[std::min(v.size() - 1, static_cast<size_t>(p * v.size()))];
    };
    const auto line = [&](const char* what, const std::vector<double>& v) {
        double s = 0; for (double x : v) s += x;
        std::fprintf(stderr, " %s mean %.3f p99 %.0f p99.9 %.0f max %.0f;", what, v.empty() ? 0.0 : s / v.size(), q(v, .99), q(v, .999),
                     v.empty() ? 0.0 : *std::max_element(v.begin(), v.end()));
    };
    for (size_t e = 0; e < all().size(); ++e) {
        const Rec& r = *all()[e];
        if (r.it.empty()) continue;
        std::vector<double> si(r.it.begin(), r.it.end()), se(r.ev.begin(), r.ev.end()), bi, be;
        for (size_t b = 0; b + 128 <= si.size(); b += 128) {
            double a = 0, c = 0;
            for (size_t k = b; k < b + 128; ++k) { a += si[k]; c += se[k]; }
            bi.push_back(a); be.push_back(c);
        }
        std::fprintf(stderr, "LINCOUNT engine %zu K=%d shape %d samples %zu |", e, r.K, r.shape, si.size());
        line("sample iters", si); line("sample evals", se); line("block iters", bi); line("block evals", be);
        std::fprintf(stderr, " joint start %lld missed %lld (%.3f%%); block start %lld missed %lld (%.3f%%); rejected or aborted %lld\n", r.jt, r.jm,
                     r.jt ? 100.0 * r.jm / r.jt : 0.0, r.bt, r.bm, r.bt ? 100.0 * r.bm / r.bt : 0.0, r.rej - std::max(r.rej0, 0LL));
        for (int d = 0; d < r.nd; ++d)
            std::fprintf(stderr, "LINWHY engine %zu dev %d kind*1000+comp %d | miss argmax %lld err2 %.3g flips %lld | hit argmax %lld err2 %.3g flips %lld\n", e, d, r.kd[d],
                         r.ma[d], r.me[d], r.mf[d], r.ha[d], r.he[d], r.hf[d]);
    }
}

/// One engine step's counts; the first 2 s (750 blocks of 128) per engine are warm-up and not kept.
inline void record(Handle& h, int K, long long iters, long long evals, long long rejects, int shape = 0) {
    Rec*& r = h.r;
    const long long jt = std::exchange(jointTry, 0), jm = std::exchange(jointMiss, 0);
    const long long bt = std::exchange(blockTry, 0), bm = std::exchange(blockMiss, 0);
    if (!on() || K <= 0) { nDev = 0; return; }
    if (!r) {
        std::lock_guard<std::mutex> l(mu());
        if (all().empty()) std::atexit(report);
        all().push_back(std::make_unique<Rec>());
        r = all().back().get();
        r->K = K;
        r->shape = shape;
        r->it.reserve(1 << 20); r->ev.reserve(1 << 20);
    }
    if (++r->skip <= 750 * 128) { for (int d = 0; d < nDev; ++d) { missFlip[d] = hitFlip[d] = 0; missArg[d] = hitArg[d] = 0; missErr[d] = hitErr[d] = 0; } return; }
    if (r->rej0 < 0) r->rej0 = rejects;
    r->rej = rejects;
    r->it.push_back(static_cast<int>(iters)); r->ev.push_back(static_cast<int>(evals));
    r->jt += jt; r->jm += jm; r->bt += bt; r->bm += bm;
    r->nd = std::max(r->nd, nDev);
    for (int d = 0; d < nDev; ++d) {
        r->kd[d] = kinds[d]; r->mf[d] += missFlip[d]; r->hf[d] += hitFlip[d]; missFlip[d] = hitFlip[d] = 0; r->ma[d] += missArg[d]; r->ha[d] += hitArg[d]; r->me[d] += missErr[d]; r->he[d] += hitErr[d];
        missArg[d] = hitArg[d] = 0; missErr[d] = hitErr[d] = 0;
    }
}

}  // namespace wdf::lincount

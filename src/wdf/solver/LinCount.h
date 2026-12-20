#pragma once
// DIAGNOSTIC ONLY (diag/linstart-counts): LIVEWDF_LINCOUNT=1 prints per-engine Newton iterations and law evaluations per
// sample and per 128-sample block, and how often the kept-Jacobian start was tried and missed, at exit.
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

namespace wdf::lincount {

inline bool on() { static const bool o = std::getenv("LIVEWDF_LINCOUNT") != nullptr; return o; }
inline thread_local long long jointReject = 0, jointTry = 0, jointMiss = 0, blockTry = 0, blockMiss = 0;
/// LIVEWDF_LIN: unset = the rule, 0 = never, 2 = every played-Preview joint Newton.
inline int mode() { static const int m = [] { const char* e = std::getenv("LIVEWDF_LIN"); return e ? std::atoi(e) : 1; }(); return m; }
/// The linearised start's prediction against the sample's answer: worst port, its error, and whether the capped pass missed.
inline thread_local int worstPort = -1;
inline thread_local double worstErr = 0;
inline thread_local bool lastMiss = false;
inline thread_local std::string worstName;
/// Per root device, the start's largest port error against the sample's answer (filled by the engine after each started solve).
inline thread_local std::vector<std::pair<std::string, double>> deviceErr;

struct Rec {
    int K = 0;
    long long skip = 0, jr = 0, jt = 0, jm = 0, bt = 0, bm = 0, rej0 = -1, rej = 0;
    std::vector<int> it, ev;
    std::vector<char> miss;
    std::map<std::string, std::array<double, 4>> worst, device;  // device: misses, hits, sum err on misses, sum err on hits  // name -> misses, hits, sum err on misses, sum err on hits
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
        std::fprintf(stderr, "LINCOUNT engine %zu K=%d samples %zu |", e, r.K, si.size());
        line("sample iters", si); line("sample evals", se); line("block iters", bi); line("block evals", be);
        std::fprintf(stderr, " joint start %lld missed %lld (%.3f%%); block start %lld missed %lld (%.3f%%); rejected or aborted %lld\n", r.jt, r.jm,
                     r.jt ? 100.0 * r.jm / r.jt : 0.0, r.bt, r.bm, r.bt ? 100.0 * r.bm / r.bt : 0.0, r.rej - std::max(r.rej0, 0LL));
        // misses inside the dearest 1 % of blocks (by law evaluations), and per device: where the start's worst port sat
        if (!be.empty()) {
            const double cut = q(be, .99);
            long long in = 0, all = 0;
            for (size_t b = 0; b < be.size(); ++b)
                for (size_t k = b * 128; k < b * 128 + 128; ++k) { all += r.miss[k]; if (be[b] >= cut) in += r.miss[k]; }
            std::fprintf(stderr, "LINMISS engine %zu misses %lld in top1%%blocks %lld stopped at the first evaluation %lld\n", e, all, in, r.jr);
        }
        for (const auto& [n, w] : r.device)
            std::fprintf(stderr, "LINDEV engine %zu %s misses %.0f meanErrMiss %.3g meanErrHit %.3g\n", e, n.c_str(), w[0],
                         w[0] ? w[2] / w[0] : 0.0, w[1] ? w[3] / w[1] : 0.0);
        for (const auto& [n, w] : r.worst)
            std::fprintf(stderr, "LINWORST engine %zu %s misses %.0f hits %.0f meanErrMiss %.3g meanErrHit %.3g\n", e, n.c_str(), w[0], w[1],
                         w[0] ? w[2] / w[0] : 0.0, w[1] ? w[3] / w[1] : 0.0);
    }
}

/// One engine step's counts; the first 2 s (750 blocks of 128) per engine are warm-up and not kept.
inline void record(Handle& h, int K, long long iters, long long evals, long long rejects) {
    Rec*& r = h.r;
    const long long jr = std::exchange(jointReject, 0), jt = std::exchange(jointTry, 0), jm = std::exchange(jointMiss, 0);
    const long long bt = std::exchange(blockTry, 0), bm = std::exchange(blockMiss, 0);
    const std::string name = std::exchange(worstName, std::string{});
    const double err = worstErr;
    const auto devs = std::exchange(deviceErr, {});
    if (!on() || K <= 0) return;
    if (!r) {
        std::lock_guard<std::mutex> l(mu());
        if (all().empty()) std::atexit(report);
        all().push_back(std::make_unique<Rec>());
        r = all().back().get();
        r->K = K;
        r->it.reserve(1 << 20); r->ev.reserve(1 << 20);
    }
    if (++r->skip <= 750 * 128) return;
    if (r->rej0 < 0) r->rej0 = rejects;
    r->rej = rejects;
    r->it.push_back(static_cast<int>(iters)); r->ev.push_back(static_cast<int>(evals));
    r->miss.push_back(static_cast<char>(jm > 0));
    for (const auto& [n, d] : devs) {
        auto& w = r->device[n];
        w[jm > 0 ? 0 : 1] += 1; w[jm > 0 ? 2 : 3] += d;
    }
    if (!name.empty()) {
        auto& w = r->worst[name];
        w[jm > 0 ? 0 : 1] += 1; w[jm > 0 ? 2 : 3] += err;
    }
    r->jr += jr; r->jt += jt; r->jm += jm; r->bt += bt; r->bm += bm;
}

}  // namespace wdf::lincount

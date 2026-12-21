// Diag only (diag/pair-solve-replay). LWDF_PAIR_REPLAY=<out prefix> records, after LWDF_PAIR_SKIP played samples,
// LWDF_PAIR_N samples of the first engine with a pentode pair that plays (drive, root, currents, triode pins), then
// solves every sample again from the recorded previous one in three arms, their order alternating per sample:
// "today" (no linearised start), "lin" (the linearised start of PR #638) and "pair" (that start with the pentode pair
// eliminated, LIVEWDF_PAIR_SOLVE). Per arm and sample: iterations, law evaluations, ns, |v - recorded| in nV and
// converged, as int32 columns in <prefix>.<arm>.i32.
#include "wdf/EngineStep.h"
#include "wdf/solver/RootNewton.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace wdf {
struct PairReplayTap {
    static inline EngineStep* eng = nullptr;
    static inline long long calls = 0, other = 0, skip = 96000, N = 560000, recorded = 0;
    static inline std::vector<double> voc, vv, ii;
    static inline std::vector<unsigned char> pins;
    static inline std::string out;

    static void hook(EngineStep& e, int maxIter, double tol) {
        if (e.nPent_ < 2)
            return;
        if (!eng)
            eng = &e;
        if (&e != eng) {  // a warm-up engine (plan screening) went first: follow the one that plays
            if (++other > 4 * calls + 1000 && recorded == 0)
                eng = nullptr, calls = other = 0;
            return;
        }
        if (++calls <= skip)
            return;
        voc.insert(voc.end(), e.vOc_.begin(), e.vOc_.end());
        vv.insert(vv.end(), e.vv_.begin(), e.vv_.end());
        ii.insert(ii.end(), e.ii_.begin(), e.ii_.end());
        pins.insert(pins.end(), e.triodeDomainPin_.begin(), e.triodeDomainPin_.end());
        if (++recorded == N) {
            analyse(e, maxIter, tol);
            std::_Exit(0);
        }
    }

    static void analyse(EngineStep& e, int maxIter, double tol) {
        using clk = std::chrono::steady_clock;
        const size_t K = static_cast<size_t>(e.K_);
        e.deadline_ = clk::time_point::max();
        std::vector<int> cols[3];
        std::vector<double> J, scratch(K);
        // Diag variants: LWDF_PAIR_KEPT=<steps> for the start's pass (12 in the engine), LWDF_PAIR_NOSTEPLIMIT=1 drops the
        // per-row step limits in the pair arm (the study had none).
        const int kept = std::getenv("LWDF_PAIR_KEPT") ? std::atoi(std::getenv("LWDF_PAIR_KEPT")) : 12;
        const bool noStepLimit = std::getenv("LWDF_PAIR_NOSTEPLIMIT") != nullptr;
        const auto up = e.stepUp_, down = e.stepDown_;
        for (long long n = 2; n < N; ++n) {
            const auto at = [&](const std::vector<double>& x, long long m) { return x.begin() + m * K; };
            std::copy(at(vv, n - 1), at(vv, n), e.vv_.begin());
            std::copy(pins.begin() + (n - 1) * K, pins.begin() + n * K, e.triodeDomainPin_.begin());
            auto ctx = e.makeNewtonContext();
            solver::RootNewton::currentsInto(ctx, e.vv_, scratch, e.J_);
            J = e.J_;
            for (int j = 0; j < 3; ++j) {
                const int arm = n & 1 ? 2 - j : j;
                std::copy(at(voc, n), at(voc, n + 1), e.vOc_.begin());
                std::copy(at(vv, n - 1), at(vv, n), e.vv_.begin());
                std::copy(at(vv, n - 1), at(vv, n), e.vvPrev_.begin());
                std::copy(at(vv, n - 2), at(vv, n - 1), e.vvPrev2_.begin());
                std::copy(at(ii, n - 1), at(ii, n), e.ii_.begin());
                std::copy(pins.begin() + (n - 1) * K, pins.begin() + n * K, e.triodeDomainPin_.begin());
                e.J_ = J;
                e.keptV_ = e.vv_;
                e.keptV_[0] = arm ? e.keptV_[0] : NAN;
                solver::gPairSolve = arm == 2;
                e.newtonIters_ = 0, e.deviceEvals_ = 0, e.evalCap_ = std::numeric_limits<long long>::max();
                if (noStepLimit && arm == 2)
                    std::fill(e.stepUp_.begin(), e.stepUp_.end(), HUGE_VAL), std::fill(e.stepDown_.begin(), e.stepDown_.end(), HUGE_VAL);
                const auto t0 = clk::now();
                if (arm && kept != 12) {
                    auto c = e.makeNewtonContext();
                    solver::RootNewton::solveRootsNewton(c, maxIter, tol, e.staticBlockView(), e.vvPrev_, e.vvPrev2_, kept);
                } else
                    e.solveRootsNewton(maxIter, tol);
                const long long ns = std::chrono::duration_cast<std::chrono::nanoseconds>(clk::now() - t0).count();
                if (noStepLimit && arm == 2)
                    e.stepUp_ = up, e.stepDown_ = down;
                double err = 0.;
                static const bool resid = std::getenv("LWDF_PAIR_RESID") != nullptr;  // diag: full residual at the answer
                if (resid) {
                    auto c = e.makeNewtonContext();
                    std::vector<double> iF(K), JF = e.J_;
                    solver::RootNewton::currentsInto(c, e.vv_, iF, JF);
                    for (size_t r = 0; r < K; ++r) {
                        double f = e.vv_[r] - e.vOc_[r];
                        for (size_t q = 0; q < K; ++q)
                            f += c.Z[r * K + q] * iF[q];
                        err = std::max(err, std::abs(f));
                    }
                } else
                    for (size_t r = 0; r < K; ++r)
                        err = std::max(err, std::abs(e.vv_[r] - vv[n * K + r]));
                cols[arm].insert(cols[arm].end(), {int(e.newtonIters_), int(e.deviceEvals_), int(std::min<long long>(ns, 2000000000)),
                                                   int(std::min(err * 1e9, 2e9)), int(e.lastConverged_)});
            }
        }
        const char* names[3] = {"today", "lin", "pair"};
        for (int a = 0; a < 3; ++a)
            if (FILE* f = std::fopen((out + "." + names[a] + ".i32").c_str(), "wb")) {
                std::fwrite(cols[a].data(), sizeof(int), cols[a].size(), f);
                std::fclose(f);
            }
        std::fprintf(stderr, "pair replay: K %zu samples %lld maxIter %d tol %g modeTol %g\n", K, N, maxIter, tol, e.modeTol_);
    }
};
}  // namespace wdf

namespace {
struct Install {
    Install() {
        const char* path = std::getenv("LWDF_PAIR_REPLAY");
        if (!path)
            return;
        wdf::PairReplayTap::out = path;
        if (const char* v = std::getenv("LWDF_PAIR_SKIP"))
            wdf::PairReplayTap::skip = std::atoll(v);
        if (const char* v = std::getenv("LWDF_PAIR_N"))
            wdf::PairReplayTap::N = std::atoll(v);
        wdf::gStepSolvedHook = wdf::PairReplayTap::hook;
    }
} install;
}  // namespace

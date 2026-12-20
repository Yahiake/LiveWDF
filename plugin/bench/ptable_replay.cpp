// Diag only (diag/power-table-replay): can a tiny neural estimator of the power section's nonlinear SOLUTION,
// followed by a fixed number of Newton steps, replace its per-sample Newton? LWDF_PTABLE=<out prefix> hooks every
// root solve of the first engine with a pentode pair and records, after LWDF_PTABLE_SKIP warm-up samples, the block's
// input vector p (open-circuit voltages at the ports the laws read, other ports' currents folded in) and the
// engine's solution for LWDF_PTABLE_N samples. Then, inside the process and with the engine's own device laws:
//   LWDF_PTABLE_DUMP=<file>    training data: Z, and per sample p, v, the law Jacobian blocks, kink/hard flags,
//   spectrum                   principal directions of p, raw and weighted by the solve's sensitivity (I + Z J)^-1,
//   LWDF_PTABLE_MODELS=<files> streaming estimators (dense, causal dilated conv, GRU layers) run over the samples,
//                              then 0/1/2 plain Newton steps; residual of the true equations against 20 uV,
//   timing                     each estimator, one Newton step, the verify, and today's joint Newton on the states.
// LWDF_PTABLE_BLOCK=1: the whole amp's pentode block instead of the whole engine.
#include "wdf/EngineStep.h"
#include "wdf/solver/RootClosedForms.h"
#include "wdf/solver/RootNewton.h"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <random>
#include <string>
#include <vector>

namespace wdf {
using namespace solver;
using clk = std::chrono::steady_clock;
static double secs(clk::time_point t) { return std::chrono::duration<double>(clk::now() - t).count(); }
static constexpr double kTol = 20e-6;

// ---- small dense linear algebra (row-major) ----
static bool luSolve(int n, std::vector<double> M, double* b) {
    for (int c = 0; c < n; ++c) {
        int piv = c;
        for (int r = c + 1; r < n; ++r) if (std::abs(M[r * n + c]) > std::abs(M[piv * n + c])) piv = r;
        if (!(std::abs(M[piv * n + c]) > 1e-300)) return false;
        if (piv != c) { for (int k = 0; k < n; ++k) std::swap(M[c * n + k], M[piv * n + k]); std::swap(b[c], b[piv]); }
        for (int r = c + 1; r < n; ++r) {
            const double f = M[r * n + c] / M[c * n + c];
            if (f == 0.0) continue;
            for (int k = c; k < n; ++k) M[r * n + k] -= f * M[c * n + k];
            b[r] -= f * b[c];
        }
    }
    for (int r = n - 1; r >= 0; --r) {
        double s = b[r];
        for (int k = r + 1; k < n; ++k) s -= M[r * n + k] * b[k];
        b[r] = s / M[r * n + r];
    }
    return true;
}
static bool invert(int n, const std::vector<double>& M, std::vector<double>& out) {
    out.assign(static_cast<size_t>(n) * n, 0.0);
    std::vector<double> col(n);
    for (int j = 0; j < n; ++j) {
        std::fill(col.begin(), col.end(), 0.0); col[j] = 1.0;
        if (!luSolve(n, M, col.data())) return false;
        for (int i = 0; i < n; ++i) out[i * n + j] = col[i];
    }
    return true;
}
// Symmetric eigen (cyclic Jacobi): values descending, vectors in the columns of V.
static void eigSym(int n, std::vector<double> A, std::vector<double>& w, std::vector<double>& V) {
    V.assign(static_cast<size_t>(n) * n, 0.0);
    for (int i = 0; i < n; ++i) V[i * n + i] = 1.0;
    for (int sweep = 0; sweep < 100; ++sweep) {
        double off = 0.0;
        for (int i = 0; i < n; ++i) for (int j = i + 1; j < n; ++j) off += A[i * n + j] * A[i * n + j];
        if (off < 1e-30) break;
        for (int p = 0; p < n; ++p) for (int q = p + 1; q < n; ++q) {
            const double apq = A[p * n + q];
            if (std::abs(apq) < 1e-300) continue;
            const double th = 0.5 * (A[q * n + q] - A[p * n + p]) / apq;
            const double t = (th >= 0 ? 1.0 : -1.0) / (std::abs(th) + std::sqrt(th * th + 1.0));
            const double c = 1.0 / std::sqrt(t * t + 1.0), s = t * c;
            for (int k = 0; k < n; ++k) {
                const double akp = A[k * n + p], akq = A[k * n + q];
                A[k * n + p] = c * akp - s * akq; A[k * n + q] = s * akp + c * akq;
            }
            for (int k = 0; k < n; ++k) {
                const double apk = A[p * n + k], aqk = A[q * n + k];
                A[p * n + k] = c * apk - s * aqk; A[q * n + k] = s * apk + c * aqk;
            }
            for (int k = 0; k < n; ++k) {
                const double vkp = V[k * n + p], vkq = V[k * n + q];
                V[k * n + p] = c * vkp - s * vkq; V[k * n + q] = s * vkp + c * vkq;
            }
        }
    }
    std::vector<int> ord(n);
    for (int i = 0; i < n; ++i) ord[i] = i;
    std::sort(ord.begin(), ord.end(), [&](int a, int b) { return A[a * n + a] > A[b * n + b]; });
    std::vector<double> V2(V.size());
    w.assign(n, 0.0);
    for (int j = 0; j < n; ++j) {
        w[j] = A[ord[j] * n + ord[j]];
        for (int i = 0; i < n; ++i) V2[i * n + j] = V[i * n + ord[j]];
    }
    V = V2;
}

// ---- the block's equations over a port subset: F = v - p + Z i(v) ----
struct Sys {
    EngineStep* e = nullptr;
    int K = 0, m = 0;
    std::vector<int> devs, ports;        // devices, rows read by their laws
    std::vector<int> triO, triP, triG;   // triode portBase, local plate and grid rows
    std::vector<double> Z;               // m x m
    mutable std::vector<double> vf, iF, JF;
    mutable std::vector<unsigned char> pinF;
    mutable long long evals = 0;
    int local(int r) const { for (int a = 0; a < m; ++a) if (ports[a] == r) return a; return -1; }
};
}  // namespace wdf

namespace wdf {
struct PTableTap {
    static void hook(EngineStep& e, int maxIter, double tol);
    static const RootDevice& dev(EngineStep& e, int d) { return e.rootDevices_[d]; }
    // Today's damped Newton pass continued from an iterate (no restart): iterations, law evaluations, converged, root.
    struct Cont { long long iters = 0, evals = 0; bool conv = false; double dRoot = 0; };
    struct Saved { std::vector<double> vv, ii, vp, vp2, voc, J, F; std::vector<unsigned char> pins; };
    static Saved save(EngineStep& e) { return {e.vv_, e.ii_, e.vvPrev_, e.vvPrev2_, e.vOc_, e.J_, e.F_, e.triodeDomainPin_}; }
    static void restore(EngineStep& e, const Saved& x) {
        e.vv_ = x.vv; e.ii_ = x.ii; e.vvPrev_ = x.vp; e.vvPrev2_ = x.vp2; e.vOc_ = x.voc; e.J_ = x.J; e.F_ = x.F; e.triodeDomainPin_ = x.pins;
    }
    static Cont cont(EngineStep& e, const Sys& s, int maxIter, double tol, const double* voc, const double* vTrue, const double* vPrev,
                     const double* vPrev2, const unsigned char* pinsPrev, const double* v, const double* iP) {
        const int K = e.K_;
        std::vector<double> iK(K, 0.0);
        for (int a = 0; a < s.m; ++a) iK[s.ports[a]] = iP[a];
        for (int r = 0; r < K; ++r) {
            e.vOc_[r] = voc[r];
            const int a = s.local(r);
            if (a >= 0) { e.vv_[r] = v[a]; continue; }
            double t = voc[r];
            for (int j = 0; j < K; ++j) t -= e.Z_[size_t(r) * K + j] * iK[j];
            e.vv_[r] = t;
        }
        std::copy(vPrev, vPrev + K, e.vvPrev_.begin()); std::copy(vPrev2, vPrev2 + K, e.vvPrev2_.begin());
        std::copy(pinsPrev, pinsPrev + K, e.triodeDomainPin_.begin());
        e.newtonIters_ = 0; e.deviceEvals_ = 0;
        auto ctx = e.makeNewtonContext();
        RootNewton::solveRootsNewtonPass(ctx, maxIter, tol, false, true);
        Cont c; c.iters = e.newtonIters_; c.evals = e.deviceEvals_; c.conv = e.lastConverged_;
        for (int r = 0; r < K; ++r) c.dRoot = std::max(c.dRoot, std::abs(e.vv_[r] - vTrue[r]));
        return c;
    }
    // Today's start-of-sample triode pins (solveRootsNewton): from this sample's drive and the previous sample's currents.
    static void pinStart(EngineStep& e, const double* voc, const double* iiPrev, const unsigned char* pinsPrev, unsigned char* out) {
        const int K = e.K_;
        std::copy(voc, voc + K, e.vOc_.begin()); std::copy(iiPrev, iiPrev + K, e.ii_.begin()); std::copy(pinsPrev, pinsPrev + K, e.triodeDomainPin_.begin());
        auto ctx = e.makeNewtonContext();
        RootNewton::pinDomains(ctx, e.staticBlockView());
        std::copy(e.triodeDomainPin_.begin(), e.triodeDomainPin_.end(), out);
    }
    // After a converged pass, as today: re-pin from the solved currents and solve again while a triode changed domain.
    static Cont resolve(EngineStep& e, int maxIter, double tol) {
        e.newtonIters_ = 0; e.deviceEvals_ = 0;
        auto ctx = e.makeNewtonContext();
        RootNewton::resolveTriodeDomains(ctx, maxIter, tol, e.staticBlockView());
        Cont c; c.iters = e.newtonIters_; c.evals = e.deviceEvals_; c.conv = e.lastConverged_;
        return c;
    }
    static double modeTol(EngineStep& e) { return e.modeTol_; }
    static void ports(EngineStep& e, const Sys& s, double* v) { for (int a = 0; a < s.m; ++a) v[a] = e.vv_[s.ports[a]]; }
    // Timing: the engine as after sample n-1; today's solve; today's pass from a start capped at `cap` (false: not converged).
    static void setState(EngineStep& e, int K, const double* voc, const double* vp, const double* vp2, const double* ip, const unsigned char* pins) {
        std::copy(voc, voc + K, e.vOc_.begin()); std::copy(vp, vp + K, e.vvPrev_.begin()); std::copy(vp2, vp2 + K, e.vvPrev2_.begin());
        std::copy(vp, vp + K, e.vv_.begin()); std::copy(ip, ip + K, e.ii_.begin()); std::copy(pins, pins + K, e.triodeDomainPin_.begin());
        e.newtonIters_ = 0; e.deviceEvals_ = 0;
    }
    static long long iters(EngineStep& e) { return e.newtonIters_; }
    static void today(EngineStep& e, int maxIter, double tol) { e.solveRootsNewton(maxIter, tol); }
    static bool capped(EngineStep& e, const Sys& s, const double* start, int cap, int maxIter, double tol) {
        for (int a = 0; a < s.m; ++a) e.vv_[s.ports[a]] = start[a];
        auto ctx = e.makeNewtonContext();
        const auto view = e.staticBlockView();
        RootNewton::pinDomains(ctx, view);
        RootNewton::solveRootsNewtonPass(ctx, cap, tol, false, true);
        if (!e.lastConverged_) return false;
        RootNewton::resolveTriodeDomains(ctx, maxIter, tol, view);
        return true;
    }
    static long long revision(EngineStep& e) { return e.liveControlRevision(); }
    // Today's joint Newton on the recorded states (previous solutions as seeds), engine buffers restored after.
    static double replica(EngineStep& e, int maxIter, double tol, long long T, const std::vector<double>& voc,
                          const std::vector<double>& vv, const std::vector<double>& ii, const std::vector<unsigned char>& pk,
                          double& its, double& evs, double& dmax, std::vector<int>* perIt = nullptr, std::vector<int>* perEv = nullptr) {
        const auto vv0 = e.vv_, ii0 = e.ii_, vp = e.vvPrev_, vp2 = e.vvPrev2_, voc0 = e.vOc_, Jj = e.J_, Ff = e.F_;
        const auto pins = e.triodeDomainPin_;
        const int K = e.K_;
        double tsum = 0;
        for (long long n = 2; n < T; ++n) {
            std::copy(&voc[n * K], &voc[n * K] + K, e.vOc_.begin());
            std::copy(&vv[(n - 1) * K], &vv[(n - 1) * K] + K, e.vvPrev_.begin());
            std::copy(&vv[(n - 2) * K], &vv[(n - 2) * K] + K, e.vvPrev2_.begin());
            std::copy(&vv[(n - 1) * K], &vv[(n - 1) * K] + K, e.vv_.begin());
            std::copy(&ii[(n - 1) * K], &ii[(n - 1) * K] + K, e.ii_.begin());
            std::copy(&pk[(n - 1) * K], &pk[(n - 1) * K] + K, e.triodeDomainPin_.begin());
            e.newtonIters_ = 0; e.deviceEvals_ = 0;
            const auto t0 = clk::now();
            e.solveRootsNewton(maxIter, tol);
            tsum += secs(t0);
            its += double(e.newtonIters_); evs += double(e.deviceEvals_);
            if (perIt) { perIt->push_back(int(e.newtonIters_)); perEv->push_back(int(e.deviceEvals_)); }
            for (int r = 0; r < K; ++r) dmax = std::max(dmax, std::abs(e.vv_[r] - vv[n * K + r]));
        }
        e.vv_ = vv0; e.ii_ = ii0; e.vvPrev_ = vp; e.vvPrev2_ = vp2; e.vOc_ = voc0; e.J_ = Jj; e.F_ = Ff; e.triodeDomainPin_ = pins;
        return tsum;
    }
    static void setupSys(EngineStep& e, Sys& s, const std::vector<int>& devs) {
        s.e = &e; s.K = e.K_; s.devs = devs; s.ports.clear(); s.triO.clear();
        for (int d : devs) {
            const RootDevice& dev = e.rootDevices_[d];
            if (dev.kind == DeviceKind::Triode) { s.ports.push_back(dev.portBase); s.ports.push_back(dev.portBase + 2); }
            else for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r) s.ports.push_back(r);
        }
        s.m = static_cast<int>(s.ports.size());
        for (int d : devs) {
            const RootDevice& dev = e.rootDevices_[d];
            if (dev.kind != DeviceKind::Triode) continue;
            s.triO.push_back(dev.portBase); s.triP.push_back(s.local(dev.portBase)); s.triG.push_back(s.local(dev.portBase + 2));
        }
        s.Z.assign(static_cast<size_t>(s.m) * s.m, 0.0);
        for (int a = 0; a < s.m; ++a) for (int b = 0; b < s.m; ++b) s.Z[a * s.m + b] = e.Z_[static_cast<size_t>(s.ports[a]) * s.K + s.ports[b]];
        s.vf.assign(s.K, 0.0); s.iF.assign(s.K, 0.0); s.JF.assign(static_cast<size_t>(s.K) * s.K, 0.0);
        s.pinF = e.triodeDomainPin_;
    }
    // Laws at v (m) with triode pins (one per triode): i (m), J (m x m, block-diagonal per device) if asked.
    static void laws(const Sys& s, const double* v, const unsigned char* pins, double* i, double* J) {
        EngineStep& e = *s.e;
        for (int a = 0; a < s.m; ++a) s.vf[s.ports[a]] = v[a];
        for (size_t t = 0; t < s.triO.size(); ++t) s.pinF[s.triO[t]] = pins ? pins[t] : 0;
        for (int d : s.devs)
            RootResidual::currentsForDevice(e.rootDevices_[d], e.comp_, e.ctrlResValues_.data(), e.pentodes_.data(),
                e.solveBjts().data(), e.opAmps_.data(), e.opAmpVp_.data(), e.opAmpAlpha_.data(), e.opAmpMaxDv_.data(),
                e.staticMode_, s.pinF.data(), e.Z_.data(), s.K, s.vf.data(), s.iF.data(), J ? s.JF.data() : nullptr, s.evals);
        for (int a = 0; a < s.m; ++a) i[a] = s.iF[s.ports[a]];
        if (!J) return;
        for (int a = 0; a < s.m; ++a)
            for (int b = 0; b < s.m; ++b) {
                const int ra = s.ports[a], rb = s.ports[b];
                bool same = false;
                for (int d : s.devs) {
                    const RootDevice& dev = e.rootDevices_[d];
                    same |= ra >= dev.portBase && ra < dev.portBase + dev.numPorts && rb >= dev.portBase && rb < dev.portBase + dev.numPorts;
                }
                J[a * s.m + b] = same ? s.JF[static_cast<size_t>(ra) * s.K + rb] : 0.0;
            }
    }
    static double resid(const Sys& s, const double* p, const double* v, const unsigned char* pins, double* F,
                        double* i, double* J) {
        laws(s, v, pins, i, J);
        double mx = 0.0;
        for (int a = 0; a < s.m; ++a) {
            double f = v[a] - p[a];
            for (int b = 0; b < s.m; ++b) f += s.Z[a * s.m + b] * i[b];
            F[a] = f;
            mx = std::max(mx, std::abs(f));
            if (!std::isfinite(f)) mx = HUGE_VAL;
        }
        return mx;
    }
    static void jacM(const Sys& s, const double* J, std::vector<double>& M) {
        const int m = s.m;
        M.assign(static_cast<size_t>(m) * m, 0.0);
        for (int a = 0; a < m; ++a) {
            M[a * m + a] = 1.0;
            for (int b = 0; b < m; ++b) { double z = 0; for (int c = 0; c < m; ++c) z += s.Z[a * m + c] * J[c * m + b]; M[a * m + b] += z; }
        }
    }
    // One plain Newton step in place; returns the residual after it (laws evaluated at the new point, with J).
    static double newtonStep(const Sys& s, const double* p, double* v, const unsigned char* pins, double* F, double* i, double* J) {
        std::vector<double> M;
        jacM(s, J, M);
        std::vector<double> dv(F, F + s.m);
        if (!luSolve(s.m, M, dv.data())) return HUGE_VAL;
        for (int a = 0; a < s.m; ++a) v[a] -= dv[a];
        return resid(s, p, v, pins, F, i, J);
    }
    static void repin(const Sys& s, const double* v, const double* i, unsigned char* pins) {
        EngineStep& e = *s.e;
        for (size_t t = 0; t < s.triO.size(); ++t) {
            const int o = s.triO[t], a = s.triP[t], g = s.triG[t], K = s.K;
            const double* Z = e.Z_.data();
            const double vo = v[a] + Z[o * K + o] * i[a] + Z[o * K + o + 2] * i[g];
            const double vg = v[g] + Z[(o + 2) * K + o] * i[a] + Z[(o + 2) * K + o + 2] * i[g];
            double ip = 0, ig = 0;
            for (int d : s.devs)
                if (e.rootDevices_[d].portBase == o)
                    pins[t] = RootClosedForms::solveTriode(e.comp_.of<TriodeDevice>()[e.rootDevices_[d].compIndex].model, vo, vg,
                                                           Z, o, K, ip, ig);
        }
    }
    // Damped Newton to `tol` with self-consistent triode pins.
    static bool solve(const Sys& s, const double* p, double* v, unsigned char* pins, double tol, int maxIt = 80) {
        const int m = s.m;
        std::vector<double> F(m), i(m), J(static_cast<size_t>(m) * m), M, vt(m), Ft(m), it(m), Jt(J.size()), dv(m);
        double nf = HUGE_VAL;
        for (int rep = 0; rep < 4; ++rep) {
            nf = resid(s, p, v, pins, F.data(), i.data(), J.data());
            for (int k = 0; k < maxIt && nf >= tol; ++k) {
                jacM(s, J.data(), M);
                std::copy(F.begin(), F.end(), dv.begin());
                if (!luSolve(m, M, dv.data())) return false;
                double mx = 0; for (double d : dv) mx = std::max(mx, std::abs(d));
                double t = mx > 25.0 ? 25.0 / mx : 1.0, nt = HUGE_VAL;
                for (int h = 0; h < 12; ++h, t *= 0.5) {
                    for (int a = 0; a < m; ++a) vt[a] = v[a] - t * dv[a];
                    nt = resid(s, p, vt.data(), pins, Ft.data(), it.data(), Jt.data());
                    if (nt < nf) break;
                }
                if (!(nt < HUGE_VAL)) return false;
                v = std::copy(vt.begin(), vt.end(), v) - m;
                F.swap(Ft); i.swap(it); J.swap(Jt); nf = nt;
            }
            if (!(nf < tol)) return false;
            std::vector<unsigned char> np(pins, pins + s.triO.size());
            repin(s, v, i.data(), np.data());
            if (std::equal(np.begin(), np.end(), pins)) return true;
            std::copy(np.begin(), np.end(), pins);
        }
        return false;
    }
    static bool sens(const Sys& s, const double* J, std::vector<double>& S) {
        std::vector<double> M;
        jacM(s, J, M);
        return invert(s.m, M, S);
    }
};
}  // namespace wdf

namespace {
using namespace wdf;


struct Rec {  // per recorded sample
    std::vector<double> p, v, vocK, vvK, iiK;
    std::vector<unsigned char> pins, pinsK, iters;
};
struct G {
    bool done = false, block = false;
    EngineStep* eng = nullptr;
    std::string out;
    long long rev0 = -1, calls = 0, other = 0, skip = 96000, N = 560000, recorded = 0, nonconv = 0;
    Sys sys;
    Rec r;
    std::vector<double> stepGap;
    clk::time_point lastExit;
} g;

FILE* sumf = nullptr;
void say(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void say(const char* fmt, ...) {
    va_list ap; va_start(ap, fmt); std::vfprintf(sumf ? sumf : stderr, fmt, ap); va_end(ap);
    if (sumf) { va_start(ap, fmt); std::vfprintf(stderr, fmt, ap); va_end(ap); }
}
using PT = wdf::PTableTap;

struct Masks { std::vector<unsigned char> hard, kink, held; long long nh = 0, nk = 0, nhe = 0; };
Masks mk;
void stats(const char* arm, int k, std::vector<float> res) {
    const size_t n = res.size();
    long long okAll = 0, okH = 0, okK = 0, okHe = 0; double mH = 0, mK = 0, mHe = 0;
    std::vector<float> he;
    for (size_t i = 0; i < n; ++i) {
        const bool ok = res[i] <= kTol;
        okAll += ok;
        if (mk.hard[i]) { okH += ok; mH = std::max(mH, double(res[i])); }
        if (mk.kink[i]) { okK += ok; mK = std::max(mK, double(res[i])); }
        if (mk.held[i]) { okHe += ok; mHe = std::max(mHe, double(res[i])); he.push_back(res[i]); }
    }
    const auto q = [](std::vector<float>& r, double f) { size_t at = std::min(r.size() - 1, size_t(f * r.size())); std::nth_element(r.begin(), r.begin() + at, r.end()); return double(r[at]); };
    const double p50 = q(he, 0.5), p99 = q(he, 0.99), p9999 = q(he, 0.9999);
    say("%-26s k=%d held-out ok %.4f%% fail %lld | p50 %.3g p99 %.3g p99.99 %.3g max %.3g V | all ok %.4f%% | hard(%lld) ok %.3f%% max %.3g | kink(%lld) ok %.3f%% max %.3g\n",
        arm, k, mk.nhe ? 100.0 * okHe / mk.nhe : 0.0, mk.nhe - okHe, p50, p99, p9999, mHe, 100.0 * okAll / n,
        mk.nh, mk.nh ? 100.0 * okH / mk.nh : 0.0, mH, mk.nk, mk.nk ? 100.0 * okK / mk.nk : 0.0, mK);
}
// `start` gives the estimate; then 1..kMax plain Newton steps with the sample's pins. With the engine given, each k also
// continues with today's damped Newton pass from the gated iterate and counts its work.
EngineStep* contEngine = nullptr; int contMaxIter = 60; double contTol = 0;
int armK = 3;
std::vector<int> todayIt, todayEv, armExtra, armExtraIt;  // today's solver per sample; extra device evals / factorisations an arm's start spent
int armStartLU = 0;
std::vector<unsigned char>* firedAt8 = nullptr;  // set: per sample, the arm needed the safety at 8 iterations
struct FreeGate { std::string name; size_t model; std::vector<unsigned char> hard; };                             // factorisations the start itself needs (the linearised step: one)
// Per 128-sample block totals of a per-sample cost.
// LWDF_PTABLE_COSTS=<prefix>: per-sample int16 columns of an arm, to combine schemes offline.
void costDump(std::string name, std::initializer_list<const std::vector<int>*> cols) {
    const char* cp = std::getenv("LWDF_PTABLE_COSTS"); if (!cp) return;
    for (char& c : name) if (!std::isalnum(static_cast<unsigned char>(c)) && c != '-' && c != '.') c = '_';
    FILE* f = std::fopen((std::string(cp) + "." + name + ".i16").c_str(), "wb"); if (!f) return;
    for (size_t n = 0; n < (*cols.begin())->size(); ++n) for (auto* c : cols) { const short x = short(std::min((*c)[n], 32767)); std::fwrite(&x, 2, 1, f); }
    std::fclose(f);
}
void blockStats(const char* what, const std::vector<int>& x) {
    std::vector<long long> b;
    for (size_t at = 0; at + 128 <= x.size(); at += 128) { long long t = 0; for (int j = 0; j < 128; ++j) t += x[at + j]; b.push_back(t); }
    double mean = 0; for (auto t : b) mean += double(t) / b.size();
    std::sort(b.begin(), b.end());
    const auto q = [&](double f) { return b[std::min(b.size() - 1, size_t(f * b.size()))]; };
    say("  per block %-40s mean %.1f p99 %lld p99.9 %lld p99.99 %lld max %lld\n", what, mean, q(0.99), q(0.999), q(0.9999), b.back());
}
void runArm(const char* name, const std::function<bool(long long, double*)>& start, int kMax = -1,
            std::vector<std::vector<float>>* keep = nullptr) {
    const Sys& s = g.sys; const int m = s.m; const long long N = g.recorded; const size_t nt = s.triO.size();
    const int K = s.K, devs = int(s.devs.size());
    if (kMax < 0) kMax = armK;
    std::vector<std::vector<float>> res(kMax + 1, std::vector<float>(N));
    std::vector<std::vector<int>> its(kMax + 1, std::vector<int>(N)), evs(kMax + 1, std::vector<int>(N));
    std::vector<long long> ran(kMax + 1, 0), nonconv(kMax + 1, 0), wrong(kMax + 1, 0);
    std::vector<double> v(m), F(m), i(m), J(static_cast<size_t>(m) * m);
    const bool doCont = contEngine && !g.r.vocK.empty();
    const std::vector<int> safeK = {8, 12};
    std::vector<std::vector<int>> safeIt(safeK.size(), std::vector<int>(N, 0)), safeEv(safeK.size(), std::vector<int>(N, 0));
    std::vector<long long> fired(safeK.size(), 0);
    std::vector<int> fire8(N, 0);
    PT::Saved saved; if (doCont) saved = PT::save(*contEngine);
    for (long long n = 0; n < N; ++n) {
        const double* p = &g.r.p[n * m];
        const unsigned char* pins = &g.r.pins[n * nt];
        double r0 = HUGE_VAL;
        if (start(n, v.data())) r0 = PT::resid(s, p, v.data(), pins, F.data(), i.data(), J.data());
        if (!(r0 < HUGE_VAL)) std::copy(&g.r.v[(n ? n - 1 : 0) * m], &g.r.v[(n ? n - 1 : 0) * m] + m, v.begin());
        std::vector<double> v0(v);
        for (int k = 0; k <= kMax; ++k) {
            if (k && r0 < HUGE_VAL) r0 = PT::newtonStep(s, p, v.data(), pins, F.data(), i.data(), J.data());
            res[k][n] = float(std::min(r0, 1e30));
            its[k][n] = k; evs[k][n] = (k + 1) * devs;
            if (!doCont || n < 2 || r0 <= kTol) continue;
            ++ran[k];
            const long long pn = n - 1;
            std::vector<double> vs(v), is(i);
            if (!(r0 < HUGE_VAL)) { std::copy(&g.r.v[pn * m], &g.r.v[pn * m] + m, vs.begin()); PT::laws(s, vs.data(), pins, is.data(), nullptr); }
            const auto c = PT::cont(*contEngine, s, contMaxIter, contTol, &g.r.vocK[n * K], &g.r.vvK[n * K], &g.r.vvK[pn * K],
                                    &g.r.vvK[(n - 2) * K], &g.r.pinsK[pn * K], vs.data(), is.data());
            its[k][n] += int(c.iters); evs[k][n] += int(c.evals) - devs;
            nonconv[k] += !c.conv; wrong[k] += c.dRoot > 1e-3;
        }
        // Safety: the scheme for at most Ks iterations, else today's solver from today's start for this sample.
        if (doCont && !todayIt.empty() && n >= 2)
            for (size_t q = 0; q < safeK.size(); ++q) {
                int it = armStartLU + (armExtraIt.empty() ? 0 : armExtraIt[n]), ev = devs + (armExtra.empty() ? 0 : armExtra[n]);
                if (res[0][n] > kTol) {
                    const long long pn = n - 1;
                    std::copy(v0.begin(), v0.end(), v.begin());
                    PT::laws(s, v.data(), pins, i.data(), nullptr);
                    const auto c = PT::cont(*contEngine, s, safeK[q], contTol, &g.r.vocK[n * K], &g.r.vvK[n * K], &g.r.vvK[pn * K],
                                            &g.r.vvK[(n - 2) * K], &g.r.pinsK[pn * K], v.data(), i.data());
                    it += int(c.iters); ev += int(c.evals) - devs;
                    if (!c.conv) { ++fired[q]; it += todayIt[n]; ev += todayEv[n]; if (firedAt8 && safeK[q] == 8) (*firedAt8)[n] = 1; fire8[n] |= q == 0; }
                }
                safeIt[q][n] = it; safeEv[q][n] = ev;
            }
    }
    if (doCont) PT::restore(*contEngine, saved);
    if (keep) *keep = res;
    if (doCont && !todayIt.empty()) costDump(name, {&safeIt[0], &safeEv[0], &fire8, &its[0], &evs[0], &safeIt[1], &safeEv[1]});
    if (doCont && !todayIt.empty())
        for (size_t q = 0; q < safeK.size(); ++q) {
            say("%s with safety at %d iterations: fell back to today's solver on %lld samples (%.4f%%), non-converged 0\n", name, safeK[q], fired[q], 100.0 * fired[q] / N);
            blockStats((std::string(name) + " iterations").c_str(), safeIt[q]);
            blockStats((std::string(name) + " device evals").c_str(), safeEv[q]);
        }
    for (int k = 0; k <= kMax; ++k) {
        stats(name, k, res[k]);
        if (!doCont) continue;
        auto a = its[k], b = evs[k];
        double mi = 0, me = 0; for (long long n = 0; n < N; ++n) { mi += a[n]; me += b[n]; }
        std::sort(a.begin(), a.end()); std::sort(b.begin(), b.end());
        say("%-26s k=%d +gate+continue: iterations mean %.3f p99 %d p99.99 %d max %d | device evals mean %.2f p99 %d max %d | continued %.3f%% (not converged %lld, other root %lld)\n",
            name, k, mi / N, a[size_t(0.99 * N)], a[size_t(0.9999 * N)], a.back(), me / N, b[size_t(0.99 * N)], b.back(), 100.0 * ran[k] / N, nonconv[k], wrong[k]);
    }
}

// ---- streaming estimator: norm, dense, causal dilated conv, GRU, denorm; float32 ----
struct Layer {
    std::string type; int nin = 0, nout = 0, k = 1, dil = 1, act = 0, res = 0, L = 1, pos = 0, tok = 0, dk = 0;
    std::vector<float> W, b, Wh, bh, hist, h, mu, sd;
};
struct Model {
    std::string name; int fp = 1, fdp = 0, fvp = 0, fdv = 0, flin = 0, fsp = 0, fres = 0, fit = 0, addprev = 0, hybrid = 0, mix = 0;  // addprev 6: raw mixing weights in lastS (mix 1 softmax, 2 affine summing to 1)  // fres: the residual F at the base iterate; fit: the earlier iterates and their F follow  // addprev: 1 v_prev, 2 extrapolation, 3 linearised, 4 currents s = sqrt(i): v = p - Z relu(s)^2, 5 two heads (headv: clipped correction to the linearised solve, headi: sqrt-currents)
    std::vector<double> lastS, lastVI, sdV, sdI;
    const double* vprev3 = nullptr;  // fdv 2: v_{n-2} - v_{n-3} follows v_{n-1} - v_{n-2}
    double lastD = 0;  // two heads: max over ports of |v_hat - (p - Z i_hat)| / spread of head V
    std::vector<Layer> layers;
    long long macs = 0, acts = 0, weights = 0;
    bool load(const char* path) {
        FILE* f = std::fopen(path, "r");
        if (!f) return false;
        name = path; if (auto sl = name.rfind('/'); sl != std::string::npos) name = name.substr(sl + 1);
        char w[32];
        const auto rd = [&](std::vector<float>& v, size_t n) { v.resize(n); for (auto& x : v) if (std::fscanf(f, "%f", &x) != 1) return false; return true; };
        while (std::fscanf(f, "%31s", w) == 1) {
            const std::string t = w;
            if (t == "ptmodel") { int ver; std::fscanf(f, "%d", &ver); }
            else if (t == "feats") { char line[128] = {}; std::fgets(line, sizeof line, f); std::sscanf(line, "%d %d %d %d %d %d %d %d", &fp, &fdp, &fvp, &fdv, &flin, &fsp, &fres, &fit); }
            else if (t == "hybrid") std::fscanf(f, "%d", &hybrid);
            else if (t == "addprev") std::fscanf(f, "%d", &addprev);
            else if (t == "mix") std::fscanf(f, "%d", &mix);
            else if (t == "end") break;
            else {
                Layer l; l.type = t;
                if (t == "norm" || t == "denorm") { std::fscanf(f, "%d", &l.nin); l.nout = l.nin; if (!rd(l.mu, l.nin) || !rd(l.sd, l.nin)) return false; macs += l.nin; }
                else if (t == "slog" || t == "mlog") { std::fscanf(f, "%d", &l.nin); l.nout = l.nin; if (!rd(l.sd, l.nin)) return false; }  // asinh(x / s), or log2(1 + |x / s|) signed (Mitchell)
                else if (t == "dense") { std::fscanf(f, "%d %d %d", &l.nin, &l.nout, &l.act); if (!rd(l.W, size_t(l.nin) * l.nout) || !rd(l.b, l.nout)) return false; }
                else if (t == "conv") {
                    std::fscanf(f, "%d %d %d %d %d %d", &l.nin, &l.nout, &l.k, &l.dil, &l.act, &l.res);
                    if (!rd(l.W, size_t(l.nout) * l.nin * l.k) || !rd(l.b, l.nout)) return false;
                    l.L = (l.k - 1) * l.dil + 1; l.hist.assign(size_t(l.L) * l.nin, 0.f);
                } else if (t == "attn") {  // one head over tok tokens of width D (token-major), residual: x_t + Wo softmax(q_t.k / sqrt(dk)) v + bo
                    int D; std::fscanf(f, "%d %d %d", &l.tok, &D, &l.dk); l.nin = l.nout = l.tok * D;
                    if (!rd(l.W, size_t(3) * l.dk * D) || !rd(l.Wh, size_t(D) * l.dk) || !rd(l.b, D)) return false;
                    macs += (long long)l.tok * (4 * l.dk * D + 2 * l.tok * l.dk); weights += 4LL * l.dk * D + D; acts += (long long)l.tok * l.tok;
                } else if (t == "gru") {
                    std::fscanf(f, "%d %d", &l.nin, &l.nout);
                    if (!rd(l.W, size_t(3) * l.nout * l.nin) || !rd(l.Wh, size_t(3) * l.nout * l.nout) || !rd(l.b, 3 * l.nout) || !rd(l.bh, 3 * l.nout)) return false;
                    l.h.assign(l.nout, 0.f);
                } else if (t == "headv" || t == "headi") {
                    std::fscanf(f, "%d %d", &l.nin, &l.nout);
                    if (!rd(l.W, size_t(l.nin) * l.nout) || !rd(l.b, l.nout)) return false;
                    if (t == "headv" ? !rd(l.sd, l.nout) || !rd(l.mu, l.nout) : !rd(l.mu, l.nout) || !rd(l.sd, l.nout)) return false;
                    (t == "headv" ? sdV : sdI).assign(l.sd.begin(), l.sd.end());
                } else return false;
                if (t == "dense" || t == "headv" || t == "headi") { macs += (long long)l.nin * l.nout; weights += (long long)l.nin * l.nout + l.nout; }
                if (t == "conv") { macs += (long long)l.nin * l.nout * l.k; weights += (long long)l.nin * l.nout * l.k + l.nout; }
                if (t == "gru") { macs += 3LL * l.nout * (l.nin + l.nout); weights += 3LL * l.nout * (l.nin + l.nout) + 6 * l.nout; acts += 3LL * l.nout; }
                if ((t == "dense" || t == "conv") && l.act) acts += l.act == 3 ? l.nout : l.nout;
                layers.push_back(std::move(l));
            }
        }
        std::fclose(f);
        return !layers.empty();
    }
    static float act(int a, float x) { return a == 1 ? std::tanh(x) : a == 2 ? (x > 0 ? x : 0.1f * x) : x; }
    void reset() { for (auto& l : layers) { std::fill(l.hist.begin(), l.hist.end(), 0.f); std::fill(l.h.begin(), l.h.end(), 0.f); l.pos = 0; } }
    // One sample: feats -> estimate of v (m). The output and its base stay in double.
    void step(const double* p, const double* pprev, const double* vprev, const double* vprev2, const double* vlin, int m, double* v,
              const double* sprev = nullptr, const double* Z = nullptr, const double* Fk = nullptr, const std::vector<double>* extra = nullptr) {
        float a[256], b[256]; int n = 0;
        if (fp) for (int i = 0; i < m; ++i) a[n++] = float(p[i]);
        if (fdp) for (int i = 0; i < m; ++i) a[n++] = float(p[i] - pprev[i]);
        if (fvp) for (int i = 0; i < m; ++i) a[n++] = float(vprev[i]);
        if (fdv) for (int i = 0; i < m; ++i) a[n++] = float(vprev[i] - vprev2[i]);
        if (fdv == 2) for (int i = 0; i < m; ++i) a[n++] = float(vprev2[i] - vprev3[i]);
        if (flin) for (int i = 0; i < m; ++i) a[n++] = float(vlin[i] - vprev[i]);
        if (fsp) for (int i = 0; i < m; ++i) a[n++] = float(sprev[i]);
        if (fres) for (int i = 0; i < m; ++i) a[n++] = float(Fk[i]);
        if (fit && extra) for (double x : *extra) a[n++] = float(x);
        const Layer* last = nullptr;
        float* x = a; float* y = b;
        double hv[64], hi[64];
        for (auto& l : layers) {
            if (l.type == "headv" || l.type == "headi") {
                for (int o = 0; o < l.nout; ++o) {
                    float s = l.b[o]; const float* w = &l.W[size_t(o) * l.nin]; for (int i = 0; i < l.nin; ++i) s += w[i] * x[i];
                    if (l.type == "headv") hv[o] = std::clamp(double(s) * l.sd[o], -double(l.mu[o]), double(l.mu[o]));
                    else hi[o] = std::max(0.0, double(s) * l.sd[o] + l.mu[o]);
                }
                continue;
            }
            if (l.type == "norm") for (int i = 0; i < l.nin; ++i) y[i] = (x[i] - l.mu[i]) / l.sd[i];
            else if (l.type == "slog") for (int i = 0; i < l.nin; ++i) y[i] = std::asinh(x[i] / l.sd[i]);
            else if (l.type == "mlog") for (int i = 0; i < l.nin; ++i) { const float u = x[i] / l.sd[i]; y[i] = std::copysign(float(std::bit_cast<int32_t>(1.f + std::abs(u)) - 0x3f800000) * 0x1p-23f, u); }
            else if (l.type == "denorm") { last = &l; continue; }
            else if (l.type == "dense")
                for (int o = 0; o < l.nout; ++o) { float s = l.b[o]; const float* w = &l.W[size_t(o) * l.nin]; for (int i = 0; i < l.nin; ++i) s += w[i] * x[i]; y[o] = act(l.act, s); }
            else if (l.type == "conv") {
                std::copy(x, x + l.nin, &l.hist[size_t(l.pos) * l.nin]);
                for (int o = 0; o < l.nout; ++o) {
                    float s = l.b[o];
                    for (int j = 0; j < l.k; ++j) {
                        const float* hx = &l.hist[size_t((l.pos - j * l.dil + l.L * 8) % l.L) * l.nin];
                        const float* w = &l.W[(size_t(o) * l.nin) * l.k];
                        for (int i = 0; i < l.nin; ++i) s += w[i * l.k + j] * hx[i];
                    }
                    y[o] = act(l.act, s) + (l.res ? x[o] : 0.f);
                }
                l.pos = (l.pos + 1) % l.L;
            } else if (l.type == "attn") {
                const int T = l.tok, D = l.nin / T, K = l.dk;
                float qkv[3 * 256], h[16];
                for (int t = 0; t < T; ++t) for (int r = 0; r < 3 * K; ++r) { float s = 0; for (int i = 0; i < D; ++i) s += l.W[size_t(r) * D + i] * x[t * D + i]; qkv[r * T + t] = s; }
                for (int t = 0; t < T; ++t) {
                    float e[32], mx = -1e30f, sum = 0;
                    for (int u = 0; u < T; ++u) { float s = 0; for (int j = 0; j < K; ++j) s += qkv[j * T + t] * qkv[(K + j) * T + u]; e[u] = s / std::sqrt(float(K)); mx = std::max(mx, e[u]); }
                    for (int u = 0; u < T; ++u) { e[u] = std::exp(e[u] - mx); sum += e[u]; }
                    for (int j = 0; j < K; ++j) { float s = 0; for (int u = 0; u < T; ++u) s += e[u] * qkv[(2 * K + j) * T + u]; h[j] = s / sum; }
                    for (int o = 0; o < D; ++o) { float s = l.b[o]; for (int j = 0; j < K; ++j) s += l.Wh[size_t(o) * K + j] * h[j]; y[t * D + o] = x[t * D + o] + s; }
                }
            } else if (l.type == "gru") {
                const int H = l.nout;
                float gi[3 * 64], gh[3 * 64];
                for (int r = 0; r < 3 * H; ++r) {
                    float s = l.b[r]; for (int i = 0; i < l.nin; ++i) s += l.W[size_t(r) * l.nin + i] * x[i]; gi[r] = s;
                    float t = l.bh[r]; for (int i = 0; i < H; ++i) t += l.Wh[size_t(r) * H + i] * l.h[i]; gh[r] = t;
                }
                for (int i = 0; i < H; ++i) {
                    const float rg = 1.f / (1.f + std::exp(-(gi[i] + gh[i]))), zg = 1.f / (1.f + std::exp(-(gi[H + i] + gh[H + i])));
                    const float nn = std::tanh(gi[2 * H + i] + rg * gh[2 * H + i]);
                    l.h[i] = (1 - zg) * nn + zg * l.h[i]; y[i] = l.h[i];
                }
            }
            std::swap(x, y);
        }
        if (addprev == 5) {
            lastS.assign(hi, hi + m); lastVI.assign(m, 0.0); lastD = 0;
            for (int r = 0; r < m; ++r) {
                double t = p[r]; for (int c = 0; c < m; ++c) t -= Z[r * m + c] * hi[c] * hi[c];
                lastVI[r] = t; v[r] = vlin[r] + hv[r];
                lastD = std::max(lastD, std::abs(v[r] - t) / sdV[r]);
            }
            return;
        }
        if (addprev == 6) { lastS.assign(x, x + layers.back().nout); return; }
        if (addprev == 4) {
            lastS.assign(m, 0.0);
            for (int i = 0; i < m; ++i) lastS[i] = std::max(0.0, last ? double(x[i]) * last->sd[i] + last->mu[i] : double(x[i]));
            for (int r = 0; r < m; ++r) { double t = p[r]; for (int c = 0; c < m; ++c) t -= Z[r * m + c] * lastS[c] * lastS[c]; v[r] = t; }
            return;
        }
        for (int i = 0; i < m; ++i) {
            const double base = addprev == 1 ? vprev[i] : addprev == 2 ? 2 * vprev[i] - vprev2[i] : addprev == 3 ? vlin[i] : 0.0;
            v[i] = base + (last ? double(x[i]) * last->sd[i] + last->mu[i] : double(x[i]));
        }
    }
};

// Weighted PCA spectrum: raw std of p along its principal directions and the sensitivity-weighted one.
void spectrum(const Sys& s, long long N) {
    const int m = s.m; const size_t nt = s.triO.size();
    std::vector<double> pbar(m, 0.0), C(size_t(m) * m, 0.0), Gm(size_t(m) * m, 0.0), i(m), J(size_t(m) * m), S, w, V;
    for (long long n = 0; n < N; ++n) for (int a = 0; a < m; ++a) pbar[a] += g.r.p[n * m + a] / N;
    long long cs = 0;
    for (long long n = 0; n < N; ++n) {
        for (int a = 0; a < m; ++a) for (int b = 0; b < m; ++b) C[a * m + b] += (g.r.p[n * m + a] - pbar[a]) * (g.r.p[n * m + b] - pbar[b]) / N;
        if (n % 8) continue;
        PT::laws(s, &g.r.v[n * m], &g.r.pins[n * nt], i.data(), J.data());
        if (!PT::sens(s, J.data(), S)) continue;
        ++cs;
        for (int a = 0; a < m; ++a) for (int b = 0; b < m; ++b) { double z = 0; for (int c = 0; c < m; ++c) z += S[c * m + a] * S[c * m + b]; Gm[a * m + b] += z; }
    }
    for (double& x : Gm) x /= std::max<long long>(cs, 1);
    eigSym(m, C, w, V);
    say("raw p std along principal directions (V):"); for (double x : w) say(" %.4g", std::sqrt(std::max(x, 0.0))); say("\n");
    // weighted: eig of L^T C L, G = L L^T
    std::vector<double> L(size_t(m) * m, 0.0);
    for (int a = 0; a < m; ++a) for (int b = 0; b <= a; ++b) {
        double sum = Gm[a * m + b]; for (int k = 0; k < b; ++k) sum -= L[a * m + k] * L[b * m + k];
        L[a * m + b] = a == b ? std::sqrt(std::max(sum, 1e-300)) : sum / L[b * m + b];
    }
    std::vector<double> Ct(size_t(m) * m, 0.0);
    for (int a = 0; a < m; ++a) for (int b = 0; b < m; ++b) { double z = 0; for (int c = 0; c < m; ++c) for (int d = 0; d < m; ++d) z += L[c * m + a] * C[c * m + d] * L[d * m + b]; Ct[a * m + b] = z; }
    eigSym(m, Ct, w, V);
    say("solution-move std along sensitivity-weighted directions (V):"); for (double x : w) say(" %.4g", std::sqrt(std::max(x, 0.0))); say("\n");
}

void dump(const Sys& s, EngineStep& e, const char* path, const std::vector<double>& Jall, const std::vector<unsigned char>& flags) {
    FILE* f = std::fopen(path, "wb");
    if (!f) return;
    const int m = s.m, nd = int(s.devs.size()); const long long N = g.recorded;
    std::vector<int> devStart, devSize;
    int jn = 0;
    for (int d : s.devs) {
        const RootDevice& dev = PT::dev(e, d);
        devStart.push_back(s.local(dev.portBase));
        devSize.push_back(dev.kind == DeviceKind::Triode ? 2 : dev.numPorts);
        jn += devSize.back() * devSize.back();
    }
    const int hdr[5] = {0x50544231, m, nd, jn, int(N)};
    std::fwrite(hdr, 4, 5, f);
    std::fwrite(devStart.data(), 4, nd, f); std::fwrite(devSize.data(), 4, nd, f);
    std::fwrite(s.Z.data(), 8, size_t(m) * m, f);
    std::vector<float> rec(2 * m + jn);
    for (long long n = 0; n < N; ++n) {
        for (int a = 0; a < m; ++a) { rec[a] = float(g.r.p[n * m + a]); rec[m + a] = float(g.r.v[n * m + a]); }
        std::copy(&Jall[n * jn], &Jall[n * jn] + jn, &rec[2 * m]);
        std::fwrite(rec.data(), 4, rec.size(), f);
    }
    std::fwrite(flags.data(), 1, N, f); std::fwrite(g.r.iters.data(), 1, N, f);
    // p and v in double for the first sample, so float offsets can be checked
    std::fwrite(g.r.p.data(), 8, m, f); std::fwrite(g.r.v.data(), 8, m, f);
    std::fclose(f);
}

// Real time per sample and per 128-sample block of each scheme, in the engine's own Newton code: today's solve; the
// linearised start (one factorisation from the previous answer and its Jacobian) + today's pass capped at K iterations,
// else today's solve from scratch; and that start with a net (residual gate, or the two heads' agreement). The previous
// Jacobian and the engine's buffers are set outside the clock. Each block runs three times per scheme in rotated order;
// the minimum per sample and per block is kept, the per-round means show the spread.
void timeSchemes(EngineStep& e, int maxIter, double tol, std::vector<Model>& models,
                 const std::vector<std::vector<double>>& dVs, const std::vector<double>& sprev,
                 const std::vector<float>& linRes0, double gateT, const std::vector<FreeGate>& gates) {
    const Sys& s = g.sys; const int m = s.m, K = s.K, nt = int(s.triO.size()); const long long N = g.recorded;
    const auto& voc = g.r.vocK; const auto& vv = g.r.vvK; const auto& ii = g.r.iiK; const auto& pk = g.r.pinsK;
    PT::Saved saved = PT::save(e);
    std::vector<double> Jp(size_t(m) * m), iT(m), F(m), v(m), cand(m);
    const auto setup = [&](long long n) { PT::setState(e, K, &voc[n * K], &vv[(n - 1) * K], &vv[(n - 2) * K], &ii[(n - 1) * K], &pk[(n - 1) * K]); };
    const auto linStep = [&](long long n, double* out) {  // v_prev + (I + Z J_prev)^-1 (p - p_prev), no allocation
        double M[16 * 16], d[16];
        for (int a = 0; a < m; ++a) {
            for (int b = 0; b < m; ++b) { double z = a == b; for (int c = 0; c < m; ++c) z += s.Z[a * m + c] * Jp[c * m + b]; M[a * m + b] = z; }
            d[a] = g.r.p[n * m + a] - g.r.p[(n - 1) * m + a];
        }
        for (int c = 0; c < m; ++c) {
            int pv = c; for (int r = c + 1; r < m; ++r) if (std::abs(M[r * m + c]) > std::abs(M[pv * m + c])) pv = r;
            if (pv != c) { for (int k = 0; k < m; ++k) std::swap(M[c * m + k], M[pv * m + k]); std::swap(d[c], d[pv]); }
            for (int r = c + 1; r < m; ++r) { const double f = M[r * m + c] / M[c * m + c]; for (int k = c; k < m; ++k) M[r * m + k] -= f * M[c * m + k]; d[r] -= f * d[c]; }
        }
        for (int r = m - 1; r >= 0; --r) { double t = d[r]; for (int k = r + 1; k < m; ++k) t -= M[r * m + k] * d[k]; d[r] = t / M[r * m + r]; }
        for (int a = 0; a < m; ++a) out[a] = g.r.v[(n - 1) * m + a] + d[a];
    };
    long long fired = 0;
    const auto finish = [&](long long n, const double* start, int cap) {  // today's pass from the start, capped; else today's solve
        if (!PT::capped(e, s, start, cap, maxIter, tol)) { ++fired; setup(n); PT::today(e, maxIter, tol); }
    };
    struct Scheme { std::string name; std::function<void(long long)> body; bool needJp = true; long long fired = 0, its = 0; };
    std::vector<Scheme> sc;
    sc.push_back({"today", [&](long long) { PT::today(e, maxIter, tol); }, false});
    for (int cap : {8, 12})
        sc.push_back({"linearised + safety " + std::to_string(cap), [&, cap](long long n) { linStep(n, v.data()); finish(n, v.data(), cap); }});
    for (const auto& gt : gates) {
        Model& md = models[gt.model];
        const auto* hard = &gt.hard;
        sc.push_back({gt.name + " + safety 8", [&, hard](long long n) {
            linStep(n, v.data());
            if ((*hard)[n]) {
                md.step(&g.r.p[n * m], &g.r.p[(n - 1) * m], &g.r.v[(n - 1) * m], &g.r.v[(n - 2) * m], v.data(), m, cand.data(), &sprev[n * m], s.Z.data());
                finish(n, cand.data(), 8);
            } else finish(n, v.data(), 8); }});
    }
    const char* cq = std::getenv("LWDF_PTABLE_TIME_CONF");  // quantile of the heads' disagreement below which head V starts
    for (size_t j = 0; j < models.size(); ++j) {
        Model& md = models[j];
        if (md.hybrid) continue;
        const auto net = [&, j](long long n) {
            const long long pn = n - 1;
            md.step(&g.r.p[n * m], &g.r.p[pn * m], &g.r.v[pn * m], &g.r.v[(n - 2) * m], v.data(), m, cand.data(), &sprev[n * m], s.Z.data());
        };
        for (int cap : {8, 12})
            sc.push_back({md.name + " gate + safety " + std::to_string(cap), [&, net, cap](long long n) {
                linStep(n, v.data());
                if (linRes0[n] >= gateT) {
                    net(n);
                    if (PT::resid(s, &g.r.p[n * m], cand.data(), &g.r.pins[n * nt], F.data(), iT.data(), nullptr) < linRes0[n]) std::copy(cand.begin(), cand.end(), v.begin());
                }
                finish(n, v.data(), cap); }});
        if (md.addprev == 5) {
            std::vector<double> so(dVs[j]); std::sort(so.begin(), so.end());
            const double q = cq ? std::atof(cq) : 0.5, t = so[std::min<size_t>(N - 1, size_t(q * N))];
            char nm[160]; std::snprintf(nm, sizeof nm, "%s confidence V q%.2f + safety 8", md.name.c_str(), q);
            sc.push_back({nm, [&, net, t](long long n) {
                linStep(n, v.data()); net(n);
                finish(n, md.lastD <= t ? cand.data() : v.data(), 8); }});
        }
    }
    const int S = int(sc.size());
    const long long B = N / 128;
    std::vector<std::vector<double>> smp(S, std::vector<double>(N, HUGE_VAL)), blk(S, std::vector<double>(B, HUGE_VAL)), rounds(S, std::vector<double>(3, 0.0));
    for (long long b = 1; b < B; ++b)
        for (int rep = 0; rep < 3; ++rep)
            for (int j = 0; j < S; ++j) {
                const int q = (j + rep * (S / 3 + 1)) % S;
                double tb = 0;
                for (long long n = b * 128; n < (b + 1) * 128; ++n) {
                    if (sc[q].needJp) PT::laws(s, &g.r.v[(n - 1) * m], &g.r.pins[(n - 1) * nt], iT.data(), Jp.data());
                    setup(n);
                    fired = 0;
                    const auto t0 = clk::now();
                    sc[q].body(n);
                    const double dt = secs(t0);
                    if (rep == 0) { sc[q].fired += fired; sc[q].its += PT::iters(e); }
                    tb += dt; smp[q][n] = std::min(smp[q][n], dt);
                }
                blk[q][b] = std::min(blk[q][b], tb); rounds[q][rep] += tb / (B - 1);
            }
    PT::restore(e, saved);
    say("TIME per scheme (us; min of 3 rotated rounds per sample / per 128-block; samples 128..%lld):\n", B * 128);
    for (int q = 0; q < S; ++q) {
        std::vector<double> a(smp[q].begin() + 128, smp[q].begin() + B * 128), b(blk[q].begin() + 1, blk[q].end());
        double ma = 0, mb = 0; for (double x : a) ma += x / a.size(); for (double x : b) mb += x / b.size();
        std::sort(a.begin(), a.end()); std::sort(b.begin(), b.end());
        const auto Q = [](const std::vector<double>& x, double f) { return x[std::min(x.size() - 1, size_t(f * x.size()))] * 1e6; };
        say("  %-44s sample mean %.3f p99 %.2f p99.9 %.2f max %.1f | block mean %.1f p99 %.1f p99.9 %.1f max %.1f | round means %.1f %.1f %.1f | safety fired %lld | engine iterations/sample %.3f\n",
            sc[q].name.c_str(), ma * 1e6, Q(a, 0.99), Q(a, 0.999), a.back() * 1e6, mb * 1e6, Q(b, 0.99), Q(b, 0.999), b.back() * 1e6,
            rounds[q][0] * 1e6, rounds[q][1] * 1e6, rounds[q][2] * 1e6, sc[q].fired, double(sc[q].its) / (B - 1) / 128);
    }
}

// Stage 2 for a two-headed model (L2WS-style): fine-tune it THROUGH k = 2 plain Newton steps with the real laws. Per batch:
// MSE on both heads (head V weighted 0.1) plus a tail term, the mean over the worst 8 % of the batch of
// log(1 + r2/tol)^2 with r2 the residual after two steps from head V's start; its gradient in v0 by forward differences.
// The batch mixes training samples (first 60 %), re-mined failures (every 15 s) and kink-dense exact samples
// (v moved near the device hinges, p = v + Z f(v), no solve). Adam; the result is written and returned for scoring.
Model trainThroughNewton(const Model& in, const std::vector<double>& vlin, double seconds, const char* outPath) {
    const Sys& s = g.sys; const int m = s.m, nt = int(s.triO.size()); const long long N = g.recorded, Ntr = N * 6 / 10;
    Model md = in;
    std::vector<Layer*> L; Layer* norm = nullptr;
    for (auto& l : md.layers) { if (l.type == "norm") norm = &l; else L.push_back(&l); }  // dense, dense, headv, headi
    Layer &d1 = *L[0], &d2 = *L[1], &hv = *L[2], &hi = *L[3];
    const int H1 = d1.nout, H2 = d2.nout, nin = d1.nin;
    std::vector<std::vector<float>*> P = {&d1.W, &d1.b, &d2.W, &d2.b, &hv.W, &hv.b, &hi.W, &hi.b};
    std::vector<std::vector<float>> gr(P.size()), m1(P.size()), m2(P.size());
    for (size_t q = 0; q < P.size(); ++q) { gr[q].assign(P[q]->size(), 0.f); m1[q] = gr[q]; m2[q] = gr[q]; }
    struct Smp { double p[16], vs[16], vp[16], vl[16], st[16]; unsigned char pins[4]; };
    std::mt19937_64 rng(11); std::normal_distribution<double> nd(0, 1);
    std::vector<double> i(m), J(size_t(m) * m), F(m), M, dd(m);
    const auto fromRec = [&](long long n, Smp& x) {
        for (int a = 0; a < m; ++a) { x.p[a] = g.r.p[n * m + a]; x.vs[a] = g.r.v[n * m + a]; x.vp[a] = g.r.v[(n - 1) * m + a]; x.vl[a] = vlin[n * m + a]; }
        std::copy(&g.r.pins[n * nt], &g.r.pins[n * nt] + nt, x.pins);
        PT::laws(s, x.vs, x.pins, i.data(), nullptr);
        for (int a = 0; a < m; ++a) x.st[a] = std::sqrt(std::max(0.0, i[a]));
    };
    const auto kink = [&](long long n, Smp& x) {
        fromRec(n, x);
        for (int d : s.devs) { const RootDevice& dev = PT::dev(*s.e, d); const int a = s.local(dev.portBase); x.vs[a] += 5.0 * nd(rng); x.vs[a + 1] += 2.0 * nd(rng); }
        PT::laws(s, x.vs, x.pins, i.data(), nullptr);
        for (int a = 0; a < m; ++a) { double t = x.vs[a]; for (int b = 0; b < m; ++b) t += s.Z[a * m + b] * i[b]; x.p[a] = t; x.st[a] = std::sqrt(std::max(0.0, i[a])); }
        PT::laws(s, x.vp, &g.r.pins[(n - 1) * nt], i.data(), J.data());  // the linearised start from the previous answer
        PT::jacM(s, J.data(), M);
        for (int a = 0; a < m; ++a) dd[a] = x.p[a] - g.r.p[(n - 1) * m + a];
        luSolve(m, M, dd.data());
        for (int a = 0; a < m; ++a) x.vl[a] = x.vp[a] + dd[a];
    };
    struct Fw { float x0[64], z1[64], h1[64], z2[64], h2[64], ov[16], oi[16]; double v0[16], sh[16]; bool clip[16]; };
    const auto forward = [&](const Smp& x, Fw& f) {
        float raw[64]; int k = 0;
        for (int a = 0; a < m; ++a) raw[k++] = float(x.p[a]);
        for (int a = 0; a < m; ++a) raw[k++] = float(x.vp[a]);
        for (int a = 0; a < m; ++a) raw[k++] = float(x.vl[a] - x.vp[a]);
        for (int a = 0; a < nin; ++a) f.x0[a] = (raw[a] - norm->mu[a]) / norm->sd[a];
        for (int o = 0; o < H1; ++o) { float t = d1.b[o]; for (int a = 0; a < nin; ++a) t += d1.W[o * nin + a] * f.x0[a]; f.z1[o] = t; f.h1[o] = t > 0 ? t : 0.1f * t; }
        for (int o = 0; o < H2; ++o) { float t = d2.b[o]; for (int a = 0; a < H1; ++a) t += d2.W[o * H1 + a] * f.h1[a]; f.z2[o] = t; f.h2[o] = t > 0 ? t : 0.1f * t; }
        for (int o = 0; o < m; ++o) {
            float t = hv.b[o], u = hi.b[o];
            for (int a = 0; a < H2; ++a) { t += hv.W[o * H2 + a] * f.h2[a]; u += hi.W[o * H2 + a] * f.h2[a]; }
            f.ov[o] = t; f.oi[o] = u;
            const double c = double(t) * hv.sd[o];
            f.clip[o] = std::abs(c) > hv.mu[o];
            f.v0[o] = x.vl[o] + std::clamp(c, -double(hv.mu[o]), double(hv.mu[o]));
            f.sh[o] = std::max(0.0, double(u) * hi.sd[o] + hi.mu[o]);
        }
    };
    const auto after2 = [&](const Smp& x, const double* v0) {  // tail loss of the residual after two plain Newton steps
        std::vector<double> v(v0, v0 + m);
        double r = PT::resid(s, x.p, v.data(), x.pins, F.data(), i.data(), J.data());
        for (int k = 0; k < 2 && r < HUGE_VAL && r > 0; ++k) r = PT::newtonStep(s, x.p, v.data(), x.pins, F.data(), i.data(), J.data());
        return std::pair<double, double>{0.0, r};
    };
    // The loss: two Newton steps limited to 25 V per port (bounded, so differences stay informative), error to the answer.
    const auto loss2 = [&](const Smp& x, const double* v0) {
        std::vector<double> v(v0, v0 + m);
        for (int k = 0; k < 2; ++k) {
            PT::resid(s, x.p, v.data(), x.pins, F.data(), i.data(), J.data());
            PT::jacM(s, J.data(), M);
            if (!luSolve(m, M, F.data())) break;
            double mx = 0; for (double d : F) mx = std::max(mx, std::abs(d));
            const double t = mx > 25.0 ? 25.0 / mx : 1.0;
            for (int a = 0; a < m; ++a) v[a] -= t * F[a];
        }
        double err = 0;
        for (int a = 0; a < m; ++a) { const double d = std::abs(v[a] - x.vs[a]); err = std::max(err, std::isfinite(d) ? std::min(d, 1e6) : 1e6); }
        const double l = std::log1p(err / kTol);
        return l * l;
    };
    const auto backward = [&](const Fw& f, const float* gov, const float* goi) {
        float dh2[64] = {}, dz2[64], dh1[64] = {}, dz1[64];
        for (int o = 0; o < m; ++o) {
            for (int a = 0; a < H2; ++a) { gr[4][o * H2 + a] += gov[o] * f.h2[a]; gr[6][o * H2 + a] += goi[o] * f.h2[a]; dh2[a] += gov[o] * hv.W[o * H2 + a] + goi[o] * hi.W[o * H2 + a]; }
            gr[5][o] += gov[o]; gr[7][o] += goi[o];
        }
        for (int o = 0; o < H2; ++o) { dz2[o] = dh2[o] * (f.z2[o] > 0 ? 1.f : 0.1f); gr[3][o] += dz2[o]; for (int a = 0; a < H1; ++a) { gr[2][o * H1 + a] += dz2[o] * f.h1[a]; dh1[a] += dz2[o] * d2.W[o * H1 + a]; } }
        for (int o = 0; o < H1; ++o) { dz1[o] = dh1[o] * (f.z1[o] > 0 ? 1.f : 0.1f); gr[1][o] += dz1[o]; for (int a = 0; a < nin; ++a) gr[0][o * nin + a] += dz1[o] * f.x0[a]; }
    };
    const auto heldOut = [&](const char* what, int which) {  // 0 linearised, 1 head V
        long long ok = 0, cnt = 0; std::vector<double> rr; Smp x; Fw f;
        for (long long n = Ntr; n < N; n += 4) {
            fromRec(n, x); forward(x, f);
            const double r = after2(x, which ? f.v0 : x.vl).second;
            ok += r <= kTol; ++cnt; rr.push_back(std::isfinite(r) ? r : 1e30);
        }
        std::sort(rr.begin(), rr.end());
        say("stage 2 held-out (every 4th of the last 40 %%) %s: within 20 uV after 2 plain steps %.3f%%, residual p99 %.3g p99.9 %.3g max %.3g\n",
            what, 100.0 * ok / cnt, rr[size_t(0.99 * rr.size())], rr[size_t(0.999 * rr.size())], rr.back());
    };
    heldOut("linearised start", 0); heldOut("head V before", 1);
    std::vector<long long> hard, linFail, heldFail;  // where the linearised start misses after two limited steps: the net's job
    {
        Smp x;
        for (int j = 0; j < 20000; ++j) { const long long n = 2 + static_cast<long long>(rng() % static_cast<unsigned long long>(Ntr - 2)); fromRec(n, x); if (loss2(x, x.vl) > 1.0) linFail.push_back(n); }
        for (long long n = Ntr; n < N && heldFail.size() < 3000; n += 7) { fromRec(n, x); if (loss2(x, x.vl) > 1.0) heldFail.push_back(n); }
        say("stage 2: the linearised start misses after two limited steps on %zu of 20000 training samples; %zu held-out ones kept\n", linFail.size(), heldFail.size());
    }
    std::vector<std::vector<float>> best(P.size()); double bestHeld = HUGE_VAL;
    for (size_t q = 0; q < P.size(); ++q) best[q] = *P[q];
    const int Bn = 128, worst = 10; const double lr = 3e-4, b1 = 0.9, b2 = 0.999;
    long long step = 0, mined = 0; double tailMean = 0;
    const auto t0 = clk::now(); double nextMine = 0;
    std::vector<Smp> batch(Bn); std::vector<Fw> fw(Bn); std::vector<double> lt(Bn);
    while (secs(t0) < seconds) {
        if (secs(t0) >= nextMine) {  // re-mine: failures after two steps among 8000 random training samples
            Smp x; Fw f; hard.clear();
            for (int j = 0; j < 8000; ++j) { const long long n = 2 + static_cast<long long>(rng() % static_cast<unsigned long long>(Ntr - 2)); fromRec(n, x); forward(x, f); if (loss2(x, f.v0) > 1.0) hard.push_back(n); }
            double hl = 0;  // keep the best weights by the loss on 4000 held-out samples
            for (long long n : heldFail) { fromRec(n, x); forward(x, f); hl += loss2(x, f.v0) / heldFail.size(); }
            if (hl < bestHeld) { bestHeld = hl; for (size_t q = 0; q < P.size(); ++q) best[q] = *P[q]; }
            mined += hard.size(); nextMine += 15.0;
            say("stage 2 at %.0f s: %zu of 8000 training samples off by > 35 uV after 2 limited steps; held-out loss where the linearised start misses %.3f (best %.3f); tail mean %.3g\n", secs(t0), hard.size(), hl, bestHeld, tailMean);
        }
        for (auto& gq : gr) std::fill(gq.begin(), gq.end(), 0.f);
        for (int j = 0; j < Bn; ++j) {
            const long long n = 2 + static_cast<long long>(rng() % static_cast<unsigned long long>(Ntr - 2));
            if (j < Bn / 2 || hard.empty()) fromRec(linFail.empty() ? n : linFail[rng() % linFail.size()], batch[j]);
            else if (j < 3 * Bn / 4) fromRec(hard[rng() % hard.size()], batch[j]);
            else kink(n, batch[j]);
            forward(batch[j], fw[j]);
            lt[j] = loss2(batch[j], fw[j].v0);
            float gov[16], goi[16];
            for (int o = 0; o < m; ++o) {
                const Fw& f = fw[j];
                const double ct = (batch[j].vs[o] - batch[j].vl[o]) / hv.sd[o];
                gov[o] = f.clip[o] ? 0.f : float(0.1 * 2.0 / m * (f.ov[o] - ct) / Bn);
                goi[o] = f.sh[o] > 0 ? float(2.0 / m * (f.sh[o] - batch[j].st[o]) / hi.sd[o] / Bn) : 0.f;
            }
            backward(fw[j], gov, goi);
        }
        std::vector<int> ord(Bn); for (int j = 0; j < Bn; ++j) ord[j] = j;
        std::partial_sort(ord.begin(), ord.begin() + worst, ord.end(), [&](int a, int b) { return lt[a] > lt[b]; });
        tailMean = 0;
        for (int w = 0; w < worst; ++w) {
            const int j = ord[w]; tailMean += lt[j] / worst;
            if (lt[j] <= 0) continue;
            float gov[16], goi[16] = {};
            for (int o = 0; o < m; ++o)  // forward differences through the steps only added noise: weight these samples' regression
                gov[o] = fw[j].clip[o] ? 0.f : float(2.0 / m * (fw[j].ov[o] - (batch[j].vs[o] - batch[j].vl[o]) / hv.sd[o]) / worst);
            backward(fw[j], gov, goi);
        }
        ++step;
        const double c1 = 1 - std::pow(b1, double(step)), c2 = 1 - std::pow(b2, double(step));
        for (size_t q = 0; q < P.size(); ++q)
            for (size_t k = 0; k < P[q]->size(); ++k) {
                const float gk = std::isfinite(gr[q][k]) ? std::clamp(gr[q][k], -10.f, 10.f) : 0.f;
                m1[q][k] = float(b1 * m1[q][k] + (1 - b1) * gk); m2[q][k] = float(b2 * m2[q][k] + (1 - b2) * gk * gk);
                (*P[q])[k] -= float(lr * (m1[q][k] / c1) / (std::sqrt(m2[q][k] / c2) + 1e-8));
            }
    }
    for (size_t q = 0; q < P.size(); ++q) *P[q] = best[q];
    say("stage 2: %lld steps of %d in %.0f s, %lld failures re-mined in total, kept the weights with held-out loss %.3f\n", step, Bn, secs(t0), mined, bestHeld);
    heldOut("head V after", 1);
    if (FILE* f = std::fopen(outPath, "w")) {
        const auto W = [&](const std::vector<float>& v) { for (float x : v) std::fprintf(f, " %.9g", x); };
        std::fprintf(f, "ptmodel 2\nfeats 1 0 1 0 1 0\naddprev 5\nhybrid 0\nnorm %d", norm->nin); W(norm->mu); W(norm->sd);
        for (Layer* l : {&d1, &d2}) { std::fprintf(f, "\ndense %d %d 2", l->nin, l->nout); W(l->W); W(l->b); }
        std::fprintf(f, "\nheadv %d %d", hv.nin, hv.nout); W(hv.W); W(hv.b); W(hv.sd); W(hv.mu);
        std::fprintf(f, "\nheadi %d %d", hi.nin, hi.nout); W(hi.W); W(hi.b); W(hi.mu); W(hi.sd);
        std::fprintf(f, "\nend\n"); std::fclose(f);
    }
    md.name = in.name + "-k2";
    return md;
}

// Free gates: can the samples where a net's start beats the linearised one be told apart BEFORE choosing, with no law
// evaluation and no net? Hard (per net) = the linearised start needs the safety at 8, or its residual after two plain
// steps is over twice the net's. G1 v_lin outside the range the true solutions occupy (widened by 10 %), G2 the step
// |v_lin - v_prev| per port in units of the true step's spread, G3 a hinge flip from v_prev to v_lin (plate current of the
// linearised model crossing the tolerance current, or a grid voltage crossing zero), G4 |p - p_prev| in units of its spread.
// Then each net with the best gate (most hard caught minus easy sent) and no comparison: hard -> the net's start, else v_lin.
std::vector<FreeGate> freeGates(EngineStep& e, std::vector<Model>& models, const std::vector<std::vector<double>>& ests,
                                const std::vector<double>& vlin, const std::vector<float>& lin2, const std::vector<unsigned char>& linFired) {
    const Sys& s = g.sys; const int m = s.m, nt = int(s.triO.size()); const long long N = g.recorded, Ntr = N * 6 / 10;
    std::vector<double> lo(m, HUGE_VAL), hi(m, -HUGE_VAL), sdS(m, 0), sdP(m, 0), i(m), J(size_t(m) * m), F(m), thr(m);
    for (int c = 0; c < m; ++c) { double z = 0; for (int r = 0; r < m; ++r) z = std::max(z, std::abs(s.Z[r * m + c])); thr[c] = kTol / std::max(z, 1e-30); }
    for (long long n = 1; n < Ntr; ++n)
        for (int a = 0; a < m; ++a) {
            const double v = g.r.v[n * m + a];
            lo[a] = std::min(lo[a], v); hi[a] = std::max(hi[a], v);
            sdS[a] += std::pow(v - g.r.v[(n - 1) * m + a], 2) / Ntr; sdP[a] += std::pow(g.r.p[n * m + a] - g.r.p[(n - 1) * m + a], 2) / Ntr;
        }
    for (int a = 0; a < m; ++a) { const double w = 0.1 * (hi[a] - lo[a]); lo[a] -= w; hi[a] += w; sdS[a] = std::sqrt(sdS[a]) + 1e-12; sdP[a] = std::sqrt(sdP[a]) + 1e-12; }
    std::vector<unsigned char> isGrid(m, 0);
    for (int d : s.devs) isGrid[s.local(PT::dev(e, d).portBase) + 1] = 1;
    std::vector<float> G2(N, 0), G4(N, 0); std::vector<unsigned char> G1(N, 0), G3(N, 0);
    for (long long n = 1; n < N; ++n) {
        const double* vl = &vlin[n * m]; const double* vp = &g.r.v[(n - 1) * m];
        PT::laws(s, vp, &g.r.pins[(n - 1) * nt], i.data(), J.data());  // the previous answer's, free in the solver
        for (int a = 0; a < m; ++a) {
            G1[n] |= vl[a] < lo[a] || vl[a] > hi[a];
            G2[n] = std::max(G2[n], float(std::abs(vl[a] - vp[a]) / sdS[a]));
            G4[n] = std::max(G4[n], float(std::abs(g.r.p[n * m + a] - g.r.p[(n - 1) * m + a]) / sdP[a]));
            if (isGrid[a]) { G3[n] |= (vl[a] > 0) != (vp[a] > 0); continue; }
            double il = i[a]; for (int b = 0; b < m; ++b) il += J[a * m + b] * (vl[b] - vp[b]);
            G3[n] |= (il > thr[a]) != (i[a] > thr[a]);
        }
    }
    const auto q = [&](const std::vector<float>& x, double f) { std::vector<float> y(x); std::nth_element(y.begin(), y.begin() + size_t(f * N), y.end()); return y[size_t(f * N)]; };
    std::vector<FreeGate> out;
    for (size_t j = 0; j < models.size(); ++j) {
        if (models[j].hybrid || ests[j].empty()) continue;
        std::vector<unsigned char> hard(N, 0);
        std::vector<double> v(m);
        long long nh = 0;
        for (long long n = 2; n < N; ++n) {
            std::copy(&ests[j][n * m], &ests[j][n * m] + m, v.begin());
            double r = PT::resid(s, &g.r.p[n * m], v.data(), &g.r.pins[n * nt], F.data(), i.data(), J.data());
            for (int k = 0; k < 2 && r < HUGE_VAL && r > 0; ++k) r = PT::newtonStep(s, &g.r.p[n * m], v.data(), &g.r.pins[n * nt], F.data(), i.data(), J.data());
            if (!std::isfinite(r)) r = HUGE_VAL;
            hard[n] = linFired[n] || double(lin2[n]) > 2.0 * r;
            nh += hard[n];
        }
        say("free gates for %s: hard samples (linearised needs the safety at 8, or its 2-step residual > 2x the net's) %lld (%.2f%%)\n",
            models[j].name.c_str(), nh, 100.0 * nh / N);
        std::string best; std::vector<unsigned char> bestMask; double bestScore = -1;
        const auto score = [&](const std::string& nm, const std::function<bool(long long)>& gate) {
            long long sent = 0, caught = 0, wrong = 0;
            std::vector<unsigned char> mask(N, 0);
            for (long long n = 2; n < N; ++n) if (gate(n)) { mask[n] = 1; ++sent; caught += hard[n]; wrong += !hard[n]; }
            const double rec = double(caught) / std::max(nh, 1LL), fp = double(wrong) / std::max(N - 2 - nh, 1LL);
            say("  %-34s sent to the net %6.2f%% | hard caught %6.2f%% | easy sent %6.2f%%\n", nm.c_str(), 100.0 * sent / N, 100.0 * rec, 100.0 * fp);
            if (rec - fp > bestScore) { bestScore = rec - fp; best = nm; bestMask = mask; }
        };
        score("G1 v_lin out of range", [&](long long n) { return G1[n] != 0; });
        score("G3 hinge flip", [&](long long n) { return G3[n] != 0; });
        score("G1 or G3", [&](long long n) { return G1[n] || G3[n]; });
        for (double f : {0.6, 0.8, 0.9, 0.95}) {
            const float t2 = q(G2, f), t4 = q(G4, f);
            char nm[64];
            std::snprintf(nm, sizeof nm, "G2 step > %.3g (top %.0f%%)", t2, 100 * (1 - f)); score(nm, [&](long long n) { return G2[n] > t2; });
            std::snprintf(nm, sizeof nm, "G4 dp > %.3g (top %.0f%%)", t4, 100 * (1 - f)); score(nm, [&](long long n) { return G4[n] > t4; });
            std::snprintf(nm, sizeof nm, "G1 or G3 or G2 top %.0f%%", 100 * (1 - f)); score(nm, [&](long long n) { return G1[n] || G3[n] || G2[n] > t2; });
        }
        say("  best: %s\n", best.c_str());
        out.push_back({models[j].name + " free gate [" + best + "]", j, bestMask});
        const auto& mask = out.back().hard;
        armStartLU = 1;
        runArm(out.back().name.c_str(), [&, j](long long n, double* vv) { std::copy(&(mask[n] ? ests[j] : vlin)[n * m], &(mask[n] ? ests[j] : vlin)[n * m] + m, vv); return true; });
    }
    return out;
}

// The solver's own iterate as the net's input. ITERDUMP: per sample p, v_prev, the answer v and its sqrt-currents, then for
// k = 1, 2, 3 the iterate of today's pass from the linearised start capped at k, its residual F, converged (training data).
// iterArm: the pass from the linearised start for x iterations; still unconverged -> the net's prediction from that iterate
// (and F there) replaces it, then the pass continues within the same total of 8 iterations, else today's solver.
// The plain Newton step at v (laws and Jacobian at v, one LU): d = -(I + Z J)^-1 F(v).
void newtonDir(const Sys& s, long long n, const double* v, double* d) {
    const int m = s.m, nt = int(s.triO.size());
    std::vector<double> F(m), i(m), J(size_t(m) * m), M;
    PT::resid(s, &g.r.p[n * m], v, &g.r.pins[n * nt], F.data(), i.data(), J.data());
    PT::jacM(s, J.data(), M);
    if (!luSolve(m, M, F.data())) std::fill(F.begin(), F.end(), 0.0);
    for (int a = 0; a < m; ++a) d[a] = -F[a];
}
// ITERDUMP8: samples unconverged after 2 iterations of today's pass from the linearised start: n, p, v_prev, v, v_lin, then
// for k = 1..8 the iterate of the pass capped at k, its residual, the Newton step there, converged.
void iterDump8(EngineStep& e, const std::vector<double>& vlin, const char* path) {
    const Sys& s = g.sys; const int m = s.m, K = s.K, nt = int(s.triO.size()); const long long N = g.recorded;
    FILE* f = std::fopen(path, "wb"); if (!f) return;
    const int hdr[2] = {0x50544938, m}; std::fwrite(hdr, 4, 2, f);
    std::vector<double> i(m), F(m), vk(m), dk(m); std::vector<float> rec(1 + 4 * m + 8 * (3 * m + 1));
    PT::Saved saved = PT::save(e);
    long long kept = 0;
    for (long long n = 2; n < N; ++n) {
        const double* p = &g.r.p[n * m];
        const auto C = [&](int cap) {
            PT::laws(s, &vlin[n * m], &g.r.pins[n * nt], i.data(), nullptr);
            return PT::cont(e, s, cap, contTol, &g.r.vocK[n * K], &g.r.vvK[n * K], &g.r.vvK[(n - 1) * K], &g.r.vvK[(n - 2) * K], &g.r.pinsK[(n - 1) * K], &vlin[n * m], i.data());
        };
        if (C(2).conv) continue;
        rec[0] = float(n);
        for (int a = 0; a < m; ++a) { rec[1 + a] = float(p[a]); rec[1 + m + a] = float(g.r.v[(n - 1) * m + a]); rec[1 + 2 * m + a] = float(g.r.v[n * m + a]); rec[1 + 3 * m + a] = float(vlin[n * m + a]); }
        for (int k = 1; k <= 8; ++k) {
            const auto c = C(k);
            PT::ports(e, s, vk.data());
            PT::resid(s, p, vk.data(), &g.r.pins[n * nt], F.data(), i.data(), nullptr);
            newtonDir(s, n, vk.data(), dk.data());
            float* r = &rec[1 + 4 * m + (k - 1) * (3 * m + 1)];
            for (int a = 0; a < m; ++a) { r[a] = float(vk[a]); r[m + a] = float(F[a]); r[2 * m + a] = float(dk[a]); }
            r[3 * m] = c.conv;
        }
        std::fwrite(rec.data(), 4, rec.size(), f); ++kept;
    }
    PT::restore(e, saved);
    std::fclose(f);
    say("iterate dump to k=8: %lld samples to %s\n", kept, path);
}
void iterDump(EngineStep& e, const std::vector<double>& vlin, const char* path) {
    const Sys& s = g.sys; const int m = s.m, K = s.K, nt = int(s.triO.size()); const long long N = g.recorded;
    FILE* f = std::fopen(path, "wb"); if (!f) return;
    const int hdr[3] = {0x50544933, m, int(N - 2)}; std::fwrite(hdr, 4, 3, f);
    std::vector<double> i(m), F(m), vk(m), dk(m); std::vector<float> rec(4 * m + 3 * (2 * m + 1)), st(3 * m);
    FILE* fs = std::getenv("LWDF_PTABLE_STEPDUMP") ? std::fopen(std::getenv("LWDF_PTABLE_STEPDUMP"), "wb") : nullptr;  // Newton step at each v_k
    PT::Saved saved = PT::save(e);
    for (long long n = 2; n < N; ++n) {
        const double* p = &g.r.p[n * m];
        PT::laws(s, &g.r.v[n * m], &g.r.pins[n * nt], i.data(), nullptr);
        for (int a = 0; a < m; ++a) { rec[a] = float(p[a]); rec[m + a] = float(g.r.v[(n - 1) * m + a]); rec[2 * m + a] = float(g.r.v[n * m + a]); rec[3 * m + a] = float(std::sqrt(std::max(0.0, i[a]))); }
        for (int k = 1; k <= 3; ++k) {
            PT::laws(s, &vlin[n * m], &g.r.pins[n * nt], i.data(), nullptr);
            const auto c = PT::cont(e, s, k, contTol, &g.r.vocK[n * K], &g.r.vvK[n * K], &g.r.vvK[(n - 1) * K], &g.r.vvK[(n - 2) * K], &g.r.pinsK[(n - 1) * K], &vlin[n * m], i.data());
            PT::ports(e, s, vk.data());
            PT::resid(s, p, vk.data(), &g.r.pins[n * nt], F.data(), i.data(), nullptr);
            float* r = &rec[4 * m + (k - 1) * (2 * m + 1)];
            for (int a = 0; a < m; ++a) { r[a] = float(vk[a]); r[m + a] = float(F[a]); }
            r[2 * m] = c.conv;
            if (fs) { newtonDir(s, n, vk.data(), dk.data()); for (int a = 0; a < m; ++a) st[(k - 1) * m + a] = float(dk[a]); }
        }
        std::fwrite(rec.data(), 4, rec.size(), f);
        if (fs) std::fwrite(st.data(), 4, st.size(), fs);
    }
    PT::restore(e, saved);
    std::fclose(f); if (fs) std::fclose(fs);
    say("iterate dump: %lld samples to %s\n", N - 2, path);
}
// Regime hint: where the predicted sqrt-currents sHat and the laws at v disagree on a device conducting, one plain step from v
// with that device on the predicted side (conducting: the previous answer's linearisation; cut off: zero current).
bool hintStep(EngineStep& e, long long n, const double* sHat, const std::vector<double>& thr, double* v) {
    const Sys& s = g.sys; const int m = s.m, nt = int(s.triO.size());
    const double* p = &g.r.p[n * m];
    std::vector<double> ii(m), JJ(size_t(m) * m), FF(m), iP(m), JP(size_t(m) * m), M;
    PT::laws(s, v, &g.r.pins[n * nt], ii.data(), JJ.data());
    bool any = false, lawsPrev = false;
    for (int d : s.devs) {
        const RootDevice& dev = PT::dev(e, d);
        const int a = s.local(dev.portBase), sz = dev.kind == DeviceKind::Triode ? 2 : dev.numPorts;
        const bool predOn = sHat[a] * sHat[a] > thr[a], on = ii[a] > thr[a];
        if (predOn == on) continue;
        any = true;
        if (predOn && !lawsPrev) { PT::laws(s, &g.r.v[(n - 1) * m], &g.r.pins[(n - 1) * nt], iP.data(), JP.data()); lawsPrev = true; }
        for (int r = a; r < a + sz; ++r) {
            ii[r] = 0.0;
            for (int c = a; c < a + sz; ++c) {
                JJ[r * m + c] = predOn ? JP[r * m + c] : 0.0;
                if (predOn) ii[r] += JP[r * m + c] * (v[c] - g.r.v[(n - 1) * m + c]);
            }
            if (predOn) ii[r] += iP[r];
        }
    }
    if (!any) return false;
    for (int a = 0; a < m; ++a) { double f = v[a] - p[a]; for (int b = 0; b < m; ++b) f += s.Z[a * m + b] * ii[b]; FF[a] = f; }
    PT::jacM(s, JJ.data(), M);
    if (!luSolve(m, M, FF.data())) return true;
    for (int a = 0; a < m; ++a) v[a] -= FF[a];
    return true;
}
// cmp: the net's point only where its residual is below the iterate's (one more law evaluation). fit models also see the
// earlier iterates 1..x-1 (v_j - v_prev, F_j); hint: the I head's regime hint as the first step after the net; safety: total cap.
void iterArm(EngineStep& e, Model& md, int x, const std::vector<double>& vlin, const std::vector<double>& thr, bool cmp, bool hint, int safety, double gateF = 0, bool again = false) {
    const Sys& s = g.sys; const int m = s.m, K = s.K, nt = int(s.triO.size()), devs = int(s.devs.size()); const long long N = g.recorded;
    std::vector<double> i(m), F(m), vx(m), v2(m), extra;
    std::vector<int> its(N, 0), evs(N, 0);
    long long fired = 0, used = 0, hinted = 0;
    PT::Saved saved = PT::save(e);
    static const bool pinToday = std::getenv("LWDF_PTABLE_ITERPIN") != nullptr;  // pins as today at the sample's start, re-pin after
    std::vector<unsigned char> pin0(K);
    for (long long n = 2; n < N; ++n) {
        const double* p = &g.r.p[n * m];
        if (pinToday) PT::pinStart(e, &g.r.vocK[n * K], &g.r.iiK[(n - 1) * K], &g.r.pinsK[(n - 1) * K], pin0.data());
        const unsigned char* pins = pinToday ? pin0.data() : &g.r.pinsK[(n - 1) * K];
        const auto C = [&](const double* v0, int cap) {
            PT::laws(s, v0, &g.r.pins[n * nt], i.data(), nullptr);
            return PT::cont(e, s, cap, contTol, &g.r.vocK[n * K], &g.r.vvK[n * K], &g.r.vvK[(n - 1) * K], &g.r.vvK[(n - 2) * K], pins, v0, i.data());
        };
        if (PT::resid(s, p, &vlin[n * m], &g.r.pins[n * nt], F.data(), i.data(), nullptr) <= kTol) { its[n] = 1; evs[n] = devs; continue; }  // as the linearised arm: done at its start
        const auto c1 = C(&vlin[n * m], x);
        int it = 1 + int(c1.iters), ev = int(c1.evals);
        bool conv = c1.conv;
        if (!conv) {
            ++used;
            PT::ports(e, s, vx.data());
            extra.clear();
            const double rx0 = PT::resid(s, p, vx.data(), &g.r.pins[n * nt], F.data(), i.data(), nullptr);
            for (int j = 1; md.fit && j < x && rx0 > gateF; ++j) {  // the same pass capped at j: its iterate j (not counted, the pass has it)
                C(&vlin[n * m], j);
                PT::ports(e, s, v2.data());
                PT::resid(s, p, v2.data(), &g.r.pins[n * nt], F.data(), i.data(), nullptr);
                for (int a = 0; a < m; ++a) extra.push_back(v2[a] - g.r.v[(n - 1) * m + a]);
                extra.insert(extra.end(), F.begin(), F.end());
            }
            std::vector<double> dx(m);
            // Mixing net at iterate vk: the Newton step d there (one LU, +1 iteration; laws+J come with F(vk)), candidates the
            // x-1 earlier iterates in hist (v_j - v_prev, F_j), vk, vk + d, vk + d/2, v_prev, v_lin; softmax or affine weights.
            const auto mixAt = [&](Model& mm, const double* vk, const double* Fk, const std::vector<double>& hist, double* out) {
                newtonDir(s, n, vk, dx.data()); it += 1;
                mm.vprev3 = &g.r.v[std::max(0LL, n - 3) * m];
                std::vector<double> in(hist); in.insert(in.end(), dx.begin(), dx.end());
                mm.step(p, &g.r.p[(n - 1) * m], &g.r.v[(n - 1) * m], &g.r.v[(n - 2) * m], vk, m, out, nullptr, s.Z.data(), Fk, &in);
                const int nc = x + 4; const bool per = int(mm.lastS.size()) == nc * m;
                for (int a = 0; a < m; ++a) {
                    const double vp = g.r.v[(n - 1) * m + a];
                    double w[16], cv[16], mx = -1e300, sum = 0;
                    for (int c = 0; c < nc; ++c) {
                        w[c] = mm.lastS[per ? c * m + a : c]; mx = std::max(mx, w[c]); sum += w[c];
                        cv[c] = c < x - 1 ? hist[c * 2 * m + a] + vp : c == x - 1 ? vk[a] : c == x ? vk[a] + dx[a] : c == x + 1 ? vk[a] + 0.5 * dx[a] : c == x + 2 ? vp : vlin[n * m + a];
                    }
                    if (mm.mix == 1) { sum = 0; for (int c = 0; c < nc; ++c) { w[c] = std::exp(w[c] - mx); sum += w[c]; } for (int c = 0; c < nc; ++c) w[c] /= sum; }
                    else for (int c = 0; c < nc; ++c) w[c] += (1.0 - sum) / nc;
                    out[a] = 0; for (int c = 0; c < nc; ++c) out[a] += w[c] * cv[c];
                }
            };
            const double rx = PT::resid(s, p, vx.data(), &g.r.pins[n * nt], F.data(), i.data(), nullptr);
            const bool mixed = md.addprev == 6 && rx > gateF;
            if (mixed) {
                mixAt(md, vx.data(), F.data(), extra, v2.data());
                if (cmp) {  // kept only if its residual beats the plain Newton point's (both evaluated)
                    std::vector<double> F2(m), vn(m);
                    for (int a = 0; a < m; ++a) vn[a] = vx[a] + dx[a];
                    ev += 2 * devs;
                    if (!(PT::resid(s, p, v2.data(), &g.r.pins[n * nt], F2.data(), i.data(), nullptr) < PT::resid(s, p, vn.data(), &g.r.pins[n * nt], F2.data(), i.data(), nullptr))) v2 = vx;
                }
            } else if (rx > gateF) md.step(p, &g.r.p[(n - 1) * m], &g.r.v[(n - 1) * m], &g.r.v[(n - 2) * m], vx.data(), m, v2.data(), nullptr, s.Z.data(), F.data(), &extra);
            else { v2 = vx; --used; }
            int hintIt = 0;
            if (hint && hintStep(e, n, md.lastS.data(), thr, v2.data())) { ++hinted; hintIt = 1; it += 1; ev += devs; }
            if (cmp && md.addprev != 6) {
                std::vector<double> F2(m);
                ev += devs;
                if (!(PT::resid(s, p, v2.data(), &g.r.pins[n * nt], F2.data(), i.data(), nullptr) < rx)) v2 = vx;
            }
            if (again && mixed) {  // the mix again after every further unconverged iteration, window of the last x iterates
                std::vector<double> hist(extra), vk(m), Fk(m), prevV(vx), prevF(F);
                int mixes = 0;
                // LWDF_PTABLE_ITERNET2: own weights for the later mixes; LWDF_PTABLE_ITERREPDUMP: rows n p v_prev v v_k F_k d_k v_lin
                // (float32) at every later mix, to fit those weights on the iterates this scheme really produces
                static Model* md2 = [] { auto* q = new Model; const char* f = std::getenv("LWDF_PTABLE_ITERNET2"); return f && q->load(f) ? q : nullptr; }();
                static FILE* repDump = std::getenv("LWDF_PTABLE_ITERREPDUMP") ? std::fopen(std::getenv("LWDF_PTABLE_ITERREPDUMP"), "ab") : nullptr;
                for (int left = safety - x; left > 0 && !conv;) {
                    static const int every = std::max(1, std::atoi(std::getenv("LWDF_PTABLE_ITERREP")));  // mix again after every n unconverged iterations
                    static const int maxMix = std::getenv("LWDF_PTABLE_ITERREPMAX") ? std::atoi(std::getenv("LWDF_PTABLE_ITERREPMAX")) : 1 << 20;
                    const auto c = C(v2.data(), mixes < maxMix ? std::min(every, left) : left);
                    it += int(c.iters); ev += devs + int(c.evals); left -= std::max(1, int(c.iters)); conv = c.conv;
                    if (conv || left <= 0) break;
                    PT::ports(e, s, vk.data());
                    PT::resid(s, p, vk.data(), &g.r.pins[n * nt], Fk.data(), i.data(), nullptr);
                    if (x > 1) {
                        for (int a = 0; a < m; ++a) hist.push_back(prevV[a] - g.r.v[(n - 1) * m + a]);
                        hist.insert(hist.end(), prevF.begin(), prevF.end());
                        hist.erase(hist.begin(), hist.begin() + 2 * m);
                    }
                    prevV = vk; prevF = Fk;
                    mixAt(md2 ? *md2 : md, vk.data(), Fk.data(), hist, v2.data()); ++mixes;
                    if (repDump) {
                        std::vector<float> r{float(n)};
                        for (const double* q : std::initializer_list<const double*>{p, &g.r.v[(n - 1) * m], &g.r.v[n * m], (const double*)vk.data(), (const double*)Fk.data(), (const double*)dx.data(), &vlin[n * m]})
                            for (int a = 0; a < m; ++a) r.push_back(float(q[a]));
                        std::fwrite(r.data(), 4, r.size(), repDump); std::fflush(repDump);
                    }
                }
            } else {
                const auto c2 = C(v2.data(), std::max(1, safety - x - hintIt));
                it += int(c2.iters); ev += devs + int(c2.evals); conv = c2.conv;
            }
        }
        if (conv && pinToday) { const auto r = PT::resolve(e, safety, contTol); it += int(r.iters); ev += int(r.evals); conv = r.conv; }
        if (!conv) { ++fired; it += todayIt[n]; ev += todayEv[n]; }
        its[n] = it; evs[n] = ev;
    }
    PT::restore(e, saved);
    char nm[160]; std::snprintf(nm, sizeof nm, "%s at x=%d%s%s%s%s s%d g%g", md.name.c_str(), x, pinToday ? " pin" : "", cmp ? " cmp" : "", hint ? " hint" : "", again ? " rep" : "", safety, gateF);
    std::vector<int> a(its.begin() + 2, its.end());
    double mi = 0, me = 0; for (long long n = 2; n < N; ++n) { mi += its[n]; me += evs[n]; }
    std::sort(a.begin(), a.end());
    const auto Q = [&](double f) { return a[std::min(a.size() - 1, size_t(f * a.size()))]; };
    if (hint) say("%s: hint step on %lld samples\n", nm, hinted);
    say("%s: net used on %lld samples (%.2f%%), safety fired %lld (%.4f%%) | iterations mean %.3f p99 %d p99.9 %d p99.99 %d max %d | law evals mean %.2f\n",
        nm, used, 100.0 * used / N, fired, 100.0 * fired / N, mi / (N - 2), Q(0.99), Q(0.999), Q(0.9999), a.back(), me / (N - 2));
    blockStats((std::string(nm) + " iterations").c_str(), its);
    blockStats((std::string(nm) + " device evals").c_str(), evs);
    costDump(nm, {&its, &evs});
}

void analyse(EngineStep& e, int maxIter, double tol) {
    PT::setupSys(e, g.sys, std::vector<int>(g.sys.devs));  // Z as played: knob settings land after the first samples
    Sys& s = g.sys; const int m = s.m, nt = static_cast<int>(s.triO.size()); const long long N = g.recorded;
    sumf = std::fopen((g.out + ".summary.txt").c_str(), "w");
    say("ptable: %s K %d m %d triodes %d samples %lld (skipped %lld) other-engine calls %lld nonconverged %lld maxIter %d tol %.3g modeTol %.3g\n",
        g.block ? "whole-amp block" : "power half", s.K, m, nt, N, g.skip, g.other, g.nonconv, maxIter, tol, PT::modeTol(e));
    say("live control revision at the first recorded sample %lld, at the end %lld\n", g.rev0, PT::revision(e));
    say("ports:"); for (int r : s.ports) say(" %d", r); say("\ndevices:");
    for (int d : s.devs) say(" %d(kind %d base %d)", d, int(PT::dev(e, d).kind), PT::dev(e, d).portBase);
    say("\n");
    {
        std::vector<double> gap = g.stepGap; std::sort(gap.begin(), gap.end());
        if (!gap.empty()) say("engine step outside hook: p50 %.3f us p99 %.3f us\n", gap[gap.size() / 2] * 1e6, gap[gap.size() * 99 / 100] * 1e6);
    }
    mk.hard.assign(N, 0); mk.kink.assign(N, 0); mk.held.assign(N, 0);
    std::vector<double> i(m), J(size_t(m) * m), F(m);
    std::vector<float> engRes(N), Jall;
    std::vector<unsigned char> flags(N);
    long long pinNon0 = 0, kc[3] = {0, 0, 0};
    for (long long n = 0; n < N; ++n) {
        engRes[n] = float(PT::resid(s, &g.r.p[n * m], &g.r.v[n * m], &g.r.pins[n * nt], F.data(), i.data(), J.data()));
        unsigned char k = 0;
        for (int d : s.devs) {
            const RootDevice& dev = PT::dev(e, d);
            const double* v = &g.r.v[n * m];
            const int a = s.local(dev.portBase);
            const int sz = dev.kind == DeviceKind::Triode ? 2 : dev.numPorts;
            for (int r = 0; r < sz; ++r) for (int c = 0; c < sz; ++c) Jall.push_back(float(J[(a + r) * m + a + c]));
            if (dev.kind == DeviceKind::Pentode) {
                if (std::abs(v[a + 1]) < 1.0) k |= 1;
                if (i[a] < 1e-3) k |= 2;
                if (v[a] < 60.0) k |= 4;
            } else if (dev.kind == DeviceKind::Triode) {
                if (std::abs(v[a + 1]) < 1.0) k |= 1;
                if (i[a] < 2e-5) k |= 2;
            }
        }
        for (int t = 0; t < nt; ++t) pinNon0 += g.r.pins[n * nt + t] != 0;
        for (int b = 0; b < 3; ++b) kc[b] += (k >> b) & 1;
        mk.kink[n] = k != 0;
        mk.hard[n] = g.r.iters[n] >= 5;
        mk.held[n] = n >= N * 6 / 10;
        flags[n] = k | (mk.hard[n] << 3);
        mk.nh += mk.hard[n]; mk.nk += mk.kink[n]; mk.nhe += mk.held[n];
    }
    {
        std::vector<int> hist(16, 0); for (long long n = 0; n < N; ++n) ++hist[std::min<int>(15, g.r.iters[n])];
        say("engine iterations histogram 0..15:"); for (int x : hist) say(" %d", x); say("\n");
    }
    say("kink samples: grid-onset %lld cutoff-edge %lld knee %lld any %lld; hard (engine >= 5 iterations) %lld; triode pins != 0: %lld\n",
        kc[0], kc[1], kc[2], mk.nk, mk.nh, pinNon0);
    stats("engine own answer", 0, engRes);
    if (const char* dp = std::getenv("LWDF_PTABLE_DUMP")) dump(s, e, dp, std::vector<double>(Jall.begin(), Jall.end()), flags);
    // Sampled training data without audio: points around the first seconds of the trajectory, solved directly.
    if (const char* sp = std::getenv("LWDF_PTABLE_SAMPLED")) {
        const long long want = std::getenv("LWDF_PTABLE_SAMPLED_N") ? std::atoll(std::getenv("LWDF_PTABLE_SAMPLED_N")) : 100000;
        const long long from = std::min<long long>(N * 6 / 10, std::getenv("LWDF_PTABLE_SAMPLED_FROM") ? std::atoll(std::getenv("LWDF_PTABLE_SAMPLED_FROM")) : 144000);
        std::vector<double> mu(m, 0), sd(m, 0);
        for (long long n = 0; n < from; ++n) for (int a = 0; a < m; ++a) mu[a] += g.r.p[n * m + a] / from;
        for (long long n = 0; n < from; ++n) for (int a = 0; a < m; ++a) sd[a] += std::pow(g.r.p[n * m + a] - mu[a], 2) / from;
        for (double& x : sd) x = std::sqrt(x);
        std::mt19937_64 rng(7); std::normal_distribution<double> nd(0, 1);
        std::vector<float> out; long long got = 0, failed = 0;
        std::vector<double> pq(m), vq(m), Jb;
        const auto t0 = clk::now();
        for (long long j = 0; j < want * 3 && got < want; ++j) {
            const long long n = 2 + static_cast<long long>(rng() % static_cast<unsigned long long>(from - 2));
            const int kind = static_cast<int>(j % 5);
            std::copy(&g.r.v[n * m], &g.r.v[n * m] + m, vq.begin());
            std::vector<unsigned char> pn(&g.r.pins[n * nt], &g.r.pins[n * nt] + nt);
            if (kind == 4) {  // kink-dense: move the controlling voltages, p = v + Z f(v) is exact without a solve
                for (int d : s.devs) {
                    const RootDevice& dev = PT::dev(e, d); const int a = s.local(dev.portBase);
                    vq[a] += 5.0 * nd(rng);
                    vq[a + 1] += 2.0 * nd(rng);
                }
                PT::laws(s, vq.data(), pn.data(), i.data(), nullptr);
                PT::repin(s, vq.data(), i.data(), pn.data());
                PT::laws(s, vq.data(), pn.data(), i.data(), nullptr);
                for (int a = 0; a < m; ++a) { double x = vq[a]; for (int b = 0; b < m; ++b) x += s.Z[a * m + b] * i[b]; pq[a] = x; }
            } else {
                for (int a = 0; a < m; ++a) {
                    const double x = g.r.p[n * m + a];
                    pq[a] = kind == 0 ? x : kind == 1 ? x + 0.02 * sd[a] * nd(rng) : kind == 2 ? x + 0.1 * sd[a] * nd(rng) : mu[a] + 1.25 * (x - mu[a]);
                }
                if (!PT::solve(s, pq.data(), vq.data(), pn.data(), 1e-9)) { ++failed; continue; }
            }
            PT::resid(s, pq.data(), vq.data(), pn.data(), F.data(), i.data(), J.data());
            for (double x : pq) out.push_back(float(x));
            for (double x : vq) out.push_back(float(x));
            const auto blocks = [&](const double* Jm) {
                for (int d : s.devs) {
                    const RootDevice& dev = PT::dev(e, d); const int a = s.local(dev.portBase), sz = dev.kind == DeviceKind::Triode ? 2 : dev.numPorts;
                    for (int r = 0; r < sz; ++r) for (int c = 0; c < sz; ++c) out.push_back(float(Jm[(a + r) * m + a + c]));
                }
            };
            blocks(J.data());
            for (int a = 0; a < m; ++a) out.push_back(float(g.r.p[(n - 1) * m + a]));
            for (int a = 0; a < m; ++a) out.push_back(float(g.r.v[(n - 1) * m + a]));
            for (int a = 0; a < m; ++a) out.push_back(float(g.r.v[(n - 2) * m + a]));
            PT::laws(s, &g.r.v[(n - 1) * m], &g.r.pins[(n - 1) * nt], i.data(), J.data());
            blocks(J.data());
            ++got;
        }
        say("sampled data: %lld points (%lld failed) from the first %lld samples in %.2f s\n", got, failed, from, secs(t0));
        if (FILE* f = std::fopen(sp, "wb")) {
            int jn = 0; std::vector<int> ds, dz;
            for (int d : s.devs) { const RootDevice& dev = PT::dev(e, d); ds.push_back(s.local(dev.portBase)); dz.push_back(dev.kind == DeviceKind::Triode ? 2 : dev.numPorts); jn += dz.back() * dz.back(); }
            const int hdr[5] = {0x50544232, m, int(ds.size()), jn, int(got)};
            std::fwrite(hdr, 4, 5, f); std::fwrite(ds.data(), 4, ds.size(), f); std::fwrite(dz.data(), 4, dz.size(), f);
            std::fwrite(s.Z.data(), 8, size_t(m) * m, f); std::fwrite(out.data(), 4, out.size(), f);
            std::fclose(f);
        }
    }
    spectrum(s, N);
    if (g.block) return;

    contEngine = &e; contMaxIter = maxIter; contTol = tol;
    // previous-sample answer (what a cache or extrapolation without a model gives) as the floor estimator
    const bool lean = std::getenv("LWDF_PTABLE_LEAN") != nullptr;  // only today's start, the linearised one and the nets
    if (lean) armK = 0;
    if (!lean) runArm("previous solution", [&](long long n, double* v) { std::copy(&g.r.v[(n ? n - 1 : 0) * m], &g.r.v[(n ? n - 1 : 0) * m] + m, v); return true; });
    std::vector<double> vlin(N * m);  // v_prev + (I + Z J_prev)^-1 (p - p_prev): one linear solve from the last answer
    {
        std::vector<double> M, d(m);
        for (long long n = 0; n < N; ++n) {
            const long long pn = n ? n - 1 : 0;
            PT::laws(s, &g.r.v[pn * m], &g.r.pins[pn * nt], i.data(), J.data());
            PT::jacM(s, J.data(), M);
            for (int a = 0; a < m; ++a) d[a] = g.r.p[n * m + a] - g.r.p[pn * m + a];
            luSolve(m, M, d.data());
            for (int a = 0; a < m; ++a) vlin[n * m + a] = g.r.v[pn * m + a] + d[a];
        }
    }
    std::vector<std::vector<float>> linRes;
    {   // today's solver per sample, in order, on the recorded states
        double its = 0, evs = 0, dmax = 0; std::vector<int> pi, pe;
        PT::replica(e, maxIter, tol, N, g.r.vocK, g.r.vvK, g.r.iiK, g.r.pinsK, its, evs, dmax, &pi, &pe);
        todayIt.assign(N, 0); todayEv.assign(N, 0);
        for (size_t j = 0; j < pi.size(); ++j) { todayIt[j + 2] = pi[j]; todayEv[j + 2] = pe[j]; }
        say("today's solver, all samples:\n");
        blockStats("today iterations", todayIt);
        blockStats("today device evals", todayEv);
        costDump("today", {&todayIt, &todayEv});
    }
    armStartLU = 1;
    std::vector<unsigned char> linFired(N, 0);
    firedAt8 = &linFired;
    runArm("linearised start", [&](long long n, double* v) { std::copy(&vlin[n * m], &vlin[n * m] + m, v); return true; }, 3, &linRes);
    firedAt8 = nullptr;
    armK = lean ? 0 : 3;
    // The residual at the linearised start below which two plain steps always finished, on this run.
    double gateT = HUGE_VAL;
    {
        std::vector<std::pair<float, float>> r2(N);
        for (long long n = 0; n < N; ++n) r2[n] = {linRes[0][n], linRes[2][n]};
        std::sort(r2.begin(), r2.end());
        for (const auto& [r0, rr] : r2) if (rr > kTol) { gateT = r0; break; }
        long long below = 0; for (long long n = 0; n < N; ++n) below += linRes[0][n] < gateT;
        say("best-of-two gate: linearised residual below %.4g V finishes in 2 plain steps on every sample (%.2f%% of samples)\n", gateT, 100.0 * below / N);
    }
    std::vector<double> sprev(N * m);  // sqrt of the previous answer's currents, and its conduction pattern
    for (long long n = 0; n < N; ++n) {
        const long long pn = n ? n - 1 : 0;
        PT::laws(s, &g.r.v[pn * m], &g.r.pins[pn * nt], i.data(), nullptr);
        for (int a = 0; a < m; ++a) sprev[n * m + a] = std::sqrt(std::max(0.0, i[a]));
    }
    if (!lean) runArm("linear extrapolation", [&](long long n, double* v) {
        for (int a = 0; a < m; ++a) v[a] = n > 1 ? 2 * g.r.v[(n - 1) * m + a] - g.r.v[(n - 2) * m + a] : g.r.v[a];
        return true; });
    std::vector<Model> models;
    if (const char* list = std::getenv("LWDF_PTABLE_MODELS")) {
        std::string all = list; size_t at = 0;
        while (at <= all.size()) {
            const size_t sp = std::min(all.find(',', at), all.size());
            Model md;
            if (sp > at && md.load(all.substr(at, sp - at).c_str())) models.push_back(md);
            else if (sp > at) say("model %s: load failed\n", all.substr(at, sp - at).c_str());
            at = sp + 1;
        }
    }
    std::vector<std::vector<double>> ests(models.size()), dVs(models.size());
    std::vector<double> thr(m, 0.0);  // per port: the current that moves the solution by the tolerance
    for (int c = 0; c < m; ++c) { double z = 0; for (int r = 0; r < m; ++r) z = std::max(z, std::abs(s.Z[r * m + c])); thr[c] = kTol / std::max(z, 1e-30); }
    std::vector<double> hats;  // last two-headed model's sqrt-currents per sample
    if (const char* tr = std::getenv("LWDF_PTABLE_TRAIN2")) {  // <seconds>:<out file>, fine-tunes the first two-headed model
        const char* colon = std::strchr(tr, ':');
        for (size_t j = 0; j < models.size() && colon; ++j)
            if (models[j].addprev == 5) { models.push_back(trainThroughNewton(models[j], vlin, std::atof(tr), colon + 1)); break; }
    }
    for (auto& md : models) {
        md.reset();
        long long switched = 0;
        std::vector<double>& est = ests[&md - models.data()];
        std::vector<double>& dV = dVs[&md - models.data()];
        est.assign(N * m, 0.0);
        if (md.addprev == 5) { dV.assign(N, 0.0); hats.assign(N * m, 0.0); }
        for (long long n = 0; n < N; ++n) {
            const long long pn = n ? n - 1 : 0;
            md.step(&g.r.p[n * m], &g.r.p[pn * m], &g.r.v[pn * m], &g.r.v[(n > 1 ? n - 2 : 0) * m], &vlin[n * m], m, &est[n * m],
                    &sprev[n * m], s.Z.data());
            if (md.addprev == 5) { dV[n] = md.lastD; std::copy(md.lastS.begin(), md.lastS.end(), &hats[n * m]); }
            if (md.hybrid && md.addprev == 4) {  // the net's start only where its conduction pattern differs from the last answer's
                bool same = true;
                for (int a = 0; a < m; ++a) same &= (md.lastS[a] > 0.0) == (sprev[n * m + a] > 1e-4);
                if (same) std::copy(&vlin[n * m], &vlin[n * m] + m, &est[n * m]);
                else ++switched;
            }
        }
        if (md.hybrid) say("%s: net start on %lld of %lld samples (pattern change predicted), linearised elsewhere\n", md.name.c_str(), switched, N);
        char nm[96]; std::snprintf(nm, sizeof nm, "%s", md.name.c_str());
        if (md.addprev >= 4) {  // region pattern at a current that moves the solution by more than the tolerance
            md.reset();
            long long match = 0, change = 0;
            std::vector<unsigned char> prevPat(m, 0), pat(m);
            std::vector<double> vv(m);
            for (long long n = 0; n < N; ++n) {
                const long long pn = n ? n - 1 : 0;
                md.step(&g.r.p[n * m], &g.r.p[pn * m], &g.r.v[pn * m], &g.r.v[(n > 1 ? n - 2 : 0) * m], &vlin[n * m], m, vv.data(), &sprev[n * m], s.Z.data());
                PT::laws(s, &g.r.v[n * m], &g.r.pins[n * nt], i.data(), nullptr);
                bool ok = true, ch = false;
                for (int a = 0; a < m; ++a) { pat[a] = i[a] > thr[a]; ok &= pat[a] == (md.lastS[a] * md.lastS[a] > thr[a]); ch |= n && pat[a] != prevPat[a]; }
                match += ok; change += ch; prevPat = pat;
            }
            say("%s: region pattern at the tolerance current (thresholds", nm);
            for (double t : thr) say(" %.2g", t);
            say(" A): net matches %.3f%% of samples, the true pattern changes on %.3f%%\n", 100.0 * match / N, 100.0 * change / N);
        }
        armStartLU = md.addprev == 5;
        if (!lean || std::getenv("LWDF_PTABLE_COSTS")) runArm(nm, [&](long long n, double* v) { std::copy(&est[n * m], &est[n * m] + m, v); return true; });
        if (!md.hybrid) {  // the net as a second candidate start: consulted only where the linearised start's residual is high
            long long asked = 0, won = 0;
            armExtra.assign(N, 0);
            std::string bn = md.name + " best-of-two";
            armStartLU = 1;
            runArm(bn.c_str(), [&](long long n, double* v) {
                std::copy(&vlin[n * m], &vlin[n * m] + m, v);
                if (linRes[0][n] < gateT) return true;
                ++asked; armExtra[n] = int(s.devs.size());
                const double rn = PT::resid(s, &g.r.p[n * m], &est[n * m], &g.r.pins[n * nt], F.data(), i.data(), nullptr);
                if (rn < linRes[0][n]) { ++won; std::copy(&est[n * m], &est[n * m] + m, v); }
                return true; });
            armExtra.clear();
            say("%s: net consulted on %lld samples (%.2f%%), its start won on %lld; extra cost there: net + one residual\n", bn.c_str(), asked, 100.0 * asked / N, won);
        }
        if (md.addprev == 5) {
            // (b) confidence: head V's start where the heads agree (v_hat against p - Z i_hat, free), else the linearised one;
            // the second variant adds i_hat against the laws at v_hat (one evaluation, wasted only where it rejects).
            std::vector<double> dI(N, 0.0), sv(N);
            for (long long n = 0; n < N; ++n) {
                PT::laws(s, &est[n * m], &g.r.pins[n * nt], i.data(), nullptr);
                for (int a = 0; a < m; ++a) dI[n] = std::max(dI[n], std::abs(std::sqrt(std::max(0.0, i[a])) - hats[n * m + a]) / md.sdI[a]);
            }
            const char* fr = std::getenv("LWDF_PTABLE_CONF");
            std::string fl = fr ? fr : "0.25,0.5,0.75,1";
            for (int variant = 0; variant < 2; ++variant) {
                for (long long n = 0; n < N; ++n) sv[n] = variant ? std::max(dV[n], dI[n]) : dV[n];
                std::vector<double> so(sv); std::sort(so.begin(), so.end());
                for (size_t at = 0; at < fl.size();) {
                    const size_t c = std::min(fl.find(',', at), fl.size());
                    const double q = std::atof(fl.substr(at, c - at).c_str()); at = c + 1;
                    const double t = so[std::min<size_t>(N - 1, size_t(q * N))];
                    armExtra.assign(N, 0);
                    if (variant) for (long long n = 0; n < N; ++n) armExtra[n] = sv[n] > t ? int(s.devs.size()) : 0;
                    char an[160]; std::snprintf(an, sizeof an, "%s confidence %s q%.2f (t %.3g)", nm, variant ? "V+I" : "V", q, t);
                    runArm(an, [&](long long n, double* v) { std::copy(&(sv[n] <= t ? est : vlin)[n * m], &(sv[n] <= t ? est : vlin)[n * m] + m, v); return true; });
                }
            }
            // (c) regime hint: where head I and the laws at the linearised start disagree on a tube conducting, one plain step
            // with that tube on the predicted side (conducting: the previous answer's linearisation; cut off: zero current).
            armExtra.assign(N, 0); armExtraIt.assign(N, 0);
            long long hinted = 0;
            char an[160]; std::snprintf(an, sizeof an, "%s regime hint", nm);
            runArm(an, [&](long long n, double* v) {
                std::copy(&vlin[n * m], &vlin[n * m] + m, v);
                if (n < 1) return true;
                if (hintStep(e, n, &hats[n * m], thr, v)) { ++hinted; armExtra[n] = int(s.devs.size()); armExtraIt[n] = 1; }
                return true; });
            say("%s: hint step taken on %lld samples (%.2f%%)\n", an, hinted, 100.0 * hinted / N);
            armExtra.clear(); armExtraIt.clear();
        }
        say("%-26s %lld MACs %lld activations %lld weights (%.1f kB float32)\n", nm, md.macs, md.acts, md.weights, md.weights * 4 / 1024.0);
    }

    if (const char* p = std::getenv("LWDF_PTABLE_ITERDUMP")) iterDump(e, vlin, p);
    if (const char* p = std::getenv("LWDF_PTABLE_ITERDUMP8")) iterDump8(e, vlin, p);
    if (const char* list = std::getenv("LWDF_PTABLE_ITERNETS")) {  // comma list of iterate-input models, each scored at x = 1, 2, 3
        std::string all = list;
        for (size_t at = 0; at < all.size();) {
            const size_t c = std::min(all.find(',', at), all.size());
            Model md;
            if (md.load(all.substr(at, c - at).c_str()))
                for (int x = 1; x <= (std::getenv("LWDF_PTABLE_ITERXMAX") ? std::atoi(std::getenv("LWDF_PTABLE_ITERXMAX")) : 3); ++x) for (int cmp = 0; cmp <= (std::getenv("LWDF_PTABLE_ITERCMP") != nullptr); ++cmp)
                    for (int hint = 0; hint <= (md.addprev == 5 && md.fit); ++hint) {
                        if (md.fit && md.layers[0].nin != g.sys.m * (2 * x + 2 + (md.addprev == 6) + md.fdv)) continue;  // a fit model serves only its own x
                        const int safety = std::getenv("LWDF_PTABLE_ITERSAFE") ? std::atoi(std::getenv("LWDF_PTABLE_ITERSAFE")) : 8;
                        if (const char* gl = std::getenv("LWDF_PTABLE_ITERGATE")) {  // the net only where |F(v_x)| > each threshold (V)
                            if (!cmp && !hint) for (const char* q = gl; q && *q; q = std::strchr(q, ',') ? std::strchr(q, ',') + 1 : nullptr)
                                iterArm(e, md, x, vlin, thr, false, false, safety, std::atof(q));
                        } else for (int again = 0; again <= (md.addprev == 6 && std::getenv("LWDF_PTABLE_ITERREP")); ++again)
                            iterArm(e, md, x, vlin, thr, cmp, hint, safety, 0, again);
                    }
            at = c + 1;
        }
    }
    std::vector<FreeGate> gates = freeGates(e, models, ests, vlin, linRes[2], linFired);
    if (!std::getenv("LWDF_PTABLE_NOTIME")) timeSchemes(e, maxIter, tol, models, dVs, sprev, linRes[0], gateT, gates);
    // timing on this machine, same process
    {
        const long long T = std::min<long long>(N, 200000);
        std::vector<double> v(m); double sink = 0;
        const auto per = [&](const char* what, const std::function<void(long long)>& fn) {
            const auto t0 = clk::now();
            for (long long n = 0; n < T; ++n) fn(n);
            say("time %-30s %.3f us/sample\n", what, secs(t0) / T * 1e6);
        };
        for (auto& md : models) {
            md.reset();
            per(md.name.c_str(), [&](long long n) { const long long pn = n ? n - 1 : 0; md.step(&g.r.p[n * m], &g.r.p[pn * m], &g.r.v[pn * m], &g.r.v[(n > 1 ? n - 2 : 0) * m], &vlin[n * m], m, v.data(), &sprev[n * m], s.Z.data()); sink += v[0]; });
        }
        per("linearised start (laws+J, LU)", [&](long long n) {
            std::vector<double> M, d(m);
            const long long pn = n ? n - 1 : 0;
            PT::laws(s, &g.r.v[pn * m], &g.r.pins[pn * nt], i.data(), J.data());
            PT::jacM(s, J.data(), M);
            for (int a = 0; a < m; ++a) d[a] = g.r.p[n * m + a] - g.r.p[pn * m + a];
            luSolve(m, M, d.data()); sink += d[0]; });
        per("laws+J at a point", [&](long long n) { PT::laws(s, &g.r.v[n * m], &g.r.pins[n * nt], i.data(), J.data()); sink += i[0]; });
        per("one Newton step (LU + laws+J)", [&](long long n) {
            std::copy(&g.r.v[n * m], &g.r.v[n * m] + m, v.begin());
            PT::resid(s, &g.r.p[n * m], v.data(), &g.r.pins[n * nt], F.data(), i.data(), J.data());
            PT::newtonStep(s, &g.r.p[n * m], v.data(), &g.r.pins[n * nt], F.data(), i.data(), J.data()); sink += v[0]; });
        per("verify: laws + residual", [&](long long n) { sink += PT::resid(s, &g.r.p[n * m], &g.r.v[n * m], &g.r.pins[n * nt], F.data(), i.data(), nullptr); });
        double its = 0, evs = 0, dmax = 0;
        std::vector<int> pi, pe;
        const double tsum = PT::replica(e, maxIter, tol, N, g.r.vocK, g.r.vvK, g.r.iiK, g.r.pinsK, its, evs, dmax, &pi, &pe);
        std::sort(pi.begin(), pi.end()); std::sort(pe.begin(), pe.end());
        say("today's joint Newton on all %zu samples: iterations p99 %d p99.99 %d max %d | device evals p99 %d p99.99 %d max %d\n", pi.size(),
            pi[size_t(0.99 * pi.size())], pi[size_t(0.9999 * pi.size())], pi.back(), pe[size_t(0.99 * pe.size())], pe[size_t(0.9999 * pe.size())], pe.back());
        say("time %-30s %.3f us/sample (%.3f iterations, %.2f device evals per sample, max |v - engine| %.3g V)\n",
            "today's joint Newton replica", tsum / (N - 2) * 1e6, its / (N - 2), evs / (N - 2), dmax);
        if (sink == 1.2345) say("!");
    }
}
}  // namespace

namespace wdf {
void PTableTap::hook(EngineStep& e, int maxIter, double tol) {
    if (g.done || e.nPent_ < 2) return;
    const auto entry = clk::now();
    if (!g.eng) {
        g.eng = &e;
        std::vector<int> devs;
        if (g.block)
            for (const auto& b : e.newtonBlocks_) {
                bool pent = false;
                for (int d : b.devices) pent |= PT::dev(e, d).kind == DeviceKind::Pentode;
                if (pent) devs = b.devices;
            }
        if (devs.empty()) for (int d = 0; d < int(e.rootDevices_.size()); ++d) devs.push_back(d);
        setupSys(e, g.sys, devs);
        std::fprintf(stderr, "ptable: engine K %d, block m %d, %zu devices\n", e.K_, g.sys.m, devs.size());
    }
    if (&e != g.eng) {  // an engine that only warmed up (plan screening) went first: follow the one that plays
        if (++g.other > 4 * g.calls + 1000 && g.recorded == 0) { g.eng = nullptr; g.calls = g.other = 0; g.stepGap.clear(); }
        return;
    }
    ++g.calls;
    if (g.calls > g.skip) g.stepGap.push_back(std::chrono::duration<double>(entry - g.lastExit).count());
    if (g.calls <= g.skip) { g.lastExit = clk::now(); return; }
    Sys& s = g.sys; const int m = s.m, K = e.K_;
    if (!e.lastConverged_) ++g.nonconv;
    if (g.rev0 < 0) g.rev0 = e.liveControlRevision();
    for (int a = 0; a < m; ++a) {
        double x = e.vOc_[s.ports[a]];
        for (int j = 0; j < K; ++j)
            if (s.local(j) < 0) x -= e.Z_[static_cast<size_t>(s.ports[a]) * K + j] * e.ii_[j];
        g.r.p.push_back(x); g.r.v.push_back(e.vv_[s.ports[a]]);
    }
    for (int o : s.triO) g.r.pins.push_back(e.triodeDomainPin_[o]);
    g.r.iters.push_back(static_cast<unsigned char>(std::min<long long>(255, e.newtonIters_)));
    if (!g.block) {
        g.r.vocK.insert(g.r.vocK.end(), e.vOc_.begin(), e.vOc_.end());
        g.r.vvK.insert(g.r.vvK.end(), e.vv_.begin(), e.vv_.end());
        g.r.iiK.insert(g.r.iiK.end(), e.ii_.begin(), e.ii_.end());
        g.r.pinsK.insert(g.r.pinsK.end(), e.triodeDomainPin_.begin(), e.triodeDomainPin_.end());
    }
    ++g.recorded;
    if (g.recorded == g.N) {
        g.done = true;
        analyse(e, maxIter, tol);
        if (sumf) std::fclose(sumf);
        sumf = nullptr;
        std::fprintf(stderr, "ptable: analysis done\n");
        std::fflush(stderr);
        std::_Exit(0);
    }
    g.lastExit = clk::now();
}
}  // namespace wdf

namespace {
struct Install {
    Install() {
        const char* path = std::getenv("LWDF_PTABLE");
        if (!path) return;
        g.out = path;
        g.block = std::getenv("LWDF_PTABLE_BLOCK") != nullptr;
        if (const char* v = std::getenv("LWDF_PTABLE_SKIP")) g.skip = std::atoll(v);
        if (const char* v = std::getenv("LWDF_PTABLE_N")) g.N = std::atoll(v);
        wdf::gStepSolvedHook = wdf::PTableTap::hook;
    }
} install;
}  // namespace

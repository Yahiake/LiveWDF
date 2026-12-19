// Diag only (diag/driver-elimination-replay): offline replay of the power block's Newton on the states the
// block solver visited. LWDF_ELIM_REPLAY=<csv> installs a hook on solveRootBlocks; for every first-pass solve of
// the block that holds the pentode pair it replays from the same start state:
//   A  the block as today (a copy of solveBlockNewton's loop, checked against the real counters),
//   B  the driver triode eliminated: closed-form solveTriode inside every trial, its implicit derivative folded
//      into Zeff = Z_RR - Z_Rd G Z_dR, G = (I + J_d Z_dd)^-1 J_d; then the original block residual reconstructed,
//   C  the floor: the rest of the block with the driver's currents fixed at the real solution.
//   D  the standalone power amp's joint Newton (a copy of solveRootsNewtonPass, predicted seed, first trial with
//      Jacobian, pentode plate projection; no first-step accept, its engine has one block) on C's problem,
//   E  the same joint Newton on the whole block with the driver inside (A's problem).
// Device evaluations are split by cause: fresh iterate, duplicate Jacobian re-evaluation, first line trial,
// backtracked trials, plate projection, final evaluation.
#include "wdf/solver/PentodePlatePair.h"
// One CSV row per 128 samples; a summary and per-operation timings (relative weights only) at exit.
#include "wdf/solver/RootBlockSolve.h"

#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>

namespace {
using namespace wdf;
using namespace wdf::solver;

struct Count {
    long long iters = 0, evals = 0, drvEvals = 0, cf = 0, lu = 0, luN3 = 0, back = 0, trials = 0, rejected = 0,
              flips = 0, gridTrans = 0, limits = 0, fails = 0, near = 0, verifyEvals = 0, verifyFails = 0,
              verifyNear = 0, nonconv = 0, multiFlip = 0;
    double maxDv = 0.0, maxF = 0.0, ns = 0.0;
    long long cause[6] = {0, 0, 0, 0, 0, 0};
    void add(const Count& o) {
        for (int k = 0; k < 6; ++k) cause[k] += o.cause[k];
        iters += o.iters; evals += o.evals; drvEvals += o.drvEvals; cf += o.cf; lu += o.lu; luN3 += o.luN3;
        back += o.back; trials += o.trials; rejected += o.rejected; flips += o.flips; gridTrans += o.gridTrans;
        limits += o.limits; fails += o.fails; near += o.near; verifyEvals += o.verifyEvals;
        verifyFails += o.verifyFails; verifyNear += o.verifyNear; nonconv += o.nonconv; multiFlip += o.multiFlip;
        maxDv = std::max(maxDv, o.maxDv); maxF = std::max(maxF, o.maxF); ns += o.ns;
    }
};

struct State {
    FILE* out = nullptr;
    const void* engine = nullptr;
    int drv = -1;
    std::vector<int> devs, rest;
    std::vector<double> vv0, ii0, base;
    std::vector<unsigned char> pin0;
    long long it0 = 0, ev0 = 0, fb0 = 0, samples = 0;
    long long realIters = 0, realEvals = 0, realFails = 0, fallbacks = 0, mismatch = 0, sumDiffA = 0;
    Count blk[5], tot[5];
    const BlockSolveContext* ctx = nullptr;
    double tol = -1.0, modeTol = -1.0;
} g;
// SLO-like engines switch between views (static and lag partition); each power block gets its own state and csv.
std::map<std::vector<int>, State> parked;
std::string outBase;
const void* engine0 = nullptr;

void header(FILE* f) {
    std::fprintf(f, "block,real_iters,real_evals,real_fails,fallbacks");
    for (const char* a : {"A", "B", "C", "D", "E"})
        for (const char* k : {"iters", "evals", "drvJ", "cf", "lu", "luN3", "back", "trials", "rej", "flips", "gridTr",
                              "fails", "near", "verifyEvals", "verifyFails", "verifyNear", "multiFlip", "maxDv", "maxF", "ns"})
            std::fprintf(f, ",%s_%s", a, k);
    std::fprintf(f, ",mismatchA\n");
}

struct Arm {
    BlockSolveContext& c;
    const std::vector<int>& devs;  // Newton devices
    int drv;                       // eliminated driver (-1: none)
    bool frozen;                   // driver currents fixed from `fixedI`
    const std::vector<double>& fixedI;
    std::vector<unsigned char> pin;
    int K, n = 0;
    std::vector<int> ports, rows, dAct;
    std::vector<double> V, I, J, F, Vold, Dv, M, rhs, Zeff, Jl, Il, GZ, Vs, Is, Js, Fs;
    Count cnt;
    int drvPin = -1;
    bool drvGrid = false;
    int flipsThisSolve = 0;
    double voc[3] = {0, 0, 0};

    Arm(BlockSolveContext& ctx, const std::vector<int>& d, int driver, bool fz, const std::vector<double>& fixed)
        : c(ctx), devs(d), drv(driver), frozen(fz), fixedI(fixed), pin(g.pin0), K(ctx.K) {
        for (int di : devs) {
            const RootDevice& dev = c.rootDevices[di];
            for (int rr = 0; rr < activePortCount(dev); ++rr)
                ports.push_back(activePort(dev, rr));
            for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r)
                rows.push_back(r);
        }
        if (drv >= 0)
            for (int rr = 0; rr < activePortCount(c.rootDevices[drv]); ++rr)
                dAct.push_back(activePort(c.rootDevices[drv], rr));
        n = static_cast<int>(ports.size());
        V.assign(K, 0.0); I.assign(K, 0.0); J.assign(static_cast<size_t>(K) * K, 0.0); F.assign(K, 0.0);
        Vold.assign(K, 0.0); Dv.assign(K, 0.0); M.assign(static_cast<size_t>(n) * n, 0.0); rhs.assign(n, 0.0);
        Zeff.assign(static_cast<size_t>(K) * n, 0.0);
        Jl.assign(static_cast<size_t>(K) * K, 0.0); Il.assign(K, 0.0); GZ.assign(static_cast<size_t>(2) * n, 0.0);
        Vs.assign(K, 0.0); Is.assign(K, 0.0); Js.assign(static_cast<size_t>(K) * K, 0.0); Fs.assign(K, 0.0);
        for (int r : rows)
            for (int j = 0; j < n; ++j)
                Zeff[static_cast<size_t>(r) * n + j] = c.Z[static_cast<size_t>(r) * K + ports[j]];
    }
    double z(int r, int col) const { return c.Z[static_cast<size_t>(r) * K + col]; }
    double zuse(int r, int j) const { return Zeff[static_cast<size_t>(r) * n + j]; }

    // The driver's currents from the closed form at the current rest currents; with `jac`, also G into Zeff.
    void driverCF(bool jac) {
        const RootDevice& dev = c.rootDevices[drv];
        const int o = dev.portBase;
        const TriodeModel& m = c.comp.of<TriodeDevice>()[dev.compIndex].model;
        for (int k = 0; k < 3; ++k) {
            double v = g.base[o + k];
            for (int col : ports)
                v -= z(o + k, col) * I[col];
            voc[k] = v;
        }
        double ip = 0.0, ig = 0.0;
        const unsigned char p = m.gridConducts ? RootClosedForms::solveTriode(m, voc[0], voc[2], c.Z.data(), o, K, ip, ig)
                                               : RootClosedForms::solvePlate(m, voc[0], z(o, o), voc[2], z(o + 2, o), ip);
        ++cnt.cf;
        if (drvPin >= 0 && p != drvPin) { ++cnt.flips; ++flipsThisSolve; }
        if (drvPin >= 0 && (ig > 0.0) != drvGrid) ++cnt.gridTrans;
        drvPin = p; drvGrid = ig > 0.0;
        pin[o] = p;
        I[o] = ip; I[o + 1] = 0.0; I[o + 2] = ig;
        for (int k = 0; k < 3; ++k)
            V[o + k] = voc[k] - z(o + k, o) * ip - z(o + k, o + 2) * ig;
        if (!jac)
            return;
        // J_d at the closed-form point (one law evaluation), then G = (I + J_d Z_dd)^-1 J_d.
        long long ev = 0;
        RootResidual::currentsForDevice(dev, c.comp, c.ctrlResValues.data(), c.pentodes.data(), c.bjts.data(),
            c.opAmps.data(), c.opAmpVp.data(), c.opAmpAlpha.data(), c.opAmpMaxDv.data(), c.staticMode, pin.data(),
            c.Z.data(), K, V.data(), Il.data(), Jl.data(), ev);
        ++cnt.drvEvals;
        const int d = static_cast<int>(dAct.size());
        double A[4] = {0, 0, 0, 0}, Jdd[4] = {0, 0, 0, 0};
        for (int a = 0; a < d; ++a)
            for (int b = 0; b < d; ++b)
                Jdd[a * d + b] = Jl[static_cast<size_t>(dAct[a]) * K + dAct[b]];
        for (int a = 0; a < d; ++a)
            for (int b = 0; b < d; ++b) {
                double s = a == b ? 1.0 : 0.0;
                for (int k = 0; k < d; ++k)
                    s += Jdd[a * d + k] * z(dAct[k], dAct[b]);
                A[a * d + b] = s;
            }
        double Gm[4];
        if (d == 1) {
            Gm[0] = Jdd[0] / A[0];
        } else {
            const double det = A[0] * A[3] - A[1] * A[2];
            const double inv[4] = {A[3] / det, -A[1] / det, -A[2] / det, A[0] / det};
            for (int a = 0; a < 2; ++a)
                for (int b = 0; b < 2; ++b)
                    Gm[a * 2 + b] = inv[a * 2] * Jdd[b] + inv[a * 2 + 1] * Jdd[2 + b];
        }
        // Zeff = Z_RR - Z_Rd G Z_dR
        for (int a = 0; a < d; ++a)
            for (int j = 0; j < n; ++j) {
                double s = 0.0;
                for (int b = 0; b < d; ++b)
                    s += Gm[a * d + b] * z(dAct[b], ports[j]);
                GZ[static_cast<size_t>(a) * n + j] = s;
            }
        for (int r : rows)
            for (int j = 0; j < n; ++j) {
                double s = z(r, ports[j]);
                for (int a = 0; a < d; ++a)
                    s -= z(r, dAct[a]) * GZ[static_cast<size_t>(a) * n + j];
                Zeff[static_cast<size_t>(r) * n + j] = s;
            }
    }

    void ev(int cause, bool jac) {
        const long long e0 = cnt.evals;
        evalAll(jac);
        cnt.cause[cause] += cnt.evals - e0;
    }
    void evalAll(bool jac) {
        for (int di : devs)
            RootResidual::currentsForDevice(c.rootDevices[di], c.comp, c.ctrlResValues.data(), c.pentodes.data(),
                c.bjts.data(), c.opAmps.data(), c.opAmpVp.data(), c.opAmpAlpha.data(), c.opAmpMaxDv.data(),
                c.staticMode, pin.data(), c.Z.data(), K, V.data(), I.data(), jac ? J.data() : nullptr, cnt.evals);
        if (drv >= 0 && !frozen)
            driverCF(jac);
    }
    double residual() {
        double mx = 0.0;
        for (int r : rows) {
            double f = V[r] - g.base[r];
            for (int col : ports)
                f += z(r, col) * I[col];
            if (drv >= 0)
                for (int col : dAct)
                    f += z(r, col) * (frozen ? fixedI[col] : I[col]);
            F[r] = f;
            mx = std::max(mx, std::abs(f));
        }
        return mx;
    }
    void limiters() {
        auto mine = [&](int port) {
            for (int di : devs) {
                const auto& dev = c.rootDevices[di];
                if (port >= dev.portBase && port < dev.portBase + dev.numPorts) return true;
            }
            return false;
        };
        for (const auto& gl : c.gridJunctionLimiters)
            if (mine(gl.port)) {
                bool lim = false;
                V[gl.port] = gl.limitGrid(Vold[gl.port], V[gl.port], lim);
                cnt.limits += lim;
            }
        for (const auto& jl : c.junctionLimiters)
            if (mine(jl.port)) {
                bool lim = false;
                V[jl.port] = jl.negate ? -jl.model->limit(-Vold[jl.port], -V[jl.port], lim)
                                       : jl.model->limit(Vold[jl.port], V[jl.port], lim);
                cnt.limits += lim;
            }
    }

    // solveBlockNewton<false>, !relaxed, no op-amp, n >= 3; returns 0 converged/landed, 1 near miss, 2 failed.
    int solve(int maxIter, double tol, bool pushPull) {
        const auto& p = c.policy;
        for (int r : rows) V[r] = std::isfinite(g.vv0[r]) ? g.vv0[r] : 0.0;
        const double effTol = std::max(tol, 1e-9);
        const double landTol = p.blockLanding > 0.0 ? p.blockLanding : std::max(std::min(tol, c.modeTol), 1e-9);
        bool landing = false, converged = false;
        for (int col : ports) I[col] = std::isfinite(g.ii0[col]) ? g.ii0[col] : 0.0;
        if (drv >= 0 && !frozen) driverCF(false);
        if (residual() < landTol) return 0;
        bool curValid = false, luValid = false;
        int fullDescent = 0, luReuse = 0;
        double maxF = 0.0, prevF = 0.0;
        int piv[64];
        const int localMax = std::min(maxIter, pushPull ? p.pushPullSteps : 24);
        for (int it = 0; it < localMax; ++it) {
            if (it >= (pushPull ? p.pushPullStall : 24) && fullDescent < 2) break;
            ++cnt.iters;
            if (!curValid) {
                ev(0, true);
                maxF = residual();
                if (maxF < landTol) { converged = true; break; }
                landing = maxF < effTol;
            }
            curValid = false;
            const double kappa = prevF > 1e-15 ? maxF / prevF : 1.0;
            const bool canReuse = luValid && (landing || (luReuse < 2 && kappa < 0.4 && maxF < 0.05));
            auto rhsFill = [&](bool assemble) {
                if (assemble) std::fill(M.begin(), M.end(), 0.0);
                int row = 0;
                for (int di : devs) {
                    const RootDevice& dev = c.rootDevices[di];
                    const int o = dev.portBase;
                    for (int rr = 0; rr < activePortCount(dev); ++rr, ++row) {
                        const int rp = activePort(dev, rr);
                        double rh = 0.0;
                        for (int q = o; q < o + dev.numPorts; ++q) {
                            const double jq = J[static_cast<size_t>(rp) * K + q];
                            if (jq == 0.0) continue;
                            if (assemble)
                                for (int j = 0; j < n; ++j) M[static_cast<size_t>(row) * n + j] += jq * zuse(q, j);
                            rh -= jq * F[q];
                        }
                        if (assemble) M[static_cast<size_t>(row) * n + row] += 1.0;
                        rhs[row] = rh;
                    }
                }
            };
            if (canReuse) {
                rhsFill(false);
                detail::solveLUData(M.data(), piv, rhs.data(), n);
                ++cnt.back; ++luReuse;
            } else {
                if (it > 0) ev(1, true);  // the second evaluation at the accepted line point, as today
                rhsFill(true);
                if (!detail::factorLUData(M.data(), piv, n)) return 2;
                ++cnt.lu; cnt.luN3 += static_cast<long long>(n) * n * n;
                luValid = true; luReuse = 0;
                detail::solveLUData(M.data(), piv, rhs.data(), n);
                ++cnt.back;
            }
            auto correction = [&](bool trial) {
                double norm = 0.0, step = 0.0;
                for (int r : rows) {
                    double d = -F[r];
                    for (int j = 0; j < n; ++j) d -= zuse(r, j) * rhs[j];
                    if (trial) { norm += d * d; step += Dv[r] * Dv[r]; } else Dv[r] = d;
                }
                return norm < step;
            };
            correction(false);
            double scale = 1.0;
            for (int r : rows) {
                const double d = Dv[r], lim = d >= 0.0 ? c.stepUp[r] : c.stepDown[r], mag = std::abs(d);
                if (mag > 0.0 && mag * scale > lim) scale = lim / mag;
            }
            if (scale < 1.0) { ++cnt.limits; for (int r : rows) Dv[r] *= scale; }
            if (landing) {
                for (int di : devs) {
                    const RootDevice& dev = c.rootDevices[di];
                    for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r)
                        for (int q = dev.portBase; q < dev.portBase + dev.numPorts; ++q)
                            I[r] += J[static_cast<size_t>(r) * K + q] * Dv[q];
                    for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r) V[r] += Dv[r];
                }
                converged = true;
                break;
            }
            for (int r : rows) Vold[r] = V[r];
            const double baseF = maxF;
            double stepSize = 1.0, ft = 0.0;
            for (int h = 0; h < 4; ++h) {
                for (int r : rows) V[r] = Vold[r] + stepSize * Dv[r];
                limiters();
                ev(h > 0 ? 3 : 2, false);
                ++cnt.trials; cnt.rejected += h > 0;
                ft = residual();
                if (ft <= baseF || h == 3) break;
                if (pushPull && n == 14) {
                    rhsFill(false);
                    detail::solveLUData(M.data(), piv, rhs.data(), n);
                    ++cnt.back;
                    if (correction(true)) break;
                }
                stepSize *= 0.5;
            }
            fullDescent = stepSize == 1.0 && scale == 1.0 && ft < baseF ? fullDescent + 1 : 0;
            double maxStep = 0.0, maxV = 0.0;
            for (int r : rows) { maxStep = std::max(maxStep, std::abs(V[r] - Vold[r])); maxV = std::max(maxV, std::abs(V[r])); }
            if (ft > baseF) luValid = false;
            prevF = baseF; maxF = ft;
            if (maxF < landTol) { converged = true; break; }
            landing = maxF < effTol;
            if (it > 0 && maxStep < 1e-11 * std::max(1.0, maxV)) break;
            curValid = true;
        }
        if (converged || landing) return 0;
        return maxF < p.blockNearMiss ? 1 : 2;
    }

    // The pentode pair's plates projected onto their exact pair law (RootNewton::projectPentodePlates on the rows).
    double project(bool jac, double initialNorm) {
        int l = -1, r = -1;
        for (int di : devs)
            if (c.rootDevices[di].kind == DeviceKind::Pentode) (l < 0 ? l : r) = c.rootDevices[di].portBase;
        if (r < 0 || std::max(std::abs(F[l]), std::abs(F[r])) < .05) return initialNorm;
        const RootDevice* left = nullptr; const RootDevice* right = nullptr;
        for (int di : devs) {
            const RootDevice& d = c.rootDevices[di];
            if (d.portBase == l) left = &d;
            if (d.portBase == r) right = &d;
        }
        const auto& m1 = c.pentodes[left->compIndex]; const auto& m2 = c.pentodes[right->compIndex];
        DerkDPlate law1, law2;
        if (!law1.at(m1, V.data() + l, I[l + 2]) || !law2.at(m2, V.data() + r, I[r + 2])) return initialNorm;
        const double drive1 = V[l] - F[l] + z(l, l) * I[l] + z(l, r) * I[r];
        const double drive2 = V[r] - F[r] + z(r, l) * I[l] + z(r, r) * I[r];
        double p1, p2;
        if (!solvePentodePlatePair(law1, law2, drive1, drive2, z(l, l), z(r, r), z(l, r), p1, p2)) return initialNorm;
        const auto screenDelta = [&](int port, double plate, const DerkDPlate& law, const ReefmanPentode& m) {
            return (plate >= 0. || m.quadric ? law.screenBase * m.split().screenShare(std::max(plate, 0.)) : 0.) - I[port + 2];
        };
        const double dI1 = law1.current(p1) - I[l], dI2 = law2.current(p2) - I[r];
        const double dS1 = screenDelta(l, p1, law1, m1.reefman), dS2 = screenDelta(r, p2, law2, m2.reefman);
        for (int j : rows) {
            const double dv = j == l ? p1 - V[l] : (j == r ? p2 - V[r] : 0.);
            const double pr = F[j] + dv + z(j, l) * dI1 + z(j, r) * dI2 + z(j, l + 2) * dS1 + z(j, r + 2) * dS2;
            if (!(std::abs(pr) <= initialNorm)) return initialNorm;
        }
        V[l] = p1; V[r] = p2;
        const long long e0 = cnt.evals;
        for (const RootDevice* d : {left, right})
            RootResidual::currentsForDevice(*d, c.comp, c.ctrlResValues.data(), c.pentodes.data(), c.bjts.data(),
                c.opAmps.data(), c.opAmpVp.data(), c.opAmpAlpha.data(), c.opAmpMaxDv.data(), c.staticMode, pin.data(),
                c.Z.data(), K, V.data(), I.data(), jac ? J.data() : nullptr, cnt.evals);
        cnt.cause[4] += cnt.evals - e0;
        return residual();
    }

    // RootNewton::solveRootsNewtonPass with the extrapolated seed, as the power amp alone runs it; 0 reached, 2 not.
    int solveJoint(int maxIter, double tol, const NewtonContext& nc, bool predicted) {
        const bool poweredPreview = c.powerTubes && !c.staticMode;
        for (int r : rows)
            V[r] = predicted ? nc.vvPrev[r] + std::clamp(nc.vvPrev[r] - nc.vvPrev2[r], -nc.predDown[r], nc.predUp[r])
                             : nc.vvPrev[r];
        for (const auto& gl : c.gridJunctionLimiters)
            for (int r : rows)
                if (r == gl.port) { bool lim = false; V[r] = gl.limitGrid(nc.vvPrev[r], V[r], lim); }
        const double modeTol = c.modeTol;
        // Only the devices' own Jacobian blocks are live; copy those, not the K x K scratch.
        const auto copyJ = [&](std::vector<double>& dst, const std::vector<double>& src) {
            for (int di : devs) {
                const RootDevice& dev = c.rootDevices[di];
                for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r)
                    std::copy_n(src.data() + static_cast<size_t>(r) * K + dev.portBase, dev.numPorts,
                                dst.data() + static_cast<size_t>(r) * K + dev.portBase);
            }
        };
        bool curValid = false;
        double base = 0.0;
        for (int it = 0; it < maxIter; ++it) {
            ++cnt.iters;
            if (!curValid) { ev(0, true); base = residual(); curValid = true; }
            const bool landing = poweredPreview && base < tol && base >= modeTol;
            if (base < tol && !landing) return 0;
            std::fill(M.begin(), M.end(), 0.0);
            int row = 0;
            for (int di : devs) {
                const RootDevice& dev = c.rootDevices[di];
                const int o = dev.portBase;
                for (int rr = 0; rr < activePortCount(dev); ++rr, ++row) {
                    const int rp = activePort(dev, rr);
                    double rh = 0.0;
                    for (int q = o; q < o + dev.numPorts; ++q) {
                        const double jq = J[static_cast<size_t>(rp) * K + q];
                        if (jq == 0.0) continue;
                        for (int j = 0; j < n; ++j) M[static_cast<size_t>(row) * n + j] += jq * zuse(q, j);
                        rh -= jq * F[q];
                    }
                    M[static_cast<size_t>(row) * n + row] += 1.0;
                    rhs[row] = rh;
                }
            }
            ++cnt.lu; cnt.luN3 += static_cast<long long>(n) * n * n; ++cnt.back;
            if (!detail::solveData(M.data(), rhs.data(), n)) break;
            for (int r : rows) {
                double d = -F[r];
                for (int j = 0; j < n; ++j) d -= zuse(r, j) * rhs[j];
                Dv[r] = d;
            }
            double scale = 1.0;
            for (int r : rows) {
                const double d = Dv[r], lim = d >= 0.0 ? c.stepUp[r] : c.stepDown[r], mag = std::abs(d);
                if (mag * scale > lim) scale = lim / mag;
            }
            if (scale < 1.0) { ++cnt.limits; for (int r : rows) Dv[r] *= scale; }
            if (landing && std::all_of(rows.begin(), rows.end(), [&](int r) { return std::abs(Dv[r]) <= 1e-2; })) {
                for (int di : devs) {
                    const RootDevice& dev = c.rootDevices[di];
                    for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r)
                        for (int q = dev.portBase; q < dev.portBase + dev.numPorts; ++q)
                            I[r] += J[static_cast<size_t>(r) * K + q] * Dv[q];
                }
                for (int r : rows) V[r] += Dv[r];
                return 0;
            }
            for (int r : rows) { Vs[r] = V[r]; Is[r] = I[r]; Fs[r] = F[r]; }
            copyJ(Js, J);
            double step = 1.0, ft = 0.0;
            bool stepHasJ = false;
            int h = 0;
            for (; h < 4; ++h) {
                ++cnt.trials; cnt.rejected += h > 0;
                for (int r : rows) { V[r] = Vs[r] + step * Dv[r]; Vold[r] = Vs[r]; }
                limiters();
                for (int r : rows) I[r] = Is[r];
                ev(h > 0 ? 3 : 2, h == 0);
                stepHasJ = h == 0;
                ft = residual();
                if (ft >= base || h > 0) ft = project(stepHasJ, ft);
                if (ft <= base || h + 1 == 4) break;
                step *= .5;
            }
            double maxDelta = 0.0, maxV = 0.0;
            for (int r : rows) { maxDelta = std::max(maxDelta, std::abs(V[r] - Vs[r])); maxV = std::max(maxV, std::abs(V[r])); }
            if (!stepHasJ) copyJ(J, Js);
            curValid = stepHasJ;
            base = ft;
            if (base < tol && !(poweredPreview && base >= modeTol)) return 0;
            if (it > 0 && maxDelta < 1e-13 * std::max(1.0, maxV)) break;
        }
        if (!curValid) { ev(5, true); base = residual(); }
        return base < tol ? 0 : 2;
    }

    // B only: the original block's residual at the reconstructed point, every law evaluated there.
    double verifyOriginal(const std::vector<int>& allDevs) {
        std::vector<double> Iv(K, 0.0);
        long long ev = 0;
        for (int di : allDevs)
            RootResidual::currentsForDevice(c.rootDevices[di], c.comp, c.ctrlResValues.data(), c.pentodes.data(),
                c.bjts.data(), c.opAmps.data(), c.opAmpVp.data(), c.opAmpAlpha.data(), c.opAmpMaxDv.data(),
                c.staticMode, pin.data(), c.Z.data(), K, V.data(), Iv.data(), nullptr, ev);
        cnt.verifyEvals += ev;
        double mx = 0.0;
        for (int di : allDevs) {
            const RootDevice& dev = c.rootDevices[di];
            for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r) {
                double f = V[r] - g.base[r];
                for (int dj : allDevs) {
                    const RootDevice& d2 = c.rootDevices[dj];
                    for (int rr = 0; rr < activePortCount(d2); ++rr) {
                        const int col = activePort(d2, rr);
                        f += z(r, col) * Iv[col];
                    }
                }
                mx = std::max(mx, std::abs(f));
            }
        }
        return mx;
    }
};

bool isPowerBlock(const NewtonBlock& block, const BlockSolveContext& c) {
    int pent = 0, tri = 0;
    for (int d : block.devices) {
        pent += c.rootDevices[d].kind == DeviceKind::Pentode;
        tri += c.rootDevices[d].kind == DeviceKind::Triode;
    }
    return pent == 2 && tri >= 1;
}

void flushBlock() {
    if (!g.out) return;
    std::fprintf(g.out, "%lld,%lld,%lld,%lld,%lld", g.samples / 128, g.realIters, g.realEvals, g.realFails, g.fallbacks);
    for (auto& b : g.blk)
        std::fprintf(g.out, ",%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%.3g,%.3g,%.0f",
                     b.iters, b.evals, b.drvEvals, b.cf, b.lu, b.luN3, b.back, b.trials, b.rejected, b.flips,
                     b.gridTrans, b.fails, b.near, b.verifyEvals, b.verifyFails, b.verifyNear, b.multiFlip, b.maxDv, b.maxF, b.ns);
    std::fprintf(g.out, ",%lld\n", g.mismatch);
    for (int a = 0; a < 5; ++a) { g.tot[a].add(g.blk[a]); g.blk[a] = Count{}; }
    g.realIters = g.realEvals = g.realFails = g.fallbacks = g.mismatch = 0;
}

void hook(int phase, const BlockView& view, int b, int s, int maxIter, double tol, BlockSolveContext& c,
          const NewtonContext& nc, bool ok) {
    const NewtonBlock& block = (*view.blocks)[static_cast<size_t>(b)];
    if (!isPowerBlock(block, c)) return;
    if (!engine0) engine0 = &c.Z;
    if (&c.Z != engine0) return;
    if (g.engine && block.devices != g.devs) {
        State old = std::move(g);
        g = std::move(parked[block.devices]);
        parked.erase(block.devices);
        parked[old.devs] = std::move(old);
    }
    if (!g.engine) {
        g.engine = &c.Z;
        g.out = std::fopen((outBase + "." + std::to_string(block.ports.size()) + "p").c_str(), "w");
        header(g.out);
        g.ctx = &c;
        g.devs = block.devices;
        double best = 1e300;
        const char* force = std::getenv("LWDF_ELIM_DEV");
        for (int d : block.devices) {
            const RootDevice& dev = c.rootDevices[d];
            std::fprintf(stderr, "elim: dev %d kind %d portBase %d ports %d active %d", d, static_cast<int>(dev.kind),
                         dev.portBase, dev.numPorts, activePortCount(dev));
            if (dev.kind != DeviceKind::Triode) { std::fputc('\n', stderr); continue; }
            double coupling = 0.0;
            for (int e : block.devices)
                if (c.rootDevices[e].kind == DeviceKind::Pentode)
                    for (int rr = 0; rr < 3; ++rr)
                        for (int k : {0, 2})
                            coupling = std::max({coupling,
                                std::abs(c.Z[static_cast<size_t>(dev.portBase + k) * c.K + c.rootDevices[e].portBase + rr]),
                                std::abs(c.Z[static_cast<size_t>(c.rootDevices[e].portBase + rr) * c.K + dev.portBase + k])});
            std::fprintf(stderr, " |Z| to pentodes %.4g\n", coupling);
            if (force ? d == std::atoi(force) : coupling < best) { best = coupling; g.drv = d; }
        }
        for (int d : block.devices) if (d != g.drv) g.rest.push_back(d);
        std::fprintf(stderr, "elim: K=%d block n=%zu driver dev %d (port %d), view.count %d pos %d tol %.3g modeTol %.3g landing %.3g\n", c.K,
                     block.ports.size(), g.drv, c.rootDevices[g.drv].portBase, view.count, s, tol, c.modeTol, c.policy.blockLanding);
    }
    if (phase == 0) {
        if (tol != g.tol || c.modeTol != g.modeTol) {
            g.tol = tol; g.modeTol = c.modeTol;
            std::fprintf(stderr, "elim: n=%zu from sample %lld tol %.3g modeTol %.3g landing %.3g\n", block.ports.size(),
                         g.samples, tol, c.modeTol, c.policy.blockLanding);
        }
        g.vv0 = c.vv; g.ii0 = c.ii; g.pin0 = c.triodeDomainPin;
        g.base.assign(c.K, 0.0);
        int local = 0;
        for (int di : block.devices) {
            const RootDevice& dev = c.rootDevices[di];
            for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r, ++local)
                g.base[r] = RootClosedForms::foldPort(view, block, local, r, s, c.Z.data(), c.vOc.data(), c.ii.data(), c.K);
        }
        g.it0 = c.newtonIters; g.ev0 = c.deviceEvals;
        g.fallbacks += c.blockFallbacks - g.fb0; g.fb0 = c.blockFallbacks;
        return;
    }
    const long long realIt = c.newtonIters - g.it0, realEv = c.deviceEvals - g.ev0;
    g.realIters += realIt; g.realEvals += realEv; g.realFails += !ok;
    const bool pushPull = c.powerTubes && view.count > 1;
    const std::vector<double> none;
    Arm A(c, g.devs, -1, false, none);
    using clk = std::chrono::steady_clock;
    const auto since = [](clk::time_point t) { return std::chrono::duration<double, std::nano>(clk::now() - t).count(); };
    auto t0 = clk::now();
    const int ra = A.solve(maxIter, tol, pushPull);
    A.cnt.ns = since(t0);
    A.cnt.fails += ra == 2; A.cnt.near += ra == 1;
    if (A.cnt.iters != realIt || A.cnt.evals != realEv) {
        if (++g.mismatch, std::getenv("LWDF_ELIM_DEBUG") && g.samples < 5) {
            double db = 0.0;
            for (int r : A.rows) db = std::max(db, std::abs(c.blockBase[r] - g.base[r]));
            std::fprintf(stderr, "elim debug: sample %lld real it %lld ev %lld ok %d | A it %lld ev %lld r %d dv %.3g | base diff %.3g tol %.3g\n",
                         g.samples, realIt, realEv, ok, A.cnt.iters, A.cnt.evals, ra, A.cnt.maxDv, db, tol);
        }
    }
    Arm B(c, g.rest, g.drv, false, none);
    t0 = clk::now();
    const int rb = B.solve(maxIter, tol, pushPull);
    B.cnt.ns = since(t0);
    B.cnt.fails += rb == 2; B.cnt.near += rb == 1; B.cnt.multiFlip += B.flipsThisSolve > 1;
    std::vector<int> all = g.rest; all.push_back(g.drv);
    if (rb != 2) {
        B.driverCF(false);
        const double vf = B.verifyOriginal(all);
        B.cnt.maxF = vf;
        B.cnt.verifyFails += vf > std::max(tol, 1e-9);
        B.cnt.verifyNear += vf > std::max(tol, 1e-9) && vf <= c.policy.rootNearMiss;
        for (int di : all) {
            const RootDevice& dev = c.rootDevices[di];
            for (int r = dev.portBase; r < dev.portBase + dev.numPorts; ++r)
                B.cnt.maxDv = std::max(B.cnt.maxDv, std::abs(B.V[r] - c.vv[r]));
        }
    } else {
        ++B.cnt.nonconv;
    }
    Arm C(c, g.rest, g.drv, true, c.ii);
    t0 = clk::now();
    const int rc = C.solve(maxIter, tol, pushPull);
    C.cnt.ns = since(t0);
    C.cnt.fails += rc == 2; C.cnt.near += rc == 1; C.cnt.cf += 1;
    for (int r : A.rows) A.cnt.maxDv = std::max(A.cnt.maxDv, std::abs(A.V[r] - c.vv[r]));
    // A missed first pass gets the second pass from the last solution, as solveRootsNewton does (counted in `near`).
    const auto joint = [&](const std::vector<int>& devs, int drv, bool fz) {
        Arm X(c, devs, drv, fz, c.ii);
        auto t = clk::now();
        const int r1 = X.solveJoint(maxIter, tol, nc, true);
        X.cnt.ns = since(t);
        if (r1 == 2) {
            Arm Y(c, devs, drv, fz, c.ii);
            t = clk::now();
            const int r2 = Y.solveJoint(maxIter, tol, nc, false);
            Y.cnt.ns = since(t);
            X.cnt.add(Y.cnt);
            X.cnt.near += 1;
            X.cnt.fails += r2 == 2;
            X.V = Y.V;
        }
        return X;
    };
    Arm D = joint(g.rest, g.drv, true);
    D.cnt.cf += 1;
    Arm E = joint(g.devs, -1, false);
    for (int r : D.rows) D.cnt.maxDv = std::max(D.cnt.maxDv, std::abs(D.V[r] - c.vv[r]));
    for (int r : E.rows) E.cnt.maxDv = std::max(E.cnt.maxDv, std::abs(E.V[r] - c.vv[r]));
    g.blk[0].add(A.cnt); g.blk[1].add(B.cnt); g.blk[2].add(C.cnt); g.blk[3].add(D.cnt); g.blk[4].add(E.cnt);
    if (++g.samples % 128 == 0) flushBlock();
}

// Relative per-operation cost on this machine: one law evaluation of each kind, the closed form, LU of n.
void weights() {
    const BlockSolveContext& c = *g.ctx;
    using clk = std::chrono::steady_clock;
    std::vector<double> V = g.vv0, I(c.K, 0.0), J(static_cast<size_t>(c.K) * c.K, 0.0);
    long long ev = 0;
    volatile double sink = 0.0;
    auto time = [&](auto&& f) {
        const int N = 200000;
        const auto t0 = clk::now();
        for (int i = 0; i < N; ++i) f(i);
        return std::chrono::duration<double, std::nano>(clk::now() - t0).count() / N;
    };
    for (int d : g.devs) {
        const RootDevice& dev = c.rootDevices[d];
        const double tJ = time([&](int i) { V[dev.portBase] += 1e-12 * (i & 1);
            RootResidual::currentsForDevice(dev, c.comp, c.ctrlResValues.data(), c.pentodes.data(), c.bjts.data(),
                c.opAmps.data(), c.opAmpVp.data(), c.opAmpAlpha.data(), c.opAmpMaxDv.data(), c.staticMode,
                g.pin0.data(), c.Z.data(), c.K, V.data(), I.data(), J.data(), ev); sink = sink + I[dev.portBase]; });
        const double t0 = time([&](int i) { V[dev.portBase] += 1e-12 * (i & 1);
            RootResidual::currentsForDevice(dev, c.comp, c.ctrlResValues.data(), c.pentodes.data(), c.bjts.data(),
                c.opAmps.data(), c.opAmpVp.data(), c.opAmpAlpha.data(), c.opAmpMaxDv.data(), c.staticMode,
                g.pin0.data(), c.Z.data(), c.K, V.data(), I.data(), nullptr, ev); sink = sink + I[dev.portBase]; });
        std::fprintf(stderr, "weight: dev %d kind %d eval %.1f ns, with J %.1f ns\n", d, static_cast<int>(dev.kind), t0, tJ);
    }
    const RootDevice& dd = c.rootDevices[g.drv];
    const TriodeModel& m = c.comp.of<TriodeDevice>()[dd.compIndex].model;
    const double tcf = time([&](int i) { double ip, ig;
        RootClosedForms::solveTriode(m, 200.0 + 1e-3 * (i & 7), -1.0 + 0.3 * (i & 7), c.Z.data(), dd.portBase, c.K, ip, ig);
        sink = sink + ip + ig; });
    std::fprintf(stderr, "weight: closed form %.1f ns\n", tcf);
    for (int n : {10, 12, 14, 16}) {
        std::vector<double> M0(static_cast<size_t>(n) * n), M(M0.size()), r(n, 1.0);
        for (int i = 0; i < n * n; ++i) M0[i] = (i % (n + 1) == 0 ? 3.0 : 0.1 * ((i * 7) % 5 - 2));
        int piv[64];
        const double t = time([&](int) { M = M0; detail::factorLUData(M.data(), piv, n); detail::solveLUData(M.data(), piv, r.data(), n); sink = sink + r[0]; });
        std::fprintf(stderr, "weight: LU+solve n=%d %.1f ns\n", n, t);
    }
}

void report();
void finish() {
    if (!g.engine) return;
    report();
    for (auto& [k, st] : parked) { g = std::move(st); report(); }
    if (std::getenv("LWDF_ELIM_WEIGHTS")) weights();
}

void report() {
    std::fprintf(stderr, "elim: block n=%zu devices", g.base.empty() ? 0 : g.devs.size());
    for (int d : g.devs) std::fprintf(stderr, " %d", d);
    std::fputc('\n', stderr);
    if (g.samples % 128) flushBlock();
    std::fclose(g.out);
    g.out = nullptr;
    const char* names[5] = {"A today", "B elim", "C floor", "D joint10", "E joint12"};
    const double S = static_cast<double>(std::max<long long>(g.samples, 1));
    std::fprintf(stderr, "elim: samples %lld\n", g.samples);
    for (int a = 0; a < 5; ++a) {
        const Count& t = g.tot[a];
        std::fprintf(stderr, "elim %s evals by cause per sample: iterate %.3f duplicateJ %.3f trial0 %.3f backtrack %.3f "
                     "projection %.3f final %.3f\n", names[a], t.cause[0] / S, t.cause[1] / S, t.cause[2] / S,
                     t.cause[3] / S, t.cause[4] / S, t.cause[5] / S);
        std::fprintf(stderr, "elim %s per sample: iters %.3f evals %.3f drvJ %.3f cf %.3f lu %.3f back %.3f trials %.3f rej %.4f "
                     "flips %.4f gridTr %.4f fails %lld near %lld nonconv %lld verifyFail %lld verifyNear %lld multiFlip %lld "
                     "verifyEvals %.3f maxDv %.3g maxF %.3g ns %.0f\n", names[a], t.iters / S, t.evals / S, t.drvEvals / S, t.cf / S,
                     t.lu / S, t.back / S, t.trials / S, t.rejected / S, t.flips / S, t.gridTrans / S, t.fails, t.near,
                     t.nonconv, t.verifyFails, t.verifyNear, t.multiFlip, t.verifyEvals / S, t.maxDv, t.maxF, t.ns / S);
    }
}

struct Install {
    Install() {
        const char* path = std::getenv("LWDF_ELIM_REPLAY");
        if (!path) return;
        outBase = path;
        gBlockReplayHook = hook;
        std::atexit(finish);
    }
} install;
}  // namespace

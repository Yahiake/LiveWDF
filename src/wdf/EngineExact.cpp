#include "wdf/EngineStep.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>

// An instrument's switching section stepped exactly, mode by mode, as MiSTer-Discrete v2 steps its relaxation
// oscillators (circuitsim/mna.py `_zoh`), extended to any number of mode switches inside the sample.
//
// Every device in the section is piecewise linear: an op-amp follows its pole, slews at its rate or sits on a rail;
// a diode is the maximum of its off line and two tangents; a BJT keeps its tangent while that tangent holds. Within
// one mode the section is then the linear ODE ds/dt = A s + b in its capacitor voltages and op-amp poles, which the
// network's own transfer gives exactly: the capacitor's trapezoid port (a, T/2C) is only a parametrisation of a
// voltage source. Each mode keeps e^{A h} and its input integral for h = T/2^k, so the state reaches any time on a
// 2^-20 grid of the sample exactly, and a mode switch is located on that grid by bisection of the switching function
// along the exact trajectory. A sample costs one exact segment per switch plus one.
namespace wdf {

namespace {

constexpr int kLevels = 20;      // switch times resolve to T / 2^20
constexpr int kChunkLevel = 4;   // switching functions are checked every T / 16
constexpr int kMaxEvents = 16;   // one full reset of the test VCO inside a sample is 10 switches
constexpr int kAlgSlots = 8, kDynSlots = 32;
constexpr double kDiodeTangentAmps[] = {1e-3, 1e-2};

enum AmpMode : int { Follow, SlewUp, SlewDown, RailHigh, RailLow };

// Gauss-Jordan inverse with partial pivoting; `m` is destroyed.
bool invert(double* m, double* inv, int n) {
    std::fill(inv, inv + n * n, 0.0);
    for (int i = 0; i < n; ++i)
        inv[i * n + i] = 1.0;
    for (int c = 0; c < n; ++c) {
        int p = c;
        for (int r = c + 1; r < n; ++r)
            if (std::abs(m[r * n + c]) > std::abs(m[p * n + c]))
                p = r;
        if (!(std::abs(m[p * n + c]) > 0.0))
            return false;
        if (p != c)
            for (int k = 0; k < n; ++k) {
                std::swap(m[p * n + k], m[c * n + k]);
                std::swap(inv[p * n + k], inv[c * n + k]);
            }
        const double d = 1.0 / m[c * n + c];
        for (int k = 0; k < n; ++k) {
            m[c * n + k] *= d;
            inv[c * n + k] *= d;
        }
        for (int r = 0; r < n; ++r) {
            const double f = m[r * n + c];
            if (r == c || f == 0.0)
                continue;
            for (int k = 0; k < n; ++k) {
                m[r * n + k] -= f * m[c * n + k];
                inv[r * n + k] -= f * inv[c * n + k];
            }
        }
    }
    return true;
}

void multiply(const double* a, const double* b, double* out, int n) {
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < n; ++j) {
            double s = 0.0;
            for (int k = 0; k < n; ++k)
                s += a[i * n + k] * b[k * n + j];
            out[i * n + j] = s;
        }
}

}  // namespace

struct ExactSection {
    struct Diode {
        int port;
        int segs;
        double g[3], i0[3], bp[2];
    };
    // The network for one set of diode segments: unknowns w = [a; i] (capacitor waves, root currents) are
    // w = Ws s + w0, the root voltages v = Vs s + v0.
    struct Alg {
        std::uint64_t key = 0;
        long long gen = -1, stamp = -1, used = 0;
        std::vector<double> m, minv, ws, vs, gd, jd, w0, v0, e0;
    };
    struct Guard {
        int kind, index;  // 0: rate of amp `index`, 1: pole of amp `index`, 2: voltage of port `index`
        double sign, constant;
    };
    struct Dyn {
        std::uint64_t key = 0;
        long long gen = -1, stamp = -1, used = 0;
        std::vector<double> a, phi, gamma, b, g, gd;
        std::vector<Guard> guards;
    };

    int nc = 0, K = 0, nop = 0, n = 0, na = 0;
    std::vector<int> capPort, ampPort, latchAmp;
    std::vector<size_t> ampIndex, bjtDevs;
    std::vector<Diode> diodes;
    std::vector<double> ampG, ampI, ampHv, tanG, tanI;
    std::vector<double> pr, pc, xc, qr, qc;
    std::vector<Alg> algs;
    std::vector<Dyn> dyns;
    std::vector<int> ampMode, seg;
    long long revision = -1, gen = 0, sample = 0, clock = 0;
    bool ampReady = false, stale = true;
    // scratch
    std::vector<double> s, s1, s2, lo, capSaved, vTmp, iTmp, jTmp, aug, aug2, term, sq, cv, vb;
    std::vector<int> latchModes;

    std::uint64_t algKey() const noexcept {
        std::uint64_t k = 0;
        for (int d : seg)
            k = k * 4 + static_cast<std::uint64_t>(d);
        return k;
    }
    std::uint64_t dynKey() const noexcept {
        std::uint64_t k = algKey();
        for (int m : ampMode)
            k = k * 8 + static_cast<std::uint64_t>(m);
        return k;
    }

    double capVolts(const EngineStep& e, int k) const {
        const size_t j = static_cast<size_t>(capPort[static_cast<size_t>(k)]);
        return e.acrossPort(j, e.node_) + e.eoff_[j];
    }

    // The section's linear network maps: root open-circuit voltages and capacitor voltages against the capacitor
    // waves and root currents, read off the engine's own transfer.
    void probe(EngineStep& e) {
        std::copy(e.capState_.begin(), e.capState_.end(), capSaved.begin());
        std::fill(e.capState_.begin(), e.capState_.end(), 0.0);
        std::fill(e.ii_.begin(), e.ii_.end(), 0.0);
        const auto solve = [&] {
            e.assembleDrive();
            e.openCircuitVoltages(false);
            e.reconstructNodes(false);
        };
        solve();
        for (int r = 0; r < K; ++r)
            vb[static_cast<size_t>(r)] = e.vOc_[static_cast<size_t>(r)];
        for (int k = 0; k < nc; ++k)
            cv[static_cast<size_t>(k)] = capVolts(e, k);
        for (int c = 0; c < nc; ++c) {
            e.capState_[static_cast<size_t>(c)] = 1.0;
            solve();
            e.capState_[static_cast<size_t>(c)] = 0.0;
            for (int r = 0; r < K; ++r)
                pr[static_cast<size_t>(r * nc + c)] = e.vOc_[static_cast<size_t>(r)] - vb[static_cast<size_t>(r)];
            for (int k = 0; k < nc; ++k)
                pc[static_cast<size_t>(k * nc + c)] = capVolts(e, k) - cv[static_cast<size_t>(k)];
        }
        solve();
        for (int r = 0; r < K; ++r) {
            e.ii_[static_cast<size_t>(r)] = 1.0;
            e.reconstructNodes(false);
            e.ii_[static_cast<size_t>(r)] = 0.0;
            for (int k = 0; k < nc; ++k)
                xc[static_cast<size_t>(k * K + r)] = cv[static_cast<size_t>(k)] - capVolts(e, k);
        }
        std::copy(capSaved.begin(), capSaved.end(), e.capState_.begin());
        revision = e.linearRebuilds();
        ++gen;
    }

    // An op-amp's output port is linear in its port voltages and its pole: read both off the device law with the
    // pole held (alpha 0), at zero voltage.
    void prepareAmps(EngineStep& e) {
        std::fill(ampG.begin(), ampG.end(), 0.0);
        std::fill(ampI.begin(), ampI.end(), 0.0);
        std::fill(ampHv.begin(), ampHv.end(), 0.0);
        std::fill(vTmp.begin(), vTmp.end(), 0.0);
        for (int j = 0; j < nop; ++j) {
            const size_t ci = ampIndex[static_cast<size_t>(j)];
            const auto& dev = e.rootDevices_[static_cast<size_t>(std::find_if(e.rootDevices_.begin(), e.rootDevices_.end(),
                [&](const RootDevice& d) { return d.kind == DeviceKind::OpAmp && d.compIndex == ci; }) - e.rootDevices_.begin())];
            const double alpha = e.opAmpAlpha_[ci], vp = e.opAmpVp_[ci];
            e.opAmpAlpha_[ci] = 0.0;
            e.opAmpVp_[ci] = 0.0;
            e.currentsForDevice(dev, vTmp.data(), iTmp.data(), jTmp.data());
            const int o = dev.portBase;
            for (int r = o; r < o + 3; ++r) {
                ampI[static_cast<size_t>(r)] = iTmp[static_cast<size_t>(r)];
                for (int c = o; c < o + 3; ++c)
                    ampG[static_cast<size_t>(r * K + c)] = jTmp[static_cast<size_t>(r * K + c)];
            }
            e.opAmpVp_[ci] = 1.0;
            e.currentsForDevice(dev, vTmp.data(), iTmp.data(), nullptr);
            for (int r = o; r < o + 3; ++r)
                ampHv[static_cast<size_t>(r * nop + j)] = iTmp[static_cast<size_t>(r)] - ampI[static_cast<size_t>(r)];
            e.opAmpAlpha_[ci] = alpha;
            e.opAmpVp_[ci] = vp;
        }
        ampReady = true;
    }

    // A BJT's tangent at the last accepted root voltages.
    void tangents(EngineStep& e) {
        std::fill(tanG.begin(), tanG.end(), 0.0);
        std::fill(tanI.begin(), tanI.end(), 0.0);
        for (size_t d : bjtDevs) {
            const auto& dev = e.rootDevices_[d];
            e.currentsForDevice(dev, e.vvSafe_.data(), iTmp.data(), jTmp.data());
            const int o = dev.portBase;
            for (int r = o; r < o + 3; ++r) {
                double i0 = iTmp[static_cast<size_t>(r)];
                for (int c = o; c < o + 3; ++c) {
                    const double g = jTmp[static_cast<size_t>(r * K + c)];
                    tanG[static_cast<size_t>(r * K + c)] = g;
                    i0 -= g * e.vvSafe_[static_cast<size_t>(c)];
                }
                tanI[static_cast<size_t>(r)] = i0;
            }
        }
        stale = false;
        ++gen;
    }

    bool tangentsHold(EngineStep& e) {
        for (size_t d : bjtDevs) {
            const auto& dev = e.rootDevices_[d];
            e.currentsForDevice(dev, e.vv_.data(), iTmp.data(), nullptr);
            for (int r = dev.portBase; r < dev.portBase + 3; ++r) {
                const double i = iTmp[static_cast<size_t>(r)], model = e.ii_[static_cast<size_t>(r)];
                if (!(std::abs(i - model) <= 1e-6 * std::abs(i) + 1e-12))
                    return false;
            }
        }
        return true;
    }

    template <class Slot>
    int slotFor(std::vector<Slot>& slots, std::uint64_t key, bool& fresh) {
        int pick = 0;
        for (int k = 0; k < static_cast<int>(slots.size()); ++k) {
            auto& sl = slots[static_cast<size_t>(k)];
            if (sl.gen == gen && sl.key == key) {
                sl.used = ++clock;
                fresh = false;
                return k;
            }
            if (sl.used < slots[static_cast<size_t>(pick)].used)
                pick = k;
        }
        auto& sl = slots[static_cast<size_t>(pick)];
        sl.key = key;
        sl.gen = gen;
        sl.stamp = -1;
        sl.used = ++clock;
        fresh = true;
        return pick;
    }

    bool buildAlg(EngineStep& e, Alg& al) {
        auto& G = al.gd;
        for (int x = 0; x < K * K; ++x)
            G[static_cast<size_t>(x)] = ampG[static_cast<size_t>(x)] + tanG[static_cast<size_t>(x)];
        for (int r = 0; r < K; ++r)
            al.jd[static_cast<size_t>(r)] = ampI[static_cast<size_t>(r)] + tanI[static_cast<size_t>(r)];
        for (size_t d = 0; d < diodes.size(); ++d) {
            const auto& dd = diodes[d];
            const size_t p = static_cast<size_t>(dd.port), k = static_cast<size_t>(seg[d]);
            G[p * static_cast<size_t>(K) + p] += dd.g[k];
            al.jd[p] += dd.i0[k];
        }
        auto& M = al.m;
        std::fill(M.begin(), M.end(), 0.0);
        const double* Z = e.Z_.data();
        for (int r = 0; r < K; ++r) {
            for (int c = 0; c < K; ++c) {
                const double g = G[static_cast<size_t>(r * K + c)];
                if (g == 0.0)
                    continue;
                for (int k = 0; k < nc; ++k)
                    M[static_cast<size_t>(r * na + k)] -= g * pr[static_cast<size_t>(c * nc + k)];
                for (int m = 0; m < K; ++m)
                    M[static_cast<size_t>(r * na + nc + m)] += g * Z[c * K + m];
            }
            M[static_cast<size_t>(r * na + nc + r)] += 1.0;
        }
        for (int k = 0; k < nc; ++k) {
            for (int c = 0; c < nc; ++c)
                M[static_cast<size_t>((K + k) * na + c)] = pc[static_cast<size_t>(k * nc + c)];
            for (int m = 0; m < K; ++m)
                M[static_cast<size_t>((K + k) * na + nc + m)] = -xc[static_cast<size_t>(k * K + m)];
        }
        if (!invert(M.data(), al.minv.data(), na))
            return false;
        // Ws = Minv * Es: a capacitor voltage drives its own row, a pole drives the op-amp output rows.
        for (int u = 0; u < na; ++u) {
            const double* mi = al.minv.data() + u * na;
            for (int k = 0; k < nc; ++k)
                al.ws[static_cast<size_t>(u * n + k)] = mi[K + k];
            for (int j = 0; j < nop; ++j) {
                double v = 0.0;
                for (int r = 0; r < K; ++r)
                    v += mi[r] * ampHv[static_cast<size_t>(r * nop + j)];
                al.ws[static_cast<size_t>(u * n + nc + j)] = v;
            }
        }
        for (int r = 0; r < K; ++r)
            for (int x = 0; x < n; ++x) {
                double v = 0.0;
                for (int k = 0; k < nc; ++k)
                    v += pr[static_cast<size_t>(r * nc + k)] * al.ws[static_cast<size_t>(k * n + x)];
                for (int m = 0; m < K; ++m)
                    v -= Z[r * K + m] * al.ws[static_cast<size_t>((nc + m) * n + x)];
                al.vs[static_cast<size_t>(r * n + x)] = v;
            }
        return true;
    }

    void refreshAlg(EngineStep& e, Alg& al) {
        if (al.stamp == sample)
            return;
        al.stamp = sample;
        const double* Z = e.Z_.data();
        for (int r = 0; r < K; ++r) {
            double v = al.jd[static_cast<size_t>(r)];
            for (int c = 0; c < K; ++c)
                v += al.gd[static_cast<size_t>(r * K + c)] * qr[static_cast<size_t>(c)];
            al.e0[static_cast<size_t>(r)] = v;
        }
        for (int k = 0; k < nc; ++k)
            al.e0[static_cast<size_t>(K + k)] = -qc[static_cast<size_t>(k)];
        for (int u = 0; u < na; ++u) {
            double v = 0.0;
            for (int x = 0; x < na; ++x)
                v += al.minv[static_cast<size_t>(u * na + x)] * al.e0[static_cast<size_t>(x)];
            al.w0[static_cast<size_t>(u)] = v;
        }
        for (int r = 0; r < K; ++r) {
            double v = qr[static_cast<size_t>(r)];
            for (int k = 0; k < nc; ++k)
                v += pr[static_cast<size_t>(r * nc + k)] * al.w0[static_cast<size_t>(k)];
            for (int m = 0; m < K; ++m)
                v -= Z[r * K + m] * al.w0[static_cast<size_t>(nc + m)];
            al.v0[static_cast<size_t>(r)] = v;
        }
    }

    Alg* alg(EngineStep& e) {
        bool fresh = false;
        auto& al = algs[static_cast<size_t>(slotFor(algs, algKey(), fresh))];
        if (fresh && !buildAlg(e, al)) {
            al.gen = -1;
            return nullptr;
        }
        refreshAlg(e, al);
        return &al;
    }

    // The rate an op-amp's pole would follow, from the root voltages of state `x`.
    double rate(const EngineStep& e, const Alg& al, int j, const double* x) const {
        const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(j)]];
        const int o = ampPort[static_cast<size_t>(j)];
        double vd = al.v0[static_cast<size_t>(o + 1)] - al.v0[static_cast<size_t>(o + 2)];
        for (int c = 0; c < n; ++c)
            vd += (al.vs[static_cast<size_t>((o + 1) * n + c)] - al.vs[static_cast<size_t>((o + 2) * n + c)]) * x[c];
        return OpAmpEngineLaw::alpha(oa, 1.0) * (oa.openLoopGain * vd - x[nc + j]);
    }

    void buildDyn(EngineStep& e, Dyn& dy, const Alg& al) {
        const double twoOverT = 2.0 / e.T_;
        auto& A = dy.a;
        std::fill(A.begin(), A.end(), 0.0);
        for (int k = 0; k < nc; ++k) {
            for (int x = 0; x < n; ++x)
                A[static_cast<size_t>(k * n + x)] = -twoOverT * al.ws[static_cast<size_t>(k * n + x)];
            A[static_cast<size_t>(k * n + k)] += twoOverT;
        }
        dy.guards.clear();
        for (int j = 0; j < nop; ++j) {
            const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(j)]];
            const double sr = OpAmpEngineLaw::maxDv(oa, 1.0), hi = oa.railHigh(), lo = oa.railLow();
            if (ampMode[static_cast<size_t>(j)] == Follow) {
                const double wp = OpAmpEngineLaw::alpha(oa, 1.0), a0 = oa.openLoopGain;
                const int o = ampPort[static_cast<size_t>(j)];
                for (int x = 0; x < n; ++x)
                    A[static_cast<size_t>((nc + j) * n + x)] =
                        wp * a0 * (al.vs[static_cast<size_t>((o + 1) * n + x)] - al.vs[static_cast<size_t>((o + 2) * n + x)]);
                A[static_cast<size_t>((nc + j) * n + nc + j)] -= wp;
            }
            switch (ampMode[static_cast<size_t>(j)]) {
            case Follow:
                dy.guards.push_back({0, j, -1.0, sr});
                dy.guards.push_back({0, j, 1.0, sr});
                dy.guards.push_back({1, j, -1.0, hi});
                dy.guards.push_back({1, j, 1.0, -lo});
                break;
            case SlewUp:
                dy.guards.push_back({0, j, 1.0, -sr});
                dy.guards.push_back({1, j, -1.0, hi});
                break;
            case SlewDown:
                dy.guards.push_back({0, j, -1.0, -sr});
                dy.guards.push_back({1, j, 1.0, -lo});
                break;
            case RailHigh:
                dy.guards.push_back({0, j, 1.0, 0.0});
                break;
            default:
                dy.guards.push_back({0, j, -1.0, 0.0});
            }
        }
        for (size_t d = 0; d < diodes.size(); ++d) {
            const auto& dd = diodes[d];
            const int k = seg[d];
            if (k > 0)
                dy.guards.push_back({2, dd.port, 1.0, -dd.bp[k - 1]});
            if (k < dd.segs - 1)
                dy.guards.push_back({2, dd.port, -1.0, dd.bp[k]});
        }
        // Guard rows against the state.
        const size_t ng = dy.guards.size();
        for (size_t q = 0; q < ng; ++q) {
            const auto& gq = dy.guards[q];
            double* row = dy.g.data() + q * static_cast<size_t>(n);
            std::fill(row, row + n, 0.0);
            if (gq.kind == 0) {
                const int j = gq.index, o = ampPort[static_cast<size_t>(j)];
                const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(j)]];
                const double wp = OpAmpEngineLaw::alpha(oa, 1.0), a0 = oa.openLoopGain;
                for (int x = 0; x < n; ++x)
                    row[x] = gq.sign * wp * a0 *
                             (al.vs[static_cast<size_t>((o + 1) * n + x)] - al.vs[static_cast<size_t>((o + 2) * n + x)]);
                row[nc + j] -= gq.sign * wp;
            } else if (gq.kind == 1) {
                row[nc + gq.index] = gq.sign;
            } else {
                for (int x = 0; x < n; ++x)
                    row[x] = gq.sign * al.vs[static_cast<size_t>(gq.index * n + x)];
            }
        }
        // e^{A h} and its input integral for h = T / 2^k: square up from a Taylor series of the augmented
        // [[A, I], [0, 0]] on a step short enough that ten terms are exact.
        const int m2 = 2 * n;
        double norm = 0.0;
        for (int c = 0; c < n; ++c) {
            double sum = 1.0;
            for (int r = 0; r < n; ++r)
                sum += std::abs(A[static_cast<size_t>(r * n + c)]);
            norm = std::max(norm, sum);
        }
        double h = e.T_ / static_cast<double>(1 << kLevels);
        int extra = 0;
        while (norm * h > 0.125) {
            h *= 0.5;
            ++extra;
        }
        auto& X = aug;
        std::fill(X.begin(), X.end(), 0.0);
        for (int r = 0; r < n; ++r) {
            for (int c = 0; c < n; ++c)
                X[static_cast<size_t>(r * m2 + c)] = A[static_cast<size_t>(r * n + c)] * h;
            X[static_cast<size_t>(r * m2 + n + r)] = h;
        }
        auto& E = aug2;
        std::fill(E.begin(), E.end(), 0.0);
        std::copy(X.begin(), X.end(), term.begin());
        for (int i = 0; i < m2; ++i)
            E[static_cast<size_t>(i * m2 + i)] = 1.0;
        for (int k = 1; k <= 10; ++k) {
            for (int x = 0; x < m2 * m2; ++x)
                E[static_cast<size_t>(x)] += term[static_cast<size_t>(x)];
            multiply(term.data(), X.data(), sq.data(), m2);
            for (int x = 0; x < m2 * m2; ++x)
                term[static_cast<size_t>(x)] = sq[static_cast<size_t>(x)] / static_cast<double>(k + 1);
        }
        const auto square = [&] {
            multiply(E.data(), E.data(), term.data(), m2);
            std::copy(term.begin(), term.end(), E.begin());
        };
        for (int k = 0; k < extra; ++k)
            square();
        for (int level = kLevels; level >= 0; --level) {
            double* phi = dy.phi.data() + static_cast<size_t>(level) * static_cast<size_t>(n * n);
            double* gam = dy.gamma.data() + static_cast<size_t>(level) * static_cast<size_t>(n * n);
            for (int r = 0; r < n; ++r)
                for (int c = 0; c < n; ++c) {
                    phi[r * n + c] = E[static_cast<size_t>(r * m2 + c)];
                    gam[r * n + c] = E[static_cast<size_t>(r * m2 + n + c)];
                }
            if (level > 0)
                square();
        }
    }

    void refreshDyn(EngineStep& e, Dyn& dy, const Alg& al) {
        if (dy.stamp == sample)
            return;
        dy.stamp = sample;
        const double twoOverT = 2.0 / e.T_;
        for (int k = 0; k < nc; ++k)
            dy.b[static_cast<size_t>(k)] = -twoOverT * al.w0[static_cast<size_t>(k)];
        for (int j = 0; j < nop; ++j) {
            const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(j)]];
            const int o = ampPort[static_cast<size_t>(j)];
            const double r0 = OpAmpEngineLaw::alpha(oa, 1.0) * oa.openLoopGain *
                              (al.v0[static_cast<size_t>(o + 1)] - al.v0[static_cast<size_t>(o + 2)]);
            const double sr = OpAmpEngineLaw::maxDv(oa, 1.0);
            const int mode = ampMode[static_cast<size_t>(j)];
            dy.b[static_cast<size_t>(nc + j)] = mode == Follow ? r0 : mode == SlewUp ? sr : mode == SlewDown ? -sr : 0.0;
        }
        for (size_t q = 0; q < dy.guards.size(); ++q) {
            const auto& gq = dy.guards[q];
            double base = 0.0;
            if (gq.kind == 0) {
                const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(gq.index)]];
                const int o = ampPort[static_cast<size_t>(gq.index)];
                base = OpAmpEngineLaw::alpha(oa, 1.0) * oa.openLoopGain *
                       (al.v0[static_cast<size_t>(o + 1)] - al.v0[static_cast<size_t>(o + 2)]);
            } else if (gq.kind == 2) {
                base = al.v0[static_cast<size_t>(gq.index)];
            }
            dy.gd[q] = gq.sign * base + gq.constant;
        }
    }

    Dyn* dyn(EngineStep& e) {
        Alg* al = alg(e);
        if (!al)
            return nullptr;
        bool fresh = false;
        const int slot = slotFor(dyns, dynKey(), fresh);
        auto& dy = dyns[static_cast<size_t>(slot)];
        if (fresh)
            buildDyn(e, dy, *al);
        refreshDyn(e, dy, *al);
        return &dy;
    }

    // The mode the state is in: each diode on the segment its voltage selects, each op-amp on a rail it pushes
    // against, slewing where its pole asks more than the slew rate, else following its pole.
    bool settle(EngineStep& e, double* x) {
        Alg* al = nullptr;
        for (int pass = 0; pass < 8; ++pass) {
            al = alg(e);
            if (!al)
                return false;
            bool moved = false;
            for (size_t d = 0; d < diodes.size(); ++d) {
                const auto& dd = diodes[d];
                double v = al->v0[static_cast<size_t>(dd.port)];
                for (int c = 0; c < n; ++c)
                    v += al->vs[static_cast<size_t>(dd.port * n + c)] * x[c];
                int& k = seg[d];
                if (k > 0 && v < dd.bp[k - 1]) {
                    --k;
                    moved = true;
                } else if (k < dd.segs - 1 && v > dd.bp[k]) {
                    ++k;
                    moved = true;
                }
            }
            if (!moved)
                break;
        }
        al = alg(e);
        if (!al)
            return false;
        for (int j = 0; j < nop; ++j) {
            const OpAmpModel& oa = e.opAmps_[ampIndex[static_cast<size_t>(j)]];
            double& vp = x[nc + j];
            vp = std::clamp(vp, oa.railLow(), oa.railHigh());
            const double r = rate(e, *al, j, x), sr = OpAmpEngineLaw::maxDv(oa, 1.0);
            ampMode[static_cast<size_t>(j)] = vp >= oa.railHigh() && r >= 0.0 ? RailHigh
                                              : vp <= oa.railLow() && r <= 0.0 ? RailLow
                                              : r >= sr                         ? SlewUp
                                              : r <= -sr                        ? SlewDown
                                                                                : Follow;
        }
        return true;
    }

    void propagate(const Dyn& dy, const double* from, double* to, int level) const {
        const double* phi = dy.phi.data() + static_cast<size_t>(level) * static_cast<size_t>(n * n);
        const double* gam = dy.gamma.data() + static_cast<size_t>(level) * static_cast<size_t>(n * n);
        for (int r = 0; r < n; ++r) {
            double v = 0.0;
            for (int c = 0; c < n; ++c)
                v += phi[r * n + c] * from[c] + gam[r * n + c] * dy.b[static_cast<size_t>(c)];
            to[r] = v;
        }
    }

    bool crossed(const Dyn& dy, const double* x, const double* start) const {
        for (size_t q = 0; q < dy.guards.size(); ++q) {
            double g = dy.gd[q];
            for (int c = 0; c < n; ++c)
                g += dy.g[q * static_cast<size_t>(n) + static_cast<size_t>(c)] * x[c];
            if (g < 0.0 && g < start[q])
                return true;
        }
        return false;
    }
    void guardValues(const Dyn& dy, const double* x, double* out) const {
        for (size_t q = 0; q < dy.guards.size(); ++q) {
            double g = dy.gd[q];
            for (int c = 0; c < n; ++c)
                g += dy.g[q * static_cast<size_t>(n) + static_cast<size_t>(c)] * x[c];
            out[q] = std::min(g, 0.0);
        }
    }
    std::vector<double> gStart;
};

EngineStep::ExactSectionPtr::ExactSectionPtr(const ExactSectionPtr& other)
    : section(other.section ? new ExactSection(*other.section) : nullptr) {}

EngineStep::ExactSectionPtr& EngineStep::ExactSectionPtr::operator=(const ExactSectionPtr& other) {
    if (this != &other) {
        delete section;
        section = other.section ? new ExactSection(*other.section) : nullptr;
    }
    return *this;
}

EngineStep::ExactSectionPtr::~ExactSectionPtr() { delete section; }

void EngineStep::detectExactSection() {
    if (latches_.empty() || comp_.cap.empty() || K_ > 48 || !photoresistors_.empty() || lamp_.length)
        return;
    auto x = std::make_unique<ExactSection>();
    const int K = K_;
    for (size_t d = 0; d < rootDevices_.size(); ++d) {
        const auto& dev = rootDevices_[d];
        switch (dev.kind) {
        case DeviceKind::OpAmp: {
            const OpAmpModel& oa = opAmps_[dev.compIndex];
            if (oa.softRails || oa.hasClassABOutput() || !(oa.slewRate > 0.0))
                return;
            x->ampIndex.push_back(dev.compIndex);
            x->ampPort.push_back(dev.portBase);
            break;
        }
        case DeviceKind::Diode: {
            const DiodeModel& m = comp_.diode[dev.compIndex].second;
            if (m.stack || m.perveance > 0.0 || m.bv > 0.0)
                return;
            // Off: the reverse line; on: tangents at a few currents. Their maximum is convex like the law itself.
            ExactSection::Diode pwl{dev.portBase, 1, {}, {}, {}};
            double i1 = 0.0, i2 = 0.0, di = 0.0;
            m.eval(-1.0, i1, di);
            m.eval(-2.0, i2, di);
            pwl.g[0] = i1 - i2;
            pwl.i0[0] = i1 + pwl.g[0];
            for (double amps : kDiodeTangentAmps) {
                double v = 0.6, i = 0.0;
                for (int it = 0; it < 100; ++it) {
                    m.eval(v, i, di);
                    if (!(di > 0.0))
                        return;
                    const double dv = std::clamp((amps - i) / di, -0.1, 0.1);
                    v += dv;
                    if (std::abs(dv) < 1e-13)
                        break;
                }
                m.eval(v, i, di);
                const int k = pwl.segs;
                pwl.g[k] = di;
                pwl.i0[k] = i - di * v;
                pwl.bp[k - 1] = (pwl.i0[k - 1] - pwl.i0[k]) / (pwl.g[k] - pwl.g[k - 1]);
                if (!(pwl.g[k] > pwl.g[k - 1]) || (k > 1 && !(pwl.bp[k - 1] > pwl.bp[k - 2])))
                    return;
                ++pwl.segs;
            }
            x->diodes.push_back(pwl);
            break;
        }
        case DeviceKind::Bjt:
            if (!comp_.bjt[dev.compIndex].validModel)
                return;
            x->bjtDevs.push_back(d);
            break;
        default:
            return;
        }
    }
    if (x->ampIndex.size() != opAmps_.size())
        return;
    auto& e = *x;
    e.nc = static_cast<int>(comp_.cap.size());
    e.K = K;
    e.nop = static_cast<int>(e.ampIndex.size());
    e.n = e.nc + e.nop;
    e.na = e.nc + K;
    e.capPort = capPorts_;
    for (const auto& l : latches_)
        e.latchAmp.push_back(static_cast<int>(std::find(e.ampIndex.begin(), e.ampIndex.end(), l.amp) - e.ampIndex.begin()));
    const size_t n = static_cast<size_t>(e.n), na = static_cast<size_t>(e.na), k = static_cast<size_t>(K),
                 nc = static_cast<size_t>(e.nc), nop = static_cast<size_t>(e.nop);
    e.ampG.assign(k * k, 0.0);
    e.ampI.assign(k, 0.0);
    e.ampHv.assign(k * nop, 0.0);
    e.tanG.assign(k * k, 0.0);
    e.tanI.assign(k, 0.0);
    e.pr.assign(k * nc, 0.0);
    e.pc.assign(nc * nc, 0.0);
    e.xc.assign(nc * k, 0.0);
    e.qr.assign(k, 0.0);
    e.qc.assign(nc, 0.0);
    e.vb.assign(k, 0.0);
    e.cv.assign(nc, 0.0);
    e.capSaved.assign(nc, 0.0);
    e.vTmp.assign(k, 0.0);
    e.iTmp.assign(k, 0.0);
    e.jTmp.assign(k * k, 0.0);
    for (auto* v : {&e.s, &e.s1, &e.s2, &e.lo})
        v->assign(n, 0.0);
    e.aug.assign(4 * n * n, 0.0);
    e.aug2.assign(4 * n * n, 0.0);
    e.term.assign(4 * n * n, 0.0);
    e.sq.assign(4 * n * n, 0.0);
    const size_t maxGuards = 4 * nop + 2 * e.diodes.size();
    e.gStart.assign(maxGuards, 0.0);
    e.algs.resize(kAlgSlots);
    for (auto& al : e.algs) {
        al.m.assign(na * na, 0.0);
        al.minv.assign(na * na, 0.0);
        al.ws.assign(na * n, 0.0);
        al.vs.assign(k * n, 0.0);
        al.gd.assign(k * k, 0.0);
        al.jd.assign(k, 0.0);
        al.w0.assign(na, 0.0);
        al.e0.assign(na, 0.0);
        al.v0.assign(k, 0.0);
    }
    e.dyns.resize(kDynSlots);
    for (auto& dy : e.dyns) {
        dy.a.assign(n * n, 0.0);
        dy.phi.assign((kLevels + 1) * n * n, 0.0);
        dy.gamma.assign((kLevels + 1) * n * n, 0.0);
        dy.b.assign(n, 0.0);
        dy.g.assign(maxGuards * n, 0.0);
        dy.gd.assign(maxGuards, 0.0);
        dy.guards.reserve(maxGuards);
    }
    e.ampMode.assign(nop, Follow);
    e.latchModes.assign(e.latchAmp.size(), Follow);
    e.seg.assign(e.diodes.size(), 0);
    exact_.section = x.release();
}

void EngineStep::resetExactSection() noexcept {
    if (exact_)
        exact_->stale = true;
}

bool EngineStep::stepExactSection() {
    auto& x = *exact_.section;
    const int n = x.n, nc = x.nc, K = x.K;
    ++x.sample;
    if (x.revision != linearRebuilds())
        x.probe(*this);
    if (!x.ampReady)
        x.prepareAmps(*this);
    if (x.stale)
        x.tangents(*this);
    // This sample's sources: the offsets of the root and capacitor voltages at zero waves and currents.
    std::fill(ii_.begin(), ii_.end(), 0.0);
    assembleDrive();
    openCircuitVoltages(false);
    reconstructNodes(false);
    for (int r = 0; r < K; ++r) {
        double v = vOc_[static_cast<size_t>(r)];
        for (int k = 0; k < nc; ++k)
            v -= x.pr[static_cast<size_t>(r * nc + k)] * capState_[static_cast<size_t>(k)];
        x.qr[static_cast<size_t>(r)] = v;
    }
    for (int k = 0; k < nc; ++k) {
        double v = x.capVolts(*this, k);
        for (int c = 0; c < nc; ++c)
            v -= x.pc[static_cast<size_t>(k * nc + c)] * capState_[static_cast<size_t>(c)];
        x.qc[static_cast<size_t>(k)] = v;
    }
    const auto fallBack = [&] {
        std::copy(iiSafe_.begin(), iiSafe_.end(), ii_.begin());
        return false;
    };
    double* s = x.s.data();
    for (int k = 0; k < nc; ++k)
        s[k] = capVolts_[static_cast<size_t>(k)];
    for (int j = 0; j < x.nop; ++j)
        s[nc + j] = opAmpVp_[x.ampIndex[static_cast<size_t>(j)]];
    if (!x.settle(*this, s))
        return fallBack();
    constexpr long long full = 1LL << kLevels, chunk = full >> kChunkLevel;
    long long t = 0;
    int events = 0, flips = 0;
    double flipsAt = 0.0;
    while (t < full) {
        const auto* dy = x.dyn(*this);
        if (!dy)
            return fallBack();
        x.guardValues(*dy, s, x.gStart.data());
        bool hit = false;
        while (t < full && !hit) {
            const long long rest = full - t;
            long long piece = rest >= chunk ? chunk : 1LL << (63 - __builtin_clzll(static_cast<unsigned long long>(rest)));
            const auto levelOf = [](long long p) { return kLevels - (63 - __builtin_clzll(static_cast<unsigned long long>(p))); };
            x.propagate(*dy, s, x.s1.data(), levelOf(piece));
            if (!x.crossed(*dy, x.s1.data(), x.gStart.data())) {
                std::copy(x.s1.begin(), x.s1.end(), x.s.begin());
                t += piece;
                continue;
            }
            // Bisect on the grid: keep the last point before the switch, then step one grid unit past it.
            std::copy(x.s.begin(), x.s.end(), x.lo.begin());
            while (piece > 1) {
                piece >>= 1;
                x.propagate(*dy, x.lo.data(), x.s2.data(), levelOf(piece));
                if (!x.crossed(*dy, x.s2.data(), x.gStart.data())) {
                    std::copy(x.s2.begin(), x.s2.end(), x.lo.begin());
                    t += piece;
                }
            }
            x.propagate(*dy, x.lo.data(), s, kLevels);
            t += 1;
            hit = true;
        }
        if (!hit)
            break;
        if (++events > kMaxEvents)
            return fallBack();
        for (size_t l = 0; l < x.latchAmp.size(); ++l)
            x.latchModes[l] = x.ampMode[static_cast<size_t>(x.latchAmp[l])];
        if (!x.settle(*this, s))
            return fallBack();
        for (size_t l = 0; l < x.latchAmp.size(); ++l) {
            const int was = x.latchModes[l];
            if ((was == RailHigh || was == RailLow) && x.ampMode[static_cast<size_t>(x.latchAmp[l])] != was) {
                ++flips;
                flipsAt += static_cast<double>(t) / static_cast<double>(full);
            }
        }
    }
    // Commit: the waves and currents of the end state, and the nodes the engine reads from them.
    ExactSection::Alg* al = x.alg(*this);
    if (!al)
        return fallBack();
    std::copy(capState_.begin(), capState_.end(), capFrom_.begin());
    for (int u = 0; u < x.na; ++u) {
        double v = al->w0[static_cast<size_t>(u)];
        for (int c = 0; c < n; ++c)
            v += al->ws[static_cast<size_t>(u * n + c)] * s[c];
        if (u < nc)
            capState_[static_cast<size_t>(u)] = v;
        else
            ii_[static_cast<size_t>(u - nc)] = v;
    }
    for (int r = 0; r < K; ++r) {
        double v = al->v0[static_cast<size_t>(r)];
        for (int c = 0; c < n; ++c)
            v += al->vs[static_cast<size_t>(r * n + c)] * s[c];
        vv_[static_cast<size_t>(r)] = v;
    }
    assembleDrive();
    openCircuitVoltages(false);
    reconstructNodes(false);
    for (int j = 0; j < x.nop; ++j)
        spanVp_[x.ampIndex[static_cast<size_t>(j)]] = s[nc + j];
    for (size_t l = 0; l < latches_.size(); ++l) {
        auto& latch = latches_[l];
        const int mode = x.ampMode[static_cast<size_t>(x.latchAmp[l])];
        const OpAmpModel& oa = opAmps_[latch.amp];
        latch.moving = mode != RailHigh && mode != RailLow;
        latch.dir = mode == RailHigh ? 1 : mode == RailLow ? -1 : s[nc + x.latchAmp[l]] >= 0.5 * (oa.railHigh() + oa.railLow()) ? 1 : -1;
    }
    if (!x.tangentsHold(*this))
        x.stale = true;
    switchEvents_ += flips;
    switchEventAt_ = flips > 0 ? flipsAt / flips : -1.0;
    split_ = true;
    lastConverged_ = true;
    lastResidual_ = 0.0;
    keptBest_ = false;
    vvPrev_ = vv_;
    vvPrev2_ = vv_;
    return true;
}

}  // namespace wdf

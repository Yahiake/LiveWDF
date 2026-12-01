#include "wdf/EngineStep.h"
#include "wdf/DenseSolve.h"
#include "wdf/LoadedJunctionMotion.h"

#include <algorithm>
#include <cmath>
#include <span>
#include <cstdlib>
#include <cstring>

namespace wdf {
namespace {
using Plan = LoadedJunctionPlan;
// Below −12 thermal voltages, the omitted reverse-junction exponential is
// less than 6.2 ppm of its saturation current. Its leakage remains in the model.
double reverseCutoffVoltage(const BjtModel& b, std::span<const double> impedance,
                            int roots, int port, double residualBudget) {
    // Bound the missing IC/IB contribution to vOc - Z*i at every root.
    double peakOhms = 0.;
    for (int i = 0; i < roots; ++i) {
        const auto* row = impedance.data() + i * roots;
        peakOhms = std::max(peakOhms, std::abs(row[port]) / b.alphaR + std::abs(row[port + 1]) / b.Br);
    }
    const double scale = b.Is * peakOhms;
    const double vt = scale > 0. ? std::min(-12., std::log(residualBudget / scale)) : -12.;
    return b.nrVt * vt;
}

double sense(const Plan::Term& term, const double* v) {
    const double minus = term.negativePort < 0 ? 0.0 : v[term.negativePort];
    return term.gain * (v[term.port] - minus);
}

using detail::dot;

struct Excess { double i, dVbe, dVbc; };
// BjtModel::evaluateEM minus its Ebers-Moll part (NPN frame): base recombination,
// or the transport current's Early and high-injection factor at the collector.
Excess gummelPoonExcess(const BjtModel& b, bool base, double vbe, double vbc) {
    const auto junction = [](double is, double v, double nVt, double& g) {
        const double arg = v / nVt, e = std::exp(std::min(arg, kBJtMaxExpArg));
        g = arg >= kBJtMaxExpArg ? 0.0 : is * e / nVt;
        return is * (e - 1.0);
    };
    double gBe, gBc;
    if (base) {
        const double i = junction(b.Ise, vbe, b.Ne * b.Vt, gBe);
        return {i, gBe, 0.0};
    }
    const double iBe = junction(b.Is, vbe, b.nfVt, gBe), iBc = junction(b.Is, vbc, b.nrVt, gBc);
    const double invVaf = b.Vaf > 0.0 ? 1.0 / b.Vaf : 0.0, invVar = b.Var > 0.0 ? 1.0 / b.Var : 0.0;
    const double transport = iBe - iBc;
    double injection = 1.0, slope = 0.0;
    if (b.Ikf > 0.0) {
        const double root = std::sqrt(1.0 + 4.0 * (iBe / b.Ikf));
        injection = 0.5 * (1.0 + root);
        slope = (gBe / b.Ikf) / root;
    }
    const double factor = (1.0 - vbc * invVaf - vbe * invVar) / injection - 1.0;
    return {transport * factor,
            gBe * factor - transport * (invVar + (factor + 1.0) * slope) / injection,
            -gBc * factor - transport * invVaf / injection};
}

} // namespace

bool EngineStep::hasLoadedJunctionPreview() const noexcept {
    return !loadedJunction_.laws.empty() && loadedJunction_.revision == linearRebuilds() &&
           !powerSagEnabled_ && !staticMode_;
}

void EngineStep::swapLoadedJunctionPreview(EngineStep& prepared) noexcept {
    std::swap(loadedJunction_, prepared.loadedJunction_);
    std::swap(railedJunction_, prepared.railedJunction_);
    // The caller installs the worker's matching linear transfer first. Check
    // the complete port impedance (also catches the wrong knob position).
    const bool same = K_ == prepared.K_ && fs_ == prepared.fs_ && Z_ == loadedJunction_.impedance;
    for (auto* plan : {&loadedJunction_, &railedJunction_}) {
        plan->revision = same ? linearRebuilds() : -1;
        if (same) plan->controlRevision = liveControlRevision();
    }
}

bool EngineStep::prepareLoadedJunctionPreview(size_t inputSource, bool screenBenefit) {
    loadedJunction_ = {};
    railedJunction_ = {};
    const bool onlyBjtRoots = nBjt_ > 0 && static_cast<size_t>(nBjt_) == rootDevices_.size();
    const bool fullJunctions = screenBenefit && !photoresistors_.empty();
    if ((!nD_ && !onlyBjtRoots) || K_ > LoadedJunctionPlan::maxPorts || hasAdjustedLiveTransfer() || powerSagEnabled_ ||
        !vcas_.empty() || !otas_.empty() || !dbx200Biases_.empty())
        return false;

    std::vector<bool> linearAmps(nOpAmp_), bufferTransistors(nBjt_);
    if (!fullJunctions)
        screenJunctionDevices(inputSource, linearAmps, bufferTransistors);
    bool negativeReverse = false, omitReverse = false;
    // A linear-pole op-amp that rails during play swaps to a plan that clamps it, built here off the audio thread.
    const auto finish = [&](std::span<const std::uint8_t> retained) {
        if (loadedJunction_.linearPoles.empty()) return true;
        auto primary = std::move(loadedJunction_);
        bool unused = false;
        if (buildLoadedJunctionPlan(std::vector<bool>(nOpAmp_, false), bufferTransistors, omitReverse, unused, retained))
            railedJunction_ = std::move(loadedJunction_);
        loadedJunction_ = std::move(primary);
        return true;
    };
    if (!buildLoadedJunctionPlan(linearAmps, bufferTransistors, false, negativeReverse)) {
        omitReverse = true;
        if (!negativeReverse || !buildLoadedJunctionPlan(linearAmps, bufferTransistors, true, negativeReverse))
            return false;
    }
    if (!screenBenefit || fullJunctions) {
        loadedJunction_.fullJunctions = fullJunctions;
        return finish({});
    }
    std::vector<std::uint8_t> crossed(loadedJunction_.reverseCutoffs.empty() ? 0 : nBjt_);
    if (screenJunctionBenefit(inputSource, crossed))
        return finish({});
    // A transistor that comes out of reverse cutoff during the physical
    // sweep needs its full junction law. Retry once, keeping every other guard.
    if (std::ranges::any_of(crossed, [](auto v) { return v != 0; }) &&
        buildLoadedJunctionPlan(linearAmps, bufferTransistors, true, negativeReverse, crossed) &&
        screenJunctionBenefit(inputSource)) {
        omitReverse = true;
        return finish(crossed);
    }
    loadedJunction_ = {};
    return false;
}

bool EngineStep::buildLoadedJunctionPlan(const std::vector<bool>& linearAmps,
                                         const std::vector<bool>& bufferTransistors,
                                         bool omitReverse, bool& negativeReverse, std::span<const std::uint8_t> retained) {
    Plan p;
    p.impedance = Z_;
    p.constant.assign(K_, 0.0);
    std::vector<bool> used(nD_, false);
    std::vector<int> strings(nD_, -1);
    for (int ci = 0; ci < nD_; ++ci) {
        LoadedDiodeString pair{};
        if (!used[ci] && findLoadedDiodeString(comp_, rootLayout_, ci, used, pair) &&
            strings[pair.first] < 0 && strings[pair.second] < 0) {
            strings[ci] = static_cast<int>(p.strings.size());
            used[pair.first] = used[pair.second] = true;
            p.strings.push_back(std::move(pair));
        }
    }
    for (const auto& d : rootLayout_.devices) {
        const int r = d.portBase, ci = d.compIndex;
        const int j = static_cast<int>(p.laws.size());
        if (d.kind == RootKind::Diode) {
            if (used[ci]) continue;
            p.laws.emplace_back();
            auto& law = p.laws.back();
            law.sense = {r, -1, 1.0};
            law.diode = ci;
            law.string = strings[ci];
            for (const auto& pair : rootLayout_.devices) {
                const int k = pair.compIndex;
                if (law.string < 0 && pair.kind == RootKind::Diode && strings[k] < 0 && k > ci && !used[k] &&
                    isAntiParallelDiodePair(comp_, ci, k) &&
                    std::equal(comp_.diode[ci].first.off.begin(), comp_.diode[ci].first.off.end(),
                               comp_.diode[k].first.off.begin(), comp_.diode[k].first.off.end(),
                               [](double a, double b) { return a == -b; })) {
                    law.opposite = k;
                    law.oppositePort = pair.portBase;
                    used[k] = true;
                    break;
                }
            }
            p.injection.push_back({r, j, .001});
        } else if (d.kind == RootKind::ControlledRes && circuit_.ctrlRes[ci].photo) {
            p.laws.emplace_back();
            p.laws.back().sense = {r, -1, 1.0};
            p.laws.back().photo = ci;
            p.injection.push_back({r, j, .001}); // q in mA, i in A
        } else if (d.kind == RootKind::Bjt) {
            const auto& b = bjts_[ci];
            const double sign = b.pnp ? -1.0 : 1.0;
            if (bufferTransistors[ci]) {
                const auto a = b.evaluateTerminals(vv_[r], vv_[r + 1]);
                p.buffers.push_back({ci, r, sign * vv_[r + 1]});
                const double gds[] = {a.diC_dVce, a.diB_dVce, -a.diC_dVce - a.diB_dVce};
                const double gm[] = {a.diC_dVbe, a.diB_dVbe, -a.diC_dVbe - a.diB_dVbe};
                const double currents[] = {a.iC, a.iB, a.iE};
                for (int v = 0; v < 3; ++v) {
                    p.linear.push_back({r + v, r, gds[v]});
                    p.linear.push_back({r + v, r + 1, gm[v]});
                    p.constant[r + v] = currents[v] - gds[v] * vv_[r] - gm[v] * vv_[r+1];
                }
                continue;
            }
            // Preview plays the plain Ebers-Moll law, its transport and base currents scaled by the
            // card's ratios at the operating point: the bias is the card's, only signal can differ.
            static const bool fullCards = std::getenv("LIVEWDF_PREVIEW_FULL_BJT");
            double transport = 1.0, leak = 0.0;
            if (!fullCards) {
                const double vbe = sign * vv_[r + 1], vbc = sign * (vv_[r + 1] - vv_[r]), neVt = b.Ne * b.Vt;
                const double iBe = b.Is * std::expm1(std::min(kBJtMaxExpArg, vbe / b.nfVt));
                transport = 1.0 - (b.Vaf > 0.0 ? vbc / b.Vaf : 0.0) - (b.Var > 0.0 ? vbe / b.Var : 0.0);
                if (b.Ikf > 0.0) transport /= .5 * (1.0 + std::sqrt(1.0 + 4.0 * iBe / b.Ikf));
                if (b.Ise > 0.0)
                    leak = iBe != 0.0 ? b.Ise * std::expm1(std::min(kBJtMaxExpArg, vbe / neVt)) / iBe
                                      : b.Ise * b.nfVt / (b.Is * neVt);
            }
            for (int junction = 0; junction < 2; ++junction) {
                const bool forward = junction == 0;
                if (!forward && omitReverse && (retained.empty() || !retained[ci])) {
                    const double cutoff = reverseCutoffVoltage(b, Z_, K_, r, kFastLiveTolerance / nBjt_);
                    if (sign * (vv_[r + 1] - vv_[r]) <= cutoff) {
                        // The reverse transport current tends to -Is for both polarities.
                        const double ic = sign * b.Is * (transport + 1.0 / b.Br);
                        const double ib = -sign * b.Is / b.Br;
                        p.constant[r] += ic;
                        p.constant[r + 1] += ib;
                        p.constant[r + 2] -= ic + ib;
                        p.reverseCutoffs.push_back({ci, r, cutoff});
                        continue;
                    }
                }
                p.laws.emplace_back();
                p.laws.back().sense = {r + 1, forward ? -1 : r, sign};
                p.laws.back().bjt = ci;
                p.laws.back().forward = forward;
                const double ic = sign * .001 * (forward ? transport : -transport - 1.0 / b.Br);
                const double ib = sign * .001 * (forward ? 1.0 / b.Bf + leak : 1.0 / b.Br);
                p.injection.push_back({r, j + junction, ic});
                p.injection.push_back({r + 1, j + junction, ib});
                // Emitter current is diagnostic. The CE and BE ports already
                // return it to the emitter in the network's active columns.
                p.injection.push_back({r + 2, j + junction, -ic - ib});
            }
            for (const bool base : {false, true}) {
                if (!fullCards || (base ? b.Ise == 0.0 : b.Ikf == 0.0 && b.Vaf == 0.0 && b.Var == 0.0)) continue;
                const int e = static_cast<int>(p.laws.size());
                p.laws.emplace_back();
                p.laws.back().sense = {r + 1, r, sign};
                p.laws.back().excess = ci;
                p.laws.back().forward = base;
                p.injection.push_back({base ? r + 1 : r, e, sign * .001});
                p.injection.push_back({r + 2, e, -sign * .001});
            }
        } else if (d.kind == RootKind::OpAmp) {
            const auto& amp = opAmps_[ci];
            if (amp.softRails || amp.hasClassABOutput()) return false;
            const double a = std::clamp(opAmpAlpha_[ci], 0.0, 1.0);
            const double g = 1.0 / amp.outputImpedance;
            if (linearAmps[ci]) {
                const double source = a * amp.openLoopGain / (1.0 + a);
                const double history = 1.0 / (1.0 + a);
                p.linearPoles.push_back({ci, r, source, history, -g});
                p.linear.push_back({r, r, g * amp.outputVoltageWeight()});
                p.linear.push_back({r, r + 1, -g * source});
                p.linear.push_back({r, r + 2, g * source});
                continue;
            }
            p.laws.emplace_back();
            auto& law = p.laws.back();
            law.sense = {r + 1, r + 2, a * amp.openLoopGain / (1.0 + a)};
            law.pole = ci;
            law.inversePole = 1.0 / (1.0 + a);
            p.linear.push_back({r, r, g * amp.outputVoltageWeight()});
            p.injection.push_back({r, j, -g});
        } else if (d.kind == RootKind::Jfet) {
            const auto e = comp_.jfet[ci].model.evaluate(vv_[r + 1], vv_[r]);
            if (!e.valid) return false;
            const double c = e.id - e.did_ds * vv_[r] - e.did_gs * vv_[r + 1];
            p.laws.emplace_back();
            p.laws.back().sense = {r, -1, 1.0};
            p.laws.back().fet = static_cast<int>(p.fets.size());
            p.injection.push_back({r, j, .001});
            p.fets.push_back({ci, r, e.did_ds, e.did_gs, c});
            p.linear.push_back({r, r, e.did_ds});
            p.linear.push_back({r, r + 1, e.did_gs});
            p.constant[r] = c;
        } else {
            return false;
        }
    }
    const int k = K_, m = static_cast<int>(p.laws.size());
    if (!m || m > 32) return false;
    auto independent = [&](int port) { return rootLayout_.redRow[port] >= 0; };
    // M = I + ZJ for the linear currents i = Jv + c + Cq.
    std::vector<double> lu(k * k, 0.0), x(k);
    std::vector<int> pivot(k);
    for (int i = 0; i < k; ++i) {
        lu[i * k + i] = 1.0;
        for (const auto& e : p.linear)
            if (independent(e.row)) lu[i * k + e.col] += Z_[i * k + e.row] * e.value;
    }
    if (!detail::factorLUData(lu.data(), pivot.data(), k)) return false;
    p.openMap.resize(k * k);
    p.voltageMap.resize(k * m);
    p.mutual.resize(m * m);
    p.offset.assign(k, 0.0);
    for (int i = 0; i < k; ++i)
        for (int j : rootLayout_.redCol)
            p.offset[i] -= Z_[i * k + j] * p.constant[j];
    detail::solveLUData(lu.data(), pivot.data(), p.offset.data(), k);
    for (int col = 0; col < k + m; ++col) {
        std::fill(x.begin(), x.end(), 0.0);
        if (col < k) x[col] = 1.0;
        else {
            for (const auto& e : p.injection)
                if (e.col == col - k && independent(e.row))
                    for (int i = 0; i < k; ++i)
                        x[i] -= Z_[i * k + e.row] * e.value;
        }
        detail::solveLUData(lu.data(), pivot.data(), x.data(), k);
        if (!std::all_of(x.begin(), x.end(), [](double v) { return std::isfinite(v); }))
            return false;
        for (int i = 0; i < k; ++i) {
            if (col < k) p.openMap[i * k + col] = x[i];
            else p.voltageMap[i * m + col - k] = x[i];
        }
        if (col >= k)
            for (int i = 0; i < m; ++i)
                p.mutual[i * m + col - k] = sense(p.laws[i].sense, x.data());
    }
    std::vector<int> affineIndex(k, -1);
    auto affineRow = [&](int port) {
        if (affineIndex[port] < 0) {
            affineIndex[port] = static_cast<int>(p.affineRows.size());
            p.affineRows.push_back(port);
        }
        return affineIndex[port];
    };
    for (const auto& e : p.linear)
        if (independent(e.row))
            p.affineStamps.push_back({affineRow(e.row), e.col, e.value});
    for (auto& pole : p.linearPoles) pole.affineRow = affineRow(pole.port);
    const int affineRows = static_cast<int>(p.affineRows.size());
    p.affineMap.resize(k * affineRows);
    for (int j = 0; j < affineRows; ++j) {
        for (int i = 0; i < k; ++i) x[i] = Z_[i * k + p.affineRows[j]];
        detail::solveLUData(lu.data(), pivot.data(), x.data(), k);
        if (!std::all_of(x.begin(), x.end(), [](double v) { return std::isfinite(v); }))
            return false;
        for (int i = 0; i < k; ++i) p.affineMap[i * affineRows + j] = x[i];
    }
    for (int j = 0; j < m; ++j) {
        auto& law = p.laws[j];
        law.resistance = -p.mutual[j * m + j];
        if (!(law.resistance >= 0.0) && law.excess < 0) {
            negativeReverse = !omitReverse && law.bjt >= 0 && !law.forward &&
                              std::isfinite(law.resistance);
            return false;
        }
        p.mutual[j * m + j] = 0.0;
        if (law.pole >= 0 || law.photo >= 0 || law.fet >= 0 || law.excess >= 0) continue;
        // Tabulate in terminal voltage to resolve the knee at every impedance.
        // Samples outside the proven monotonically invertible interval use
        // the full root, never a guessed extrapolation of the exponential.
        for (int s = law.string < 0 ? -1520 : -1500; s <= 1500; ++s) {
            const double v = s < -1500 ? -std::ldexp(1.0, -s - 1500) : .001 * s;
            double i = 0.0, g = 0.0;
            if (law.diode >= 0) {
                comp_.diode[law.diode].second.eval(v, i, g);
                if (law.string >= 0) {
                    double drop;
                    auto& pair = p.strings[law.string];
                    i -= pair.tabulate(comp_, -v, drop);
                    if (s >= -1500) pair.firstDrop.push_back(drop);
                } else if (law.opposite >= 0) {
                    double reverse;
                    comp_.diode[law.opposite].second.eval(-v, reverse, g);
                    i -= reverse;
                }
            } else {
                const auto& b = bjts_[law.bjt];
                const double vt = law.forward ? b.nfVt : b.nrVt;
                i = b.Is * std::expm1(std::min(kBJtMaxExpArg, v / vt));
            }
            i *= 1000.0;
            const double u = v + law.resistance * i;
            if (!std::isfinite(u) || (!law.drive.empty() && u <= law.drive.back())) return false;
            law.drive.push_back(u);
            law.current.push_back(i);
        }
    }
    for (auto& law : p.laws) {
        if (law.pole >= 0 || law.photo >= 0 || law.fet >= 0 || law.excess >= 0) continue;
        size_t n = 1;
        constexpr int count = 32769;
        law.lookup.reserve(count);
        for (int a = 0; a < count; ++a) {
            const double x = (a - count / 2) / 512.0;
            while (n < law.drive.size() - 1 && x > law.drive[n]) ++n;
            const double f = (x - law.drive[n - 1]) / (law.drive[n] - law.drive[n - 1]);
            law.lookup.push_back(law.current[n - 1] + f * (law.current[n] - law.current[n - 1]));
        }
    }
    p.open.resize(k);
    p.affineSources.resize(affineRows);
    p.affineColumns.resize(k * affineRows);
    p.packAffineColumns(k);
    p.drive.resize(m); p.q.resize(m); p.raw.resize(m); p.correction.resize(m);
    p.matrix.resize(m * m); p.pivots.resize(m); p.low.resize(m); p.high.resize(m); p.step.resize(m); p.active.resize(m);
    p.revision = linearRebuilds();
    p.controlRevision = liveControlRevision();
    loadedJunction_ = std::move(p);
    return true;
}

bool EngineStep::tryLoadedJunctionRoot() noexcept {
    auto& p = loadedJunction_;
    const int k = K_, m = static_cast<int>(p.laws.size());
    const bool changed = p.controlRevision != liveControlRevision() &&
                         std::memcmp(p.impedance.data(), Z_.data(), Z_.size() * sizeof(double)) != 0;
    p.controlRevision = liveControlRevision();
    if (changed) {
        if (!engine::updateJunctionLoading(p, Z_, rootLayout_.redRow)) {
            p.revision = -1;
            return false;
        }
        for (auto& guard : p.reverseCutoffs)
            guard.maxVbc = reverseCutoffVoltage(bjts_[guard.device], Z_, K_, guard.port, kFastLiveTolerance / nBjt_);
        p.seed = true;
        p.cooldown = p.misses = 0;
    }
    if (p.cooldown > 0 && !p.fullJunctions) { --p.cooldown; return false; }
    ++loadedJunctionAttempts_;
    p.misses = std::min(6, p.misses + 1);
    p.cooldown = (1 << (p.misses - 1)) - 1;
    const bool seed = p.seed;
    p.seed = true; // A declined solve must restart from the native solution next sample.
    // With T = (I + ZJ)^-1 Z, the identity (I + ZJ)^-1 = I - TJ
    // applies the same linear network using only its affine-current rows.
    std::fill(p.affineSources.begin(), p.affineSources.end(), 0.0);
    for (const auto& e : p.affineStamps) p.affineSources[e.row] += e.value * vOc_[e.col];
    for (const auto& pole : p.linearPoles)
        p.affineSources[pole.affineRow] += pole.currentGain * pole.historyGain * opAmpVp_[pole.device];
    double* LIVEWDF_RESTRICT out = p.open.data();
    const double* LIVEWDF_RESTRICT column = p.affineColumns.data();
    for (int i = 0; i < k; ++i) out[i] = vOc_[i] + p.offset[i];
    for (double current : p.affineSources) {
        for (int i = 0; i < k; ++i) out[i] -= column[i] * current;
        column += k;
    }
    for (int i = 0; i < m; ++i) {
        const auto& law = p.laws[i];
        p.drive[i] = sense(law.sense, p.open.data());
        if (seed) {
            if (law.pole >= 0) p.q[i] = opAmpVp_[law.pole];
            else if (law.fet >= 0) {
                const auto& f = p.fets[law.fet];
                p.q[i] = 1000.0*(ii_[f.port]-f.offset-f.conductance*vv_[f.port]-f.transconductance*vv_[f.port+1]);
            } else if (law.bjt >= 0) {
                const auto& b = bjts_[law.bjt];
                const double vt = law.forward ? b.nfVt : b.nrVt;
                p.q[i] = 1000.0 * b.Is * std::expm1(std::min(kBJtMaxExpArg, sense(law.sense, vv_.data()) / vt));
            } else if (law.excess >= 0) {
                const double vbe = law.sense.gain * vv_[law.sense.port];
                p.q[i] = 1000.0 * gummelPoonExcess(bjts_[law.excess], law.forward, vbe, sense(law.sense, vv_.data())).i;
            } else {
                double reverse = law.oppositePort >= 0 ? ii_[law.oppositePort] : 0.0;
                if (law.string >= 0) {
                    const auto& pair = p.strings[law.string];
                    reverse = ii_[pair.firstPort] + pair.firstShunt*vv_[pair.firstPort];
                }
                p.q[i] = 1000.0 * (ii_[law.sense.port] - reverse);
            }
        }
        if (law.pole < 0) continue;
        const int ci = law.pole;
        if (opAmps_[ci].softRails) return false;
        const double prev = opAmpVp_[ci], maxDv = opAmpMaxDv_[ci];
        const auto& amp = opAmps_[ci];
        p.drive[i] += law.inversePole * prev;
        p.low[i] = amp.railLow();
        p.high[i] = amp.railHigh();
        if (maxDv > 0.0) {
            p.low[i] = std::clamp(prev - maxDv, p.low[i], p.high[i]);
            p.high[i] = std::clamp(prev + maxDv, p.low[i], p.high[i]);
        }
    }
    double error = 0.0;
    constexpr int usualCorrections = 8, extraBjtCorrections = 4;
    for (int iteration = 0; iteration <= usualCorrections + extraBjtCorrections; ++iteration) {
        const double previousError = error;
        error = 0.0;
        for (int i = 0; i < m; ++i) {
            const auto& law = p.laws[i];
            const double* row = &p.mutual[i * m];
            const double x = p.drive[i] + dot(row, p.q.data(), m);
            if (!std::isfinite(x)) return false;
            p.raw[i] = x;
            double y, slope;
            if (law.fet >= 0) {
                const auto& f = p.fets[law.fet];
                const double* gate = &p.voltageMap[(f.port + 1) * m];
                const double vds = x - law.resistance * p.q[i];
                const double vgs = p.open[f.port + 1] + dot(gate, p.q.data(), m);
                const auto e = comp_.jfet[f.device].model.evaluate(vgs, vds);
                if (!e.valid) return false;
                y = 1000.0 * (e.id - f.offset - f.conductance*vds - f.transconductance*vgs);
                const double dds = 1000.0 * (e.did_ds - f.conductance);
                const double dgs = 1000.0 * (e.did_gs - f.transconductance);
                for (int j = 0; j < m; ++j) {
                    const double ds = j == i ? -law.resistance : row[j];
                    p.matrix[i*m+j] = (i == j ? 1.0 : 0.0) - dds*ds - dgs*gate[j];
                }
                p.correction[i] = y - p.q[i];
                error = std::max(error, std::abs(p.correction[i]));
                continue;
            }
            if (law.excess >= 0) {
                const int base = law.sense.port, collector = law.sense.negativePort;
                const double *vb = &p.voltageMap[base * m], *vc = &p.voltageMap[collector * m];
                const double s = law.sense.gain;
                const double vbe = s * (p.open[base] + dot(vb, p.q.data(), m));
                const double vbc = vbe - s * (p.open[collector] + dot(vc, p.q.data(), m));
                const auto e = gummelPoonExcess(bjts_[law.excess], law.forward, vbe, vbc);
                const double dBase = 1000.0 * s * (e.dVbe + e.dVbc), dCollector = 1000.0 * s * e.dVbc;
                for (int j = 0; j < m; ++j)
                    p.matrix[i * m + j] = (i == j ? 1.0 : 0.0) - dBase * vb[j] + dCollector * vc[j];
                p.correction[i] = 1000.0 * e.i - p.q[i];
                error = std::max(error, std::abs(p.correction[i]));
                continue;
            }
            if (law.photo >= 0) {
                // The lamp's conductance comes from the preceding accepted electrical frame.
                // Solve its loaded branch exactly within the simultaneous junction system.
                slope = 1.0 / (law.resistance + .001 * ctrlResValues_[law.photo]);
                y = slope * x;
            } else if (law.pole >= 0) {
                const double gain = 1.0 / (1.0 + law.resistance);
                y = std::clamp(x * gain, p.low[i], p.high[i]);
                slope = (y > p.low[i] && y < p.high[i]) ? gain : 0.0;
            } else if (x >= -32.0 && x < 32.0 && x >= law.drive.front() && x <= law.drive.back()) {
                const double index = (x + 32.0) * 512.0;
                const auto bin = std::min(static_cast<size_t>(index), law.lookup.size() - 2);
                const double delta = law.lookup[bin + 1] - law.lookup[bin];
                slope = delta * 512.0;
                y = law.lookup[bin] + (index - static_cast<double>(bin)) * delta;
            } else {
                if (x < law.drive.front() || x > law.drive.back()) return false;
                auto upper = std::lower_bound(law.drive.begin() + 1, law.drive.end(), x);
                const auto n = static_cast<size_t>(upper - law.drive.begin());
                slope = (law.current[n] - law.current[n - 1]) / (law.drive[n] - law.drive[n - 1]);
                y = law.current[n - 1] + slope * (x - law.drive[n - 1]);
            }
            p.correction[i] = y - p.q[i];
            error = std::max(error, std::abs(p.correction[i]));
            for (int j = 0; j < m; ++j)
                p.matrix[i * m + j] = (i == j ? 1.0 : 0.0) - slope * row[j];
        }
        if (error <= 1e-7) break;
        if (iteration >= usualCorrections) {
            if (iteration == usualCorrections + extraBjtCorrections || error >= 0.8 * previousError)
                return false;
            if (iteration == usualCorrections) {
                // A contracting BJT junction can finish here more cheaply than restarting the full solve.
                const auto worst = std::max_element(p.correction.begin(), p.correction.end(),
                    [](double a, double b) { return std::abs(a) < std::abs(b); });
                const auto& law = p.laws[worst - p.correction.begin()];
                if (law.bjt < 0 && law.excess < 0) return false;
            }
        }
        // A junction deep in cutoff has an exact identity row: its correction is its residual,
        // so only the other rows need elimination for what the step adds on top.
        int n = 0;
        for (int i = 0; i < m; ++i) {
            const double* row = &p.matrix[i * m];
            bool identity = true;
            for (int j = 0; j < m && identity; ++j) identity = row[j] == (i == j ? 1.0 : 0.0);
            if (identity) continue;
            p.step[n] = p.correction[i] - dot(row, p.correction.data(), m);
            p.active[n++] = i;
        }
        for (int a = 0; a < n; ++a)
            for (int b = 0; b < n; ++b) p.matrix[a * n + b] = p.matrix[p.active[a] * m + p.active[b]];
        if (!detail::factorLUData(p.matrix.data(), p.pivots.data(), n)) return false;
        detail::solveLUData(p.matrix.data(), p.pivots.data(), p.step.data(), n);
        for (int a = 0; a < n; ++a) p.correction[p.active[a]] += p.step[a];
        double fraction = 1.0;
        for (int i = 0; i < m; ++i) {
            if (!std::isfinite(p.correction[i])) return false;
            if (p.laws[i].pole < 0) continue;
            const double dz = dot(&p.mutual[i * m], p.correction.data(), m);
            const double gain = 1.0 + p.laws[i].resistance;
            const double lo = p.low[i] * gain, hi = p.high[i] * gain, x = p.raw[i];
            if ((x < lo && x + dz > hi) || (x > hi && x + dz < lo))
                fraction = std::min(fraction, (.5 * (lo + hi) - x) / dz);
        }
        const double remaining = std::max(1, usualCorrections - iteration);
        for (int j = 0; j < m; ++j) {
            const double step = fraction * p.correction[j];
            double limit = 8.0;
            // Diode unknowns use mA. A large physical current can lie beyond
            // the distance the remaining bounded corrections could traverse.
            if (p.laws[j].diode >= 0 && std::abs(step) > limit * remaining)
                limit = std::min(8.0 * usualCorrections, std::abs(step) / remaining);
            p.q[j] += std::clamp(step, -limit, limit);
        }
    }

    for (int i = 0; i < k; ++i) {
        vt_[i] = p.open[i] + dot(&p.voltageMap[i * m], p.q.data(), m);
        if (!std::isfinite(vt_[i])) return false;
    }
    iv_ = p.constant;
    for (const auto& e : p.linear) iv_[e.row] += e.value * vt_[e.col];
    for (const auto& pole : p.linearPoles) {
        const auto& a = opAmps_[pole.device];
        if (a.softRails) return false;
        const double previous = opAmpVp_[pole.device];
        const double demand = pole.sourceGain * (vt_[pole.port+1] - vt_[pole.port+2]) + pole.historyGain * previous;
        const double slew = opAmpMaxDv_[pole.device];
        if (demand < a.railLow() || demand > a.railHigh() || (slew > 0.0 && std::abs(demand - previous) > slew)) {
            if (railedJunction_.laws.empty()) return false;
            std::swap(loadedJunction_, railedJunction_);
            loadedJunction_.seed = true;
            loadedJunction_.cooldown = loadedJunction_.misses = 0;
            return tryLoadedJunctionRoot();
        }
        iv_[pole.port] += pole.currentGain * pole.historyGain * previous;
    }
    for (const auto& guard : p.reverseCutoffs) {
        const auto& b = bjts_[guard.device];
        const double vbc = (b.pnp ? -1.0 : 1.0) * (vt_[guard.port + 1] - vt_[guard.port]);
        if (!(vbc <= guard.maxVbc)) return false;
    }
    for (const auto& buffer : p.buffers) {
        const auto& b = bjts_[buffer.device];
        const double sign = b.pnp ? -1.0 : 1.0;
        const double vbe = sign * vt_[buffer.port + 1];
        if (std::abs(vbe - buffer.vbe) > .012 || vbe - sign * vt_[buffer.port] > .15)
            return false;
    }
    for (const auto& e : p.injection) iv_[e.row] += e.value * p.q[e.col];
    for (const auto& law : p.laws) {
        if (law.string >= 0) {
            const auto& pair = p.strings[law.string];
            const double v = vt_[law.sense.port];
            if (v < -1.5 || v > 1.5) return false;
            const double position = (v + 1.5)*1000.0;
            const auto j = std::min(static_cast<size_t>(position), pair.firstDrop.size()-2);
            const double first = pair.firstDrop[j] + (position-static_cast<double>(j))*(pair.firstDrop[j+1]-pair.firstDrop[j]);
            const double second = -v - first;
            double current, derivative;
            comp_.diode[pair.first].second.eval(first, current, derivative);
            const double total = current + pair.firstShunt*first;
            iv_[pair.firstPort] = current;
            iv_[pair.secondPort] = total - pair.secondShunt*second;
            iv_[law.sense.port] += total;
            vt_[pair.firstPort] = first;
            vt_[pair.secondPort] = second;
            continue;
        }
        if (law.opposite < 0) continue;
        double reverse, conductance;
        comp_.diode[law.opposite].second.eval(-vt_[law.sense.port], reverse, conductance);
        iv_[law.oppositePort] = reverse;
        iv_[law.sense.port] += reverse;
    }
    // The diagnostic is in port volts. The table interpolates intervals of
    // 1 mV and the FET guard bounds its loaded tangent error at 1 mV.
    if (p.fullJunctions || changed || hasAdjustedLiveTransfer()) {
        for (int row = 0; row < k; ++row) {
            double residual = vt_[row] - vOc_[row];
            for (const int col : rootLayout_.redCol)
                residual += Z_[row * k + col] * iv_[col];
            if (!std::isfinite(residual) || std::abs(residual) > .001)
                return false;
        }
    }
    commitCompiledRoot(.001);
    p.seed = false;
    p.misses = p.cooldown = 0;
    ++loadedJunctionHits_;
    return true;
}

} // namespace wdf

#include "wdf/EngineStep.h"
#include "wdf/DenseSolve.h"
#include "wdf/LoadedJunctionMotion.h"

#include <algorithm>
#include <cmath>
#include <span>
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
struct FetPoint { double id, did_ds, did_gs; bool valid; };
/// The current at a stamp's port, with its slopes against that port's voltage and the controlling one.
[[gnu::always_inline]] inline FetPoint fetPoint(const Compiled& comp, const Plan::FetStamp& f, double vgs, double vds) {
    if (f.kind == RootKind::Bjt) {
        const auto& model = comp.of<BjtDevice>()[f.device].model;
        if (f.port < f.control) {
            const auto e = model.evaluateTerminals(vds, vgs);
            return {e.iC, e.diC_dVce, e.diC_dVbe, e.valid};
        }
        const auto e = model.evaluateTerminals(vgs, vds);
        return {e.iB, e.diB_dVbe, e.diB_dVce, e.valid};
    }
    const auto point = [](const auto& e) { return FetPoint{e.id, e.did_ds, e.did_gs, e.valid}; };
    return f.kind == RootKind::Mosfet ? point(comp.of<MosfetDevice>()[f.device].model.evaluate(vgs, vds))
                                      : point(comp.of<JfetDevice>()[f.device].model.evaluate(vgs, vds));
}
// A table error a twentieth of the Preview stop, in volts at the port its current moves most.
constexpr double tableVolts = 1e-6;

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

void EngineStep::preparePlainBjts() {
    plainBjts_ = bjts_;
    for (const auto& d : rootLayout_.devices)
        if (d.kind == RootKind::Bjt) {
            const double sign = bjts_[d.compIndex].pnp ? -1.0 : 1.0, vbe = sign * vv_[d.portBase + 1];
            plainBjts_[d.compIndex] = bjts_[d.compIndex].plainAt(vbe, vbe - sign * vv_[d.portBase]);
        }
    plainBjtsRevision_ = linearRebuilds();
}

bool EngineStep::prepareLoadedJunctionPreview(size_t inputSource, bool screenBenefit) {
    loadedJunction_ = {};
    railedJunction_ = {};
    const bool onlyBjtRoots = nBjt_ > 0 && static_cast<size_t>(nBjt_) == rootDevices_.size();
    const bool fullJunctions = screenBenefit && !photoresistors_.empty();
    if (!nD_ && !onlyBjtRoots) return decline("no diode and not all BJTs");
    if (K_ > LoadedJunctionPlan::maxPorts) return decline("more than 192 ports");
    if (hasAdjustedLiveTransfer()) return decline("adjusted live transfer");
    if (powerSagEnabled_) return decline("power sag enabled");
    if (!dbx200Biases_.empty()) return decline("dbx200 bias present");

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
    const auto build = [&] {
        if (buildLoadedJunctionPlan(linearAmps, bufferTransistors, omitReverse, negativeReverse)) return true;
        if (!negativeReverse) return false;
        omitReverse = true;
        return buildLoadedJunctionPlan(linearAmps, bufferTransistors, true, negativeReverse);
    };
    if (!build()) return false;
    if (!screenBenefit || fullJunctions) {
        loadedJunction_.fullJunctions = fullJunctions;
        return finish({});
    }
    std::vector<std::uint8_t> crossed(loadedJunction_.reverseCutoffs.empty() ? 0 : nBjt_);
    if (screenJunctionBenefit(inputSource, crossed))
        return finish({});
    // Linear buffers that leave the replay off the full solve get their junction laws instead.
    if (std::ranges::any_of(bufferTransistors, [](bool b) { return b; })) {
        std::fill(bufferTransistors.begin(), bufferTransistors.end(), false);
        if (build()) {
            crossed.resize(omitReverse ? nBjt_ : crossed.size());
            if (screenJunctionBenefit(inputSource, crossed)) return finish({});
        }
    }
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
    const auto addFet = [&](RootKind kind, int device, int port, int control, int emitter = -1) {
        Plan::FetStamp f{device, port, control, 0.0, 0.0, 0.0, kind};
        const auto e = fetPoint(comp_, f, vv_[control], vv_[port]);
        f.conductance = e.did_ds;
        f.transconductance = e.did_gs;
        f.offset = e.id - e.did_ds * vv_[port] - e.did_gs * vv_[control];
        const auto stamp = [&](int row, double sign) {
            p.injection.push_back({row, static_cast<int>(p.laws.size()), sign * .001});
            p.linear.push_back({row, port, sign * e.did_ds});
            p.linear.push_back({row, control, sign * e.did_gs});
            p.constant[row] += sign * f.offset;
        };
        stamp(port, 1.0);
        if (emitter >= 0) stamp(emitter, -1.0);
        p.laws.emplace_back();
        p.laws.back().sense = {port, -1, 1.0};
        p.laws.back().fet = static_cast<int>(p.fets.size());
        p.fets.push_back(f);
        return e.valid;
    };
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
                    std::equal(comp_.of<DiodeDevice>()[ci].port[0].off.begin(), comp_.of<DiodeDevice>()[ci].port[0].off.end(),
                               comp_.of<DiodeDevice>()[k].port[0].off.begin(), comp_.of<DiodeDevice>()[k].port[0].off.end(),
                               [](double a, double b) { return a == -b; })) {
                    law.opposite = k;
                    law.oppositePort = pair.portBase;
                    used[k] = true;
                    break;
                }
            }
            p.injection.push_back({r, j, .001});
        } else if (d.kind == RootKind::ControlledRes && comp_.dbx200Crossover[ci] == 0.0) {
            // Photo, VCA and OTA controls are held from the previous accepted sample in every mode.
            p.laws.emplace_back();
            p.laws.back().sense = {r, -1, 1.0};
            p.laws.back().resistor = ci;
            p.laws.back().ota = comp_.otaCurrentLaw[ci];
            p.injection.push_back({r, j, .001}); // q in mA, i in A
        } else if (d.kind == RootKind::Bjt) {
            const auto& b = bjts_[ci];
            const double sign = b.pnp ? -1.0 : 1.0;
            if (b.keepsFullCard(sign * vv_[r + 1])) {
                if (!addFet(d.kind, ci, r, r + 1, r + 2) || !addFet(d.kind, ci, r + 1, r, r + 2))
                    return decline("transistor invalid at operating point");
                continue;
            }
            if (bufferTransistors[ci]) {
                const auto a = b.plainAt(sign * vv_[r + 1], sign * (vv_[r + 1] - vv_[r])).evaluateTerminals(vv_[r], vv_[r + 1]);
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
            const auto [transport, leak] = b.plainRatios(sign * vv_[r + 1], sign * (vv_[r + 1] - vv_[r]));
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
        } else if (d.kind == RootKind::OpAmp) {
            const auto& amp = opAmps_[ci];
            if (amp.softRails || amp.hasClassABOutput()) return decline("op-amp with soft rails or class-AB output");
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
        } else if (d.kind == RootKind::Jfet || d.kind == RootKind::Mosfet) {
            if (!addFet(d.kind, ci, r, r + 1)) return decline("FET model invalid at operating point");
        } else {
            return decline(d.kind == RootKind::Triode ? "triode present" : d.kind == RootKind::Pentode ? "pentode present" :
                           "dbx200 crossover present");
        }
    }
    const int k = K_, m = static_cast<int>(p.laws.size());
    if (!m) return decline("no junction laws");
    if (m > 64) return decline("more than 64 junction laws");
    auto independent = [&](int port) { return rootLayout_.redRow[port] >= 0; };
    // M = I + ZJ for the linear currents i = Jv + c + Cq.
    std::vector<double> lu(k * k, 0.0), x(k);
    std::vector<int> pivot(k);
    for (int i = 0; i < k; ++i) {
        lu[i * k + i] = 1.0;
        for (const auto& e : p.linear)
            if (independent(e.row)) lu[i * k + e.col] += Z_[i * k + e.row] * e.value;
    }
    if (!detail::factorLUData(lu.data(), pivot.data(), k)) return decline("singular network");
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
            return decline("non-finite network response");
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
            return decline("non-finite network response");
        for (int i = 0; i < k; ++i) p.affineMap[i * affineRows + j] = x[i];
    }
    double reachable = 2.0;
    for (const double dc : dcValues_) reachable = std::max(reachable, 2.0 * std::abs(dc) + 2.0);
    for (int j = 0; j < m; ++j) {
        auto& law = p.laws[j];
        double reach = 0.0;
        for (int r = 0; r < k; ++r) reach = std::max(reach, std::abs(p.voltageMap[r * m + j]));
        law.weight = std::max(1e7, reach / tableVolts);
        law.resistance = -p.mutual[j * m + j];
        if (law.pole >= 0 && law.resistance < 0.0) {
            // Fed back through another op-amp or a comparator's own hysteresis: the coupled solve keeps the term.
            law.resistance = 0.0;
            continue;
        }
        if (!(law.resistance >= 0.0)) {
            negativeReverse = !omitReverse && law.bjt >= 0 && !law.forward &&
                              std::isfinite(law.resistance);
            return decline(law.bjt >= 0 ? "negative loaded resistance at BJT junction" : law.diode >= 0 ? "negative loaded resistance at diode" :
                           law.resistor >= 0 ? "negative loaded resistance at controlled resistor" :
                           "negative loaded resistance at FET");
        }
        p.mutual[j * m + j] = 0.0;
        if (law.pole >= 0 || law.resistor >= 0 || law.fet >= 0) continue;
        // The law in mA at junction voltage v; strings are only proven invertible within ±1.5 V.
        const bool string = law.string >= 0;
        const auto current = [&](double v, double& g) {
            double i = 0.0;
            g = 0.0;
            if (law.bjt >= 0) {
                const auto& b = bjts_[law.bjt];
                const double vt = law.forward ? b.nfVt : b.nrVt, arg = std::min(kBJtMaxExpArg, v / vt);
                i = b.Is * std::expm1(arg);
                g = arg < kBJtMaxExpArg ? (i + b.Is) / vt : 0.0;
            } else if (string) {
                // The pair has no slope of its own; a 0.1 µV difference stands in for it.
                const auto pairCurrent = [&](double at) {
                    double forward, slope, drop;
                    comp_.of<DiodeDevice>()[law.diode].model.eval(at, forward, slope);
                    return forward - p.strings[law.string].tabulate(comp_, -at, drop);
                };
                i = pairCurrent(v);
                g = (i - pairCurrent(v - 1e-7)) / 1e-7;
            } else {
                comp_.of<DiodeDevice>()[law.diode].model.eval(v, i, g);
                if (law.opposite >= 0) {
                    double reverse, slope;
                    comp_.of<DiodeDevice>()[law.opposite].model.eval(-v, reverse, slope);
                    i -= reverse;
                    g += slope;
                }
            }
            return std::pair{1000.0 * i, 1000.0 * g};
        };
        const double R = law.resistance;
        double unused, vLast = 0.0, uLast = 0.0;
        // Junction currents up to an ampere: none here carries more, and past it the device laws are overflow guards.
        // A diode (an LED) may need more than 1.5 V for that; strings and transistor exponents stop at 1.5 V.
        const auto ampere = [&](double v) {
            if (!(std::abs(current(v, unused).first) > 1000.0)) return v;
            double inside = 0.0;
            for (int n = 0; n < 100; ++n) {
                const double middle = .5 * (inside + v);
                (std::abs(current(middle, unused).first) > 1000.0 ? v : inside) = middle;
            }
            return inside;
        };
        const double vLow = ampere(string ? -1.5 : -0x1p20), vHigh = ampere(string || law.bjt >= 0 ? 1.5 : 0x1p20);
        // The loaded current at drive u: the root of v + R*i(v) = u, bracketed from the last root since |dv| <= |du|.
        const auto loaded = [&](double u, double& slope) {
            double g, a = std::max(vLow, std::min(u, 0.0)), b = std::min(vHigh, std::max(u, 0.0));
            const auto h = [&](double v) { return v + R * current(v, g).first - u; };
            const double from = std::max(a, std::min(vLast, vLast + u - uLast) - 1e-12),
                         to = std::min(b, std::max(vLast, vLast + u - uLast) + 1e-12);
            double fa, fb;
            if (from < to && (fa = h(from)) <= 0.0 && (fb = h(to)) >= 0.0) a = from, b = to;
            else fa = h(a), fb = h(b);
            double v = fa == 0.0 ? a : b;
            for (int n = 0, side = 0; n < 200 && fa < 0.0 && fb > 0.0; ++n) {
                v = (a * fb - b * fa) / (fb - fa);
                const double fv = h(v);
                if (std::abs(fv) <= 1e-15 * (1.0 + std::abs(u)) || b - a <= 1e-15 * (1.0 + std::abs(v))) break;
                if (fv < 0.0) { a = v; fa = fv; if (side < 0) fb *= .5; side = -1; }
                else { b = v; fb = fv; if (side > 0) fa *= .5; side = 1; }
            }
            vLast = v;
            uLast = u;
            const auto [i, gv] = current(v, g);
            slope = gv / (1.0 + R * gv);
            return i;
        };
        // One table resolves the knees within the supplies of zero; past them a table per octave of drive.
        const double tolerance = tableVolts / std::max(reach, 1e-9);
        law.lowest = vLow + R * current(vLow, unused).first;
        law.highest = vHigh + R * current(vHigh, unused).first;
        law.window = reachable;
        law.table.fill(loaded, std::max(-reachable, law.lowest), std::min(reachable, law.highest), tolerance, true);
        law.below.clear();
        law.above.clear();
        for (double from = reachable; from < -law.lowest; from *= 2)
            law.below.emplace_back().fill(loaded, std::max(-2 * from, law.lowest), -from, tolerance, true);
        for (double from = reachable; from < law.highest; from *= 2)
            law.above.emplace_back().fill(loaded, from, std::min(2 * from, law.highest), tolerance, true);
        if (string)
            for (int s = -1500; s <= 1500; ++s) {
                double drop;
                p.strings[law.string].tabulate(comp_, -.001 * s, drop);
                p.strings[law.string].firstDrop.push_back(drop);
            }
    }
    p.open.resize(k);
    p.affineSources.resize(affineRows);
    p.affineColumns.resize(k * affineRows);
    p.packAffineColumns(k);
    p.drive.resize(m); p.q.resize(m); p.accepted.resize(m); p.raw.resize(m); p.correction.resize(m);
    p.matrix.resize(m * m); p.pivots.resize(m); p.low.resize(m); p.high.resize(m); p.step.resize(m); p.active.resize(m);
    p.slope.resize(m); p.reducedCurrent.resize(K_);
    p.revision = linearRebuilds();
    p.controlRevision = liveControlRevision();
    loadedJunction_ = std::move(p);
    return true;
}

bool EngineStep::tryLoadedJunctionRoot() noexcept {
    if (!hasLoadedJunctionPreview())
        return false;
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
    if (p.cooldown > 0 && (!p.fullJunctions || p.parked)) { --p.cooldown; return false; }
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
    if (seed) p.parked = false;
    for (int i = 0; i < m; ++i) {
        auto& law = p.laws[i];
        p.drive[i] = sense(law.sense, p.open.data());
        if (seed) {
            law.coupling = 0.0;
            for (int j = 0; j < m; ++j) law.coupling = std::max(law.coupling, std::abs(p.mutual[i * m + j]));
            if (law.pole >= 0) p.q[i] = opAmpVp_[law.pole];
            else if (law.fet >= 0) {
                const auto& f = p.fets[law.fet];
                p.q[i] = 1000.0*(ii_[f.port]-f.offset-f.conductance*vv_[f.port]-f.transconductance*vv_[f.control]);
            } else if (law.bjt >= 0) {
                const auto& b = bjts_[law.bjt];
                const double vt = law.forward ? b.nfVt : b.nrVt;
                const double arg = sense(law.sense, vv_.data()) / vt;
                // Past the exponential cap the native law has no slope to pin the junction, so start from the last root and back off.
                p.parked |= arg >= kBJtMaxExpArg;
                p.q[i] = arg < kBJtMaxExpArg ? 1000.0 * b.Is * std::expm1(arg) : p.accepted[i];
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
    constexpr int usualCorrections = 8, extraCorrections = 4;
    for (int iteration = 0; iteration <= usualCorrections + extraCorrections; ++iteration) {
        const double previousError = error;
        error = 0.0;
        for (int i = 0; i < m; ++i) {
            const auto& law = p.laws[i];
            const double* row = &p.mutual[i * m];
            const double x = p.drive[i] + dot(row, p.q.data(), m);
            if (!std::isfinite(x)) return false;
            p.raw[i] = x;
            double y, slope;
            if (law.fet >= 0 && p.fets[law.fet].kind == RootKind::Bjt) {
                // Collector and base laws follow each other. The base is solved under the resistance it sees, as the
                // tables are: stepped by its raw voltage, one overshoot costs a correction per thermal voltage.
                const auto &c = p.fets[law.fet], &b = p.fets[law.fet + 1];
                const auto& model = comp_.of<BjtDevice>()[c.device].model;
                const double* base = &p.mutual[(i + 1) * m];
                const double load = 1000.0 * p.laws[i + 1].resistance, sign = model.pnp ? -1.0 : 1.0;
                const double vce = x - law.resistance * p.q[i], open = p.drive[i + 1] + dot(base, p.q.data(), m);
                double vbe = sign * std::min(sign * open, model.nfVt * std::log1p(std::max(0.0, sign * open) * model.Bf / (load * model.Is)));
                BjtModel::BjtCurrents e;
                double loaded, step;
                int evaluations = 0;
                do {
                    e = model.evaluateValidatedTerminals(vce, vbe);
                    if (!e.valid || ++evaluations > 40) return false;
                    loaded = 1.0 + load * (e.diB_dVbe - b.conductance);
                    step = (open - vbe - load * (e.iB - b.offset - b.conductance*vbe - b.transconductance*vce)) / loaded;
                    vbe += step;
                } while (!(std::abs(step) <= 1e-10));
                const double cc = 1000.0 * (e.diC_dVce - c.conductance), cb = 1000.0 * (e.diC_dVbe - c.transconductance);
                const double bc = 1000.0 * (e.diB_dVce - b.transconductance), bb = 1000.0 * (e.diB_dVbe - b.conductance);
                for (int j = 0; j < m; ++j) {
                    const double dvce = j == i ? -law.resistance : row[j];
                    const double dvbe = (base[j] - p.laws[i + 1].resistance * bc * dvce) / loaded;
                    p.matrix[i*m+j] = (i == j ? 1.0 : 0.0) - cc*dvce - cb*dvbe;
                    p.matrix[(i+1)*m+j] = (i + 1 == j ? 1.0 : 0.0) - bc*dvce - bb*dvbe;
                }
                p.correction[i] = 1000.0 * (e.iC - c.offset - c.conductance*vce - c.transconductance*vbe) - p.q[i];
                p.correction[i+1] = 1000.0 * (e.iB - b.offset - b.conductance*vbe - b.transconductance*vce) - p.q[i+1];
                error = std::max({error, law.weight * std::abs(p.correction[i] / p.matrix[i*m+i]),
                                  p.laws[i+1].weight * std::abs(p.correction[i+1])});
                p.raw[++i] = open;
                continue;
            }
            if (law.fet >= 0 || law.ota) {
                const double vds = x - law.resistance * p.q[i];
                double dds, dgs = 0.0;
                const double* gate = p.voltageMap.data();
                if (law.ota) {
                    y = 1000.0 * OtaControl::current(vds, 1.0 / ctrlResValues_[law.resistor], dds);
                    dds *= 1000.0;
                } else {
                    const auto& f = p.fets[law.fet];
                    gate = &p.voltageMap[f.control * m];
                    const double vgs = p.open[f.control] + dot(gate, p.q.data(), m);
                    const auto e = fetPoint(comp_, f, vgs, vds);
                    if (!e.valid) return false;
                    y = 1000.0 * (e.id - f.offset - f.conductance*vds - f.transconductance*vgs);
                    dds = 1000.0 * (e.did_ds - f.conductance);
                    dgs = 1000.0 * (e.did_gs - f.transconductance);
                }
                for (int j = 0; j < m; ++j) {
                    const double ds = j == i ? -law.resistance : row[j];
                    p.matrix[i*m+j] = (i == j ? 1.0 : 0.0) - dds*ds - dgs*gate[j];
                }
                p.correction[i] = y - p.q[i];
                error = std::max(error, law.weight * std::abs(p.correction[i] / p.matrix[i*m+i]));
                continue;
            }
            if (law.resistor >= 0) {
                // The held resistance comes from the preceding accepted electrical frame.
                // Solve its loaded branch exactly within the simultaneous junction system.
                slope = 1.0 / (law.resistance + .001 * ctrlResValues_[law.resistor]);
                y = slope * x;
            } else if (law.pole >= 0) {
                const double gain = 1.0 / (1.0 + law.resistance);
                y = std::clamp(x * gain, p.low[i], p.high[i]);
                slope = (y > p.low[i] && y < p.high[i]) ? gain : 0.0;
            } else {
                y = law.at(x, slope);
            }
            p.correction[i] = y - p.q[i];
            error = std::max(error, law.weight * std::abs(p.correction[i]));
            // The network can hold a diode's voltage while its current still sits decades low, and the loaded law only
            // climbs a factor per correction from there: step from the diode's own tangent, up to where it last played.
            if (law.diode >= 0 && law.opposite < 0 && law.string < 0 && law.resistance * p.correction[i] > .05) {
                const double v = x - law.resistance * p.q[i], at = std::min(v, std::max(x - law.resistance * y, vv_[law.sense.port]));
                double current, g;
                comp_.of<DiodeDevice>()[law.diode].model.eval(at, current, g);
                g *= 1000.0;
                const double loaded = 1.0 + law.resistance * g;
                p.correction[i] = (1000.0 * current + g * (v - at) - p.q[i]) / loaded;
                slope = g / loaded;
            }
            p.slope[i] = slope;
        }
        if (error <= 1.0) break;
        if (iteration >= usualCorrections) {
            if (iteration == usualCorrections + extraCorrections || error >= 0.8 * previousError)
                return false;
            if (iteration == usualCorrections) {
                // A contracting transistor junction can finish here more cheaply than restarting the full solve.
                const auto worst = std::max_element(p.correction.begin(), p.correction.end(),
                    [](double a, double b) { return std::abs(a) < std::abs(b); });
                const auto& law = p.laws[worst - p.correction.begin()];
                if (law.bjt < 0 && law.fet < 0 && !law.ota) return false;
            }
        }
        // A junction in cutoff answers the other currents with under a ten-thousandth of their correction, so its row is
        // the identity: its correction is its residual, and only the other rows need elimination for the step.
        int n = 0;
        for (int i = 0; i < m; ++i) {
            const bool fet = p.laws[i].fet >= 0 || p.laws[i].ota;
            if (!fet && std::abs(p.slope[i]) * p.laws[i].coupling < 1e-4) continue;
            p.step[n] = fet ? p.correction[i] - dot(&p.matrix[i * m], p.correction.data(), m)
                            : p.slope[i] * dot(&p.mutual[i * m], p.correction.data(), m);
            p.active[n++] = i;
        }
        for (int a = 0; a < n; ++a) {
            const int i = p.active[a];
            const bool fet = p.laws[i].fet >= 0 || p.laws[i].ota;
            const double slope = p.slope[i];
            const double* LIVEWDF_RESTRICT row = &p.mutual[i * m];
            double* LIVEWDF_RESTRICT packed = &p.matrix[a * n];
            for (int b = 0; b < n; ++b) {
                const int j = p.active[b];
                packed[b] = fet ? p.matrix[i * m + j] : (i == j ? 1.0 : 0.0) - slope * row[j];
            }
        }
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

    for (int i = 0; i < m; ++i)
        if (!p.laws[i].table.value.empty() && !(p.raw[i] >= p.laws[i].lowest && p.raw[i] <= p.laws[i].highest)) return false;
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
            comp_.of<DiodeDevice>()[pair.first].model.eval(first, current, derivative);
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
        comp_.of<DiodeDevice>()[law.opposite].model.eval(-vt_[law.sense.port], reverse, conductance);
        iv_[law.oppositePort] = reverse;
        iv_[law.sense.port] += reverse;
    }
    // The diagnostic is in port volts. The table interpolates intervals of
    // 1 mV and the FET guard bounds its loaded tangent error at 1 mV.
    if (p.fullJunctions || changed || hasAdjustedLiveTransfer()) {
        std::fill(p.reducedCurrent.begin(), p.reducedCurrent.end(), 0.0);
        for (const int col : rootLayout_.redCol) p.reducedCurrent[col] = iv_[col];
        for (int row = 0; row < k; ++row) {
            const double residual = vt_[row] - vOc_[row] + dot(&Z_[row * k], p.reducedCurrent.data(), k);
            if (!std::isfinite(residual) || std::abs(residual) > .001)
                return false;
        }
    }
    commitCompiledRoot(.001);
    p.seed = false;
    p.accepted = p.q;
    p.misses = p.cooldown = 0;
    ++loadedJunctionHits_;
    return true;
}

} // namespace wdf

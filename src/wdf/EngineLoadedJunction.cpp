#include "wdf/EngineStep.h"
#include "wdf/DenseSolve.h"
#include "wdf/LoadedJunctionMotion.h"
#include "spice/DiodeStackFold.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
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
[[gnu::always_inline]] inline FetPoint fetPoint(const Compiled& comp, RootKind kind, int device, double vgs, double vds) {
    const auto point = [](const auto& e) { return FetPoint{e.id, e.did_ds, e.did_gs, e.valid}; };
    return kind == DeviceKind::Mosfet ? point(comp.of<MosfetDevice>()[device].model.evaluate(vgs, vds))
                                      : point(comp.of<JfetDevice>()[device].model.evaluate(vgs, vds));
}
/// What a full card adds, in mA, to the plain law of its junction currents a (base-emitter) and c (base-collector):
/// Early effect and roll-off on the collector's transport current, or recombination in the base.
struct CardRemainder { double y, da, dc = 0.0, dvbc = 0.0, dvbe = 0.0; };
CardRemainder cardRemainder(const BjtModel& b, bool base, double a, double c, double vbe, double vbc) {
    if (base) {
        const double leak = 1000.0 * b.Ise, one = 1000.0 * b.Is, power = b.nfVt / (b.Ne * b.Vt);
        // In reverse the junction's current no longer tells its voltage.
        if (vbe < 0.0) return {leak * std::expm1(vbe / (b.Ne * b.Vt)), 0.0, 0.0, 0.0, leak * std::exp(vbe / (b.Ne * b.Vt)) / (b.Ne * b.Vt)};
        const double u = std::max(1.0 + a / one, 1.0), grown = leak * std::pow(u, power);
        return {grown - leak, power * grown / (one * u)};
    }
    const double knee = b.Ikf > 0.0 ? 4.0 / (1000.0 * b.Ikf) : 0.0, invVaf = b.Vaf > 0.0 ? 1.0 / b.Vaf : 0.0,
                 invVar = b.Var > 0.0 ? 1.0 / b.Var : 0.0;
    const double root = std::sqrt(1.0 + knee * std::max(a, 0.0)), injection = .5 * (1.0 + root);
    const double scale = (1.0 - vbc * invVaf - vbe * invVar) / injection, transport = a - c;
    const double slope = a > 0.0 ? .25 * knee / root : 0.0;
    return {transport * (scale - 1.0), scale - 1.0 - transport * scale * slope / injection, 1.0 - scale,
            -transport * invVaf / injection, -transport * invVar / injection};
}
// A table error a twentieth of the Preview stop, in volts at the port its current moves most.
constexpr double tableVolts = 1e-6;
// What a law's current may be off by between two stages, in volts at the port it moves most.
constexpr double stageVolts = 5e-6;
constexpr int missWork = 8;

bool foldsLeakyPairs() {
    static const bool on = [] { const char* set = std::getenv("LIVEWDF_FOLD_LEAKY_PAIRS"); return !set || *set != '0'; }();
    return on;
}

bool usesBlockTables() {
    static const bool on = [] { const char* set = std::getenv("LIVEWDF_BLOCK_TABLES"); return set && *set == '1'; }();
    return on;
}

bool splitsGroups() {
    static const bool on = [] { const char* set = std::getenv("LIVEWDF_SPLIT_GROUPS"); return !set || *set != '0'; }();
    return on;
}

} // namespace

bool EngineStep::hasLoadedJunctionPreview() const noexcept {
    return loadedJunction_.built() && (capSolves_ || !loadedJunction_.behind) && loadedJunction_.revision == linearRebuilds() &&
           !powerSagEnabled_ && !staticMode_;
}

void EngineStep::swapLoadedJunctionPreview(EngineStep& prepared) noexcept {
    std::swap(loadedJunction_, prepared.loadedJunction_);
    std::swap(railedJunctions_, prepared.railedJunctions_);
    std::swap(railedAt_, prepared.railedAt_);
    // The caller installs the worker's matching linear transfer first. Check
    // the complete port impedance (also catches the wrong knob position).
    const bool same = K_ == prepared.K_ && fs_ == prepared.fs_ && Z_ == loadedJunction_.impedance;
    const auto stamp = [&](Plan& plan) {
        plan.revision = same ? linearRebuilds() : -1;
        if (same) plan.controlRevision = liveControlRevision();
    };
    stamp(loadedJunction_);
    std::ranges::for_each(railedJunctions_, stamp);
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

/// The nodes the caller reads, and those a VCA, an OTA, a level detector or a delay chip reads.
std::vector<int> EngineStep::heldReads() const {
    auto reads = junctionReads_;
    for (const auto& vca : vcas_) reads.insert(reads.end(), {vca.control, vca.reference});
    for (const auto& bias : dbx200Biases_) reads.insert(reads.end(), {bias.bases.pos, bias.bases.neg});
    for (const auto& ota : otas_) reads.insert(reads.end(), {ota.bias.pos, ota.bias.neg});
    for (const auto& rms : rmsDetectors_) reads.insert(reads.end(), {rms.input.pos, rms.input.neg});
    for (const auto& bbd : bucketBrigades_) reads.insert(reads.end(), {bbd.input.pos, bbd.input.neg, bbd.clock.pos, bbd.clock.neg});
    return reads;
}

/// Opposed zeners whose midpoint only leaks to a third node leave Newton a floating node between two exponentials. They
/// play as one monotone law instead (Werner, Nangia, Smith and Abel, DAFx 2015), in the samples the leak does not decide.
std::vector<Plan::OpposedPair> EngineStep::findOpposedPairs() const {
    std::vector<Plan::OpposedPair> pairs;
    // A photocell's plan skips the replay screen, and an instrument's meters may read any node.
    if (!foldsLeakyPairs() || !photoresistors_.empty() || !note_.empty()) return pairs;
    std::map<std::string, int> pins;
    circuit_.visitStampedNodes([&](const std::string& n) { ++pins[n]; });
    const auto reads = heldReads();
    for (int i = 0; i < nD_; ++i)
        for (int j = i + 1; j < nD_; ++j) {
            const auto &a = circuit_.diode[i], &b = circuit_.diode[j];
            if ((a.a == b.a) == (a.b == b.b) || a.model.stack || b.model.stack || !(a.model.bv > 0.0 && b.model.bv > 0.0))
                continue;
            const auto& middle = a.a == b.a ? a.a : a.b;
            int leaks = 0;
            double conductance = 0.0;
            for (const auto& r : circuit_.res) {
                // 100 MOhm parts at their tolerance, up to where a resistor is an open switch throw.
                if ((r.a == middle) == (r.b == middle) || r.value < 8e7 || r.value >= kOpenThrowOhms) continue;
                ++leaks;
                conductance += 1.0 / r.value;
            }
            const int node = nodeIndex(middle);
            if (node < 0 || !leaks || pins[middle] != 2 + leaks || std::ranges::find(reads, node) != reads.end()) continue;
            using detail::StackLaw;
            const StackLaw first{StackLaw::Kind::Diode, a.model, 0.0, {}}, second{StackLaw::Kind::Diode, b.model, 0.0, {}};
            pairs.push_back({i, j, node, a.model.breakdownV, b.model.breakdownV, conductance, DiodeModel::folded(detail::tabulate(
                {StackLaw::Kind::Series, {}, 0.0, {first, {StackLaw::Kind::Mirror, {}, 0.0, {second}}}}))});
        }
    return pairs;
}

bool EngineStep::prepareLoadedJunctionPreview(size_t inputSource, bool screenBenefit) {
    // A standing error of a nanoampere is nothing in a sample and a tenth of a millivolt on a detector's or an oscillator's
    // integrator, so a plan that misses its replay is tried once more with a hundredth of it.
    const auto prepare = [&] {
        if (!prepareJunctionPlan(inputSource, screenBenefit)) return false;
        if (usesBlockTables()) {
            prepareBlockTables(loadedJunction_);
            std::ranges::for_each(railedJunctions_, prepareBlockTables);
        }
        return true;
    };
    for (const double fineness : {1.0, 100.0}) {
        junctionFineness_ = fineness;
        opposedPairs_ = findOpposedPairs();
        if (prepare()) return true;
        if (!opposedPairs_.empty()) {
            opposedPairs_.clear();
            if (prepare()) return true;
        }
        if (declineReason_ != kReplayDiffers) break;
    }
    return false;
}

/// An input rated below the screen's level gets a plan screened at its own, which holds only the transistors' travel seen
/// there. The plan screened at the usual level waits behind it; without one the generic solve plays what is louder.
bool EngineStep::prepareRatedJunctions(size_t inputSource, double peak) {
    const bool taken = prepareLoadedJunctionPreview(inputSource);
    if (!(peak > 0.0 && peak < kScreenVolts) || !(std::getenv("LIVEWDF_RATED") && *std::getenv("LIVEWDF_RATED") == '1')) return taken;
    auto loud = std::exchange(loadedJunction_, {});
    auto behind = std::exchange(railedJunctions_, {});
    screenLevel_ = peak / kScreenVolts;
    const bool rated = prepareLoadedJunctionPreview(inputSource);
    screenLevel_ = 1.0;
    if (!rated || (taken && loadedJunction_.laws.size() >= loud.laws.size())) {
        loadedJunction_ = std::move(loud);
        railedJunctions_ = std::move(behind);
        return taken;
    }
    for (auto& plan : railedJunctions_) plan.buffers = loadedJunction_.buffers;
    if (!taken) return true;
    const auto& last = railedJunctions_.empty() ? loadedJunction_ : railedJunctions_.back();
    loud.watched = last.buffers;
    for (auto& law : loud.laws)
        law.clamped = law.pole >= 0 && std::ranges::find(last.linearPoles, law.pole, &Plan::LinearPole::device) != last.linearPoles.end();
    loadedJunction_.rated = true;
    for (auto& plan : railedJunctions_) plan.rated = true;
    railedJunctions_.push_back(std::move(loud));
    std::ranges::move(behind, std::back_inserter(railedJunctions_));
    return true;
}

bool EngineStep::prepareJunctionPlan(size_t inputSource, bool screenBenefit) {
    loadedJunction_ = {};
    railedJunctions_.clear();
    railedAt_ = 0;
    const bool fullJunctions = screenBenefit && !photoresistors_.empty();
    for (const auto& d : rootLayout_.devices)
        if (d.kind == RootKind::Triode || d.kind == RootKind::Pentode) return decline("tube present");
    if (K_ > LoadedJunctionPlan::maxPorts) return decline("more than 128 ports");
    if (hasAdjustedLiveTransfer()) return decline("adjusted live transfer");
    if (powerSagEnabled_) return decline("power sag enabled");

    std::vector<bool> linearAmps(nOpAmp_), bufferTransistors(nBjt_);
    if (!fullJunctions)
        screenJunctionDevices(inputSource, linearAmps, bufferTransistors);
    if (!note_.empty() || !bucketBrigades_.empty())  // a note moves every transistor, and a delayed signal arrives after the probe
        std::fill(bufferTransistors.begin(), bufferTransistors.end(), false);
    bool negativeReverse = false, omitReverse = false;
    // A linear-pole op-amp that rails during play swaps to a plan that clamps it, built here off the audio thread: first the
    // plan that clamps the op-amps a loud input rails, behind it the one that clamps them all.
    const auto finish = [&](std::span<const std::uint8_t> retained) {
        if (std::getenv("LIVEWDF_ROUTE_WHY")) {
            std::fputs("junction groups:", stderr);
            for (int from = 0; from < int(loadedJunction_.laws.size()); from = loadedJunction_.ends[from])
                std::fprintf(stderr, " %d", loadedJunction_.ends[from] - from);
            std::fputs("\n", stderr);
        }
        // A finer plan has a tighter stop than the stages know.
        loadedJunction_.staged = loadedJunction_.fineness == 1.0 && stagesSaveWork(inputSource);
        if (loadedJunction_.linearPoles.empty()) return true;
        const auto clamped = [&](const std::vector<bool>& linear) {
            auto primary = std::move(loadedJunction_);
            bool unused = false, sound = buildLoadedJunctionPlan(linear, bufferTransistors, omitReverse, unused, retained);
            if (sound)
                for (auto& law : loadedJunction_.laws) {
                    law.clamped = std::ranges::find(primary.linearPoles, law.pole, &Plan::LinearPole::device) != primary.linearPoles.end();
                    // An op-amp that stayed linear is no trigger: its positive feedback is held by another op-amp, and the generic solve plays their clipping.
                    sound &= !(law.clamped && law.regenerative());
                }
            if (sound) railedJunctions_.insert(railedJunctions_.begin(), std::move(loadedJunction_));
            loadedJunction_ = std::move(primary);
            if (sound) railedJunctions_.front().staged = loadedJunction_.staged;
            return sound;
        };
        if (!clamped(std::vector<bool>(nOpAmp_, false)) || !note_.empty()) return true;
        const auto steady = screenClippingAmps(inputSource, linearAmps);
        if (steady != linearAmps && std::ranges::find(steady, true) != steady.end() && clamped(steady))
            for (auto& law : railedJunctions_.back().laws) law.clamped = law.pole >= 0 && steady[law.pole];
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
    // The plan is held to the circuit with every pair as drawn; the fold only to that plan.
    const auto screened = [&](std::span<const std::uint8_t> retained, std::span<std::uint8_t> crossing) {
        if (opposedPairs_.empty()) return screenJunctionBenefit(inputSource, crossing);
        auto pairs = std::exchange(opposedPairs_, {});
        auto folded = std::move(loadedJunction_);
        const bool built = buildLoadedJunctionPlan(linearAmps, bufferTransistors, omitReverse, negativeReverse, retained);
        auto drawn = std::exchange(loadedJunction_, std::move(folded));
        opposedPairs_ = std::move(pairs);
        return built && screenJunctionBenefit(inputSource, crossing, &drawn);
    };
    std::vector<std::uint8_t> crossed(loadedJunction_.reverseCutoffs.empty() ? 0 : nBjt_);
    if (screened({}, crossed))
        return finish({});
    // Linear buffers that leave the replay off the full solve get their junction laws instead.
    if (std::getenv("LIVEWDF_LADDER") && std::ranges::any_of(bufferTransistors, [](bool b) { return b; }))
        for (const double travel : {.0025, .0006}) {
            std::vector<bool> amps(nOpAmp_), held(nBjt_);
            bufferTravel_ = travel;
            screenJunctionDevices(inputSource, amps, held);
            bufferTravel_ = .010;
            if (held == bufferTransistors || !bucketBrigades_.empty()) continue;
            bufferTransistors = held;
            if (buildLoadedJunctionPlan(linearAmps, bufferTransistors, omitReverse, negativeReverse) && screened({}, crossed))
                return finish({});
        }
    if (std::ranges::any_of(bufferTransistors, [](bool b) { return b; })) {
        std::fill(bufferTransistors.begin(), bufferTransistors.end(), false);
        if (buildLoadedJunctionPlan(linearAmps, bufferTransistors, omitReverse, negativeReverse) &&
            screened({}, crossed))
            return finish({});
    }
    // A transistor that comes out of reverse cutoff during the physical
    // sweep needs its full junction law. Retry once, keeping every other guard.
    if (std::ranges::any_of(crossed, [](auto v) { return v != 0; })) {
        omitReverse = true;
        if (buildLoadedJunctionPlan(linearAmps, bufferTransistors, true, negativeReverse, crossed) && screened(crossed, {}))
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
    p.fineness = junctionFineness_;
    const bool voice = !note_.empty();
    p.split = voice || splitsGroups();
    p.constant.assign(K_, 0.0);
    std::vector<bool> used(nD_, false);
    std::vector<int> strings(nD_, -1), pairs(nD_, -1);
    p.pairs = opposedPairs_;
    for (size_t n = 0; n < p.pairs.size(); ++n) {
        pairs[p.pairs[n].first] = static_cast<int>(n);
        used[p.pairs[n].first] = used[p.pairs[n].second] = true;
    }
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
            if (pairs[ci] >= 0) {
                auto& pair = p.pairs[pairs[ci]];
                const int second = std::ranges::find_if(rootLayout_.devices, [&](const auto& other) {
                    return other.kind == RootKind::Diode && other.compIndex == pair.second; })->portBase;
                pair.index = j, pair.firstPort = r, pair.secondPort = second;
                p.laws.emplace_back();
                p.laws.back().sense = {r, second, 1.0};
                p.laws.back().diode = ci;
                p.laws.back().pair = pairs[ci];
                p.injection.push_back({r, j, .001});
                p.injection.push_back({second, j, -.001});
                continue;
            }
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
        } else if (d.kind == RootKind::ControlledRes) {
            // Photo, VCA and OTA controls are held from the previous accepted sample in every mode.
            p.laws.emplace_back();
            p.laws.back().sense = {r, -1, 1.0};
            p.laws.back().resistor = ci;
            p.laws.back().ota = comp_.otaCurrentLaw[ci];
            p.injection.push_back({r, j, .001}); // q in mA, i in A
        } else if (d.kind == RootKind::Bjt) {
            const auto& b = bjts_[ci];
            const double sign = b.pnp ? -1.0 : 1.0;
            const bool card = b.keepsFullCard(sign * vv_[r + 1]);
            if (bufferTransistors[ci] && !card) {
                const auto a = b.plainAt(sign * vv_[r + 1], sign * (vv_[r + 1] - vv_[r])).evaluateTerminals(vv_[r], vv_[r + 1]);
                p.buffers.push_back({ci, r, sign * vv_[r + 1], vv_[r]});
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
            const auto [transport, leak] = card ? BjtModel::PlainRatios{1.0, 0.0} : b.plainRatios(sign * vv_[r + 1], sign * (vv_[r + 1] - vv_[r]));
            for (int junction = 0; junction < 2; ++junction) {
                const bool forward = junction == 0;
                if (!forward && !card && omitReverse && (retained.empty() || !retained[ci])) {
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
                p.laws.back().closed = sense(p.laws.back().sense, vv_.data()) < 0.0;
                const double ic = sign * .001 * (forward ? transport : -transport - 1.0 / b.Br);
                const double ib = sign * .001 * (forward ? 1.0 / b.Bf + leak : 1.0 / b.Br);
                p.injection.push_back({r, j + junction, ic});
                p.injection.push_back({r + 1, j + junction, ib});
                // Emitter current is diagnostic. The CE and BE ports already
                // return it to the emitter in the network's active columns.
                p.injection.push_back({r + 2, j + junction, -ic - ib});
            }
            for (int port = 0; card && port < 2; ++port) {
                p.laws.emplace_back();
                p.laws.back().sense = {r + port, -1, sign};
                p.laws.back().bjt = ci;
                p.laws.back().card = j;
                p.laws.back().forward = port == 1;
                p.injection.push_back({r + port, j + 2 + port, sign * .001});
                p.injection.push_back({r + 2, j + 2 + port, -sign * .001});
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
            const auto e = fetPoint(comp_, d.kind, ci, vv_[r + 1], vv_[r]);
            if (!e.valid) return decline("FET model invalid at operating point");
            const double c = e.id - e.did_ds * vv_[r] - e.did_gs * vv_[r + 1];
            p.laws.emplace_back();
            p.laws.back().sense = {r, -1, 1.0};
            p.laws.back().fet = static_cast<int>(p.fets.size());
            p.injection.push_back({r, j, .001});
            p.fets.push_back({ci, r, e.did_ds, e.did_gs, c, d.kind});
            p.linear.push_back({r, r, e.did_ds});
            p.linear.push_back({r, r + 1, e.did_gs});
            p.constant[r] = c;
        }
    }
    const int k = K_, m = static_cast<int>(p.laws.size());
    if (!k) return decline("no nonlinear part");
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
    p.order.resize(m); p.ends.resize(m); p.rank.resize(m); p.reads.resize(size_t(m) * ((m + 63) / 64));
    p.stages.resize(m); p.stageSizes.resize(m); p.before.resize(m); p.rise.resize(m); p.columns.resize(m * m); p.gateColumns.resize(m * m); p.gate.resize(m); p.gateSeen.resize(m); p.gateSlope.resize(m); p.seen.resize(m); p.value.resize(m); p.reach.resize(m);
    p.orderLaws();
    if (std::getenv("LIVEWDF_ROUTE_WHY")) {
        std::fputs("junction groups:", stderr);
        for (int from = 0; from < m; from = p.ends[from])
            std::fprintf(stderr, " %d", p.ends[from] - from);
        std::fputs("\n", stderr);
    }
    if (p.widest > LoadedJunctionPlan::maxGroup) return decline("more coupled junction laws than one solve takes");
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
    // The leak loads either end alone too, which nothing checks while playing: under a hundredth of its resistance that is no matter.
    for (const auto& pair : p.pairs)
        for (const int r : {pair.firstPort, pair.secondPort}) {
            double ohms = 0.0;  // the end's, through the leak
            for (int j = 0; j < k; ++j) ohms += p.openMap[r * k + j] * Z_[j * k + r];
            if (!(ohms * pair.leak <= 1.01)) return decline("a leak loads one end of an opposed pair");
        }
    double reachable = 2.0;
    for (const double dc : dcValues_) reachable = std::max(reachable, 2.0 * std::abs(dc) + 2.0);
    for (int j = 0; j < m; ++j) {
        auto& law = p.laws[j];
        law.resistance = -p.mutual[j * m + j];
        if (!law.takes(law.resistance)) {
            negativeReverse = !omitReverse && law.bjt >= 0 && !law.forward &&
                              std::isfinite(law.resistance);
            return decline(law.bjt >= 0 ? "negative loaded resistance at BJT junction" : law.diode >= 0 ? "negative loaded resistance at diode" :
                           law.resistor >= 0 ? "negative loaded resistance at controlled resistor" : law.pole >= 0 ? "non-finite loaded resistance at op-amp" :
                           "negative loaded resistance at FET");
        }
        p.mutual[j * m + j] = 0.0;
        if (law.pole >= 0 || law.resistor >= 0 || law.fet >= 0 || law.card >= 0) continue;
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
                (law.pair >= 0 ? p.pairs[law.pair].law : comp_.of<DiodeDevice>()[law.diode].model).eval(v, i, g);
                if (law.opposite >= 0) {
                    double reverse, slope;
                    comp_.of<DiodeDevice>()[law.opposite].model.eval(-v, reverse, slope);
                    i -= reverse;
                    g += slope;
                }
            }
            return std::pair{1000.0 * i, 1000.0 * g};
        };
        leaveStoppedBuild();
        const double R = law.resistance;
        double unused, vLast = 0.0, uLast = 0.0, follows = 1.0;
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
        // The loaded current at drive u: the root of v + R*i(v) = u by Newton from the last root's tangent, halving the bracket
        // where that leaves it. |v| <= |u|, since the current has the voltage's sign.
        const auto loaded = [&](double u, double& slope) {
            double a = std::max(vLow, std::min(u, 0.0)), b = std::min(vHigh, std::max(u, 0.0));
            double v = std::clamp(vLast + follows * (u - uLast), a, b), i = 0.0, g = 0.0;
            for (int n = 0; n < 200; ++n) {
                std::tie(i, g) = current(v, g);
                const double off = v + R * i - u, step = -off / (1.0 + R * g);
                (off < 0.0 ? a : b) = v;
                if (std::abs(off) <= 1e-15 * (1.0 + std::abs(u)) || std::abs(step) <= 1e-15 * (1.0 + std::abs(v)) ||
                    b - a <= 1e-15 * (1.0 + std::abs(v))) break;
                v = v + step > a && v + step < b ? v + step : .5 * (a + b);
            }
            vLast = v;
            uLast = u;
            follows = 1.0 / (1.0 + R * g);
            slope = g * follows;
            return i;
        };
        double reach = 0.0;
        for (int r = 0; r < k; ++r) reach = std::max(reach, std::abs(p.voltageMap[r * m + j]));
        // One table resolves the knees within the supplies of zero; past them a table per octave of drive.
        const double tolerance = tableVolts / p.fineness / std::max(reach, 1e-9);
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
    p.matrix.resize(m * m); p.pivots.resize(m); p.low.resize(m); p.high.resize(m); p.step.resize(m); p.active.resize(m); p.corrections.resize(m);
    for (int r = 0; r < k; ++r)
        for (int j = 0; j < m; ++j) p.reach[j] = std::max(p.reach[j], std::abs(p.voltageMap[r * m + j]));
    p.findStages();
    p.slope.resize(m); p.reducedCurrent.resize(K_);
    p.revision = linearRebuilds();
    p.controlRevision = liveControlRevision();
    loadedJunction_ = std::move(p);
    return true;
}

/// Play the next plan that clamps more op-amps, or go `back` to the one before; false when there is none.
bool EngineStep::swapRailedJunctions(bool back) noexcept {
    if (railedAt_ == (back ? 0 : railedJunctions_.size())) return false;
    std::swap(loadedJunction_, railedJunctions_[back ? --railedAt_ : railedAt_++]);
    loadedJunction_.seed = true;
    loadedJunction_.cooldown = loadedJunction_.misses = offRails_ = 0;
    return true;
}

void EngineStep::countOffRails() noexcept {
    if (!railedAt_) return;
    const auto& p = loadedJunction_;
    ++offRails_;
    for (size_t i = 0; i < p.laws.size(); ++i)
        if (p.laws[i].clamped && !(p.q[i] > p.low[i] && p.q[i] < p.high[i])) offRails_ = 0;
    if (!buffersHold(p.watched, .8)) offRails_ = 0;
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
        const auto& law = p.laws[i];
        p.drive[i] = sense(law.sense, p.open.data());
        if (seed) {
            if (law.pole >= 0) p.q[i] = opAmpVp_[law.pole];
            else if (law.fet >= 0) {
                const auto& f = p.fets[law.fet];
                p.q[i] = 1000.0*(ii_[f.port]-f.offset-f.conductance*vv_[f.port]-f.transconductance*vv_[f.port+1]);
            } else if (law.card >= 0) {
                p.q[i] = cardRemainder(bjts_[law.bjt], law.forward, p.q[law.card], p.q[law.card + 1],
                                       sense(p.laws[law.card].sense, vv_.data()), sense(p.laws[law.card + 1].sense, vv_.data())).y;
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
    }
    work_ += k * (int(p.affineSources.size()) + m);
    if (!solveLoadedJunctions()) return false;
    for (int i = 0; i < k; ++i) {
        vt_[i] = p.open[i] + dot(p.voltageMap.data() + i * m, p.q.data(), m);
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
        // Off the rails is a solution too while two op-amps hold each other on them: without a clamped plan the generic solve leads the way back.
        if (railedAt_ == railedJunctions_.size() && !(previous > a.railLow() + 1e-6 && previous < a.railHigh() - 1e-6)) return false;
        if (demand < a.railLow() || demand > a.railHigh() || (slew > 0.0 && std::abs(demand - previous) > slew)) {
            return swapRailedJunctions() && tryLoadedJunctionRoot();
        }
        iv_[pole.port] += pole.currentGain * pole.historyGain * previous;
    }
    if (!loadedJunctionsHold()) return p.rated && !buffersHold(p.buffers) && swapRailedJunctions() && tryLoadedJunctionRoot();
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
            work_ += lawWork;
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
        work_ += lawWork;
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
    countOffRails();
    commitCompiledRoot(.001);
    p.seed = false;
    p.accepted = p.q;
    p.misses = p.cooldown = 0;
    ++loadedJunctionHits_;
    return true;
}

/// Newton on the laws' currents `q` from the last ones, under `drive` and the FET gates in `open`.
bool EngineStep::solveLoadedJunctions() noexcept {
    auto& p = loadedJunction_;
    const int m = static_cast<int>(p.laws.size());
    for (int i = 0; i < m; ++i) {
        const auto& law = p.laws[i];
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
    ++p.solves;
    for (bool settled = false; !settled;) {
        const int budget = cap_.remaining;
        int most = 0;
        for (int from = 0; from < m; from = p.ends[from]) {
            cap_.remaining = budget;
            const auto block = std::span(p.order).subspan(from, p.ends[from] - from);
            const auto before = junctionCorrections_;
            const bool staged = p.staged && p.stageSizes[from] != p.ends[from] - from;
            // A resweep settles by the corrections it counts, and a table counts none.
            if ((p.resweep || !solveTabledBlock(from)) && (!staged || !solveStages(from, p.ends[from]))) {
                if (staged)
                    for (const int i : block) p.q[i] = p.before[i];
                if (!solveJunctionBlock(block)) return ++junctionRefusals_, false;
            }
            p.corrections[from] += junctionCorrections_ - before;
            most = std::max(most, budget - cap_.remaining);
        }
        cap_.remaining = budget - most;
        settled = !p.resweep || most == 0;
    }
    for (int i = 0; i < m; ++i)
        if (!p.laws[i].table.value.empty() && !(p.raw[i] >= p.laws[i].lowest && p.raw[i] <= p.laws[i].highest)) return false;
    return true;
}

/// A controlled resistor's current at the open voltage `x`, its held resistance that of the last accepted sample.
double EngineStep::resistorLaw(const LoadedJunctionPlan::Law& law, double x, double& slope) const noexcept {
    const double ohms = .001 * ctrlResValues_[law.resistor], crossover = comp_.dbx200Crossover[law.resistor];
    slope = 1.0 / (law.resistance + ohms);
    if (crossover == 0.0) return slope * x;
    // v + R*i(v) = x keeps the cell's square root, its crossover grown by sqrt(1 + R/r).
    const double split = std::copysign(std::sqrt(x * x + crossover * crossover * (1.0 + law.resistance / ohms)), crossover);
    const double y = .5 * slope * (x + split);
    slope *= .5 * (1.0 + x / split);
    return y;
}

/// The block's amplifier stages one after the other, each with a small Newton of its own, until what the currents of one move in the
/// others is under the stop: block Gauss-Seidel, which ends where the joint solve does. False leaves the rest to that solve.
bool EngineStep::solveStages(int from, int end) noexcept {
    auto& p = loadedJunction_;
    const int m = static_cast<int>(p.laws.size());
    const auto block = std::span(p.stageOrder).subspan(from, end - from);
    // A current starts on the line through its last two samples where that line would have served the last sample better than holding.
    for (const int i : block) {
        const double now = p.q[i], rise = now - p.before[i];
        if (std::abs(rise - p.rise[i]) < .5 * std::abs(rise)) p.q[i] += rise;
        p.before[i] = now;
        p.rise[i] = rise;
    }
    for (const int i : block) {
        p.raw[i] = p.drive[i] + dot(&p.mutual[i * m], p.q.data(), m);
        p.seen[i] = NAN;
        if (p.laws[i].fet < 0) continue;
        const int gate = p.fets[p.laws[i].fet].port + 1;
        p.gate[i] = p.open[gate] + dot(&p.voltageMap[gate * m], p.q.data(), m);
    }
    work_ += int(block.size()) * m;
    // The law's current less `q`, along the tangent it was last read at while that is as good as reading it again.
    const auto miss = [&](int i, double ohms) {
        const auto& law = p.laws[i];
        if (law.bjt >= 0 && p.raw[i] < 0.0 && std::abs(p.q[i]) < 1e-9) return p.slope[i] = 0.0;
        const bool fet = law.fet >= 0;
        const double x = p.raw[i] - (fet ? law.resistance * p.q[i] : 0.0);
        const double moved = std::abs(p.slope[i] * (x - p.seen[i])) + (fet ? std::abs(p.gateSlope[i] * (p.gate[i] - p.gateSeen[i])) : 0.0);
        if (!(moved * ohms <= .2 * stageVolts && std::abs(x - p.seen[i]) < 1e-3)) {
            p.seen[i] = x;
            if (fet) {
                const auto& f = p.fets[law.fet];
                const auto e = fetPoint(comp_, f.kind, f.device, p.gateSeen[i] = p.gate[i], x);
                p.value[i] = e.valid ? 1000.0 * (e.id - f.offset - f.conductance * x - f.transconductance * p.gate[i]) : NAN;
                p.slope[i] = 1000.0 * (e.did_ds - f.conductance);
                p.gateSlope[i] = 1000.0 * (e.did_gs - f.transconductance);
                work_ += lawWork;
            } else if (law.resistor >= 0) {
                p.value[i] = resistorLaw(law, x, p.slope[i]);
            } else {
                p.value[i] = law.at(x, p.slope[i]);
                work_ += tableWork;
            }
        }
        return p.value[i] + p.slope[i] * (x - p.seen[i]) + (fet ? p.gateSlope[i] * (p.gate[i] - p.gateSeen[i]) : 0.0) - p.q[i];
    };
    int left = capSolves_ ? std::min(stageSteps, cap_.remaining - kRouteSteps) : stageSteps;
    for (bool settled = false; !settled;) {
        int most = 0;
        for (int at = from; at < end; at += p.stageSizes[at]) {
            const auto stage = std::span(p.stageOrder).subspan(at, p.stageSizes[at]);
            for (int step = 0;; ++step) {
                double volts = 0.0;
                work_ += missWork * int(stage.size());
                for (const int i : stage) {
                    p.correction[i] = miss(i, p.reach[i]);
                    if (!std::isfinite(p.correction[i]) || (p.laws[i].resistor >= 0 && !(p.slope[i] > 0.0))) return false;
                    volts = std::max(volts, std::abs(p.correction[i]) * p.reach[i]);
                }
                if (volts <= stageVolts) break;
                if (step == left) return false;
                most = std::max(most, step + 1);
                int n = 0;
                for (const int i : stage)
                    if (p.laws[i].fet >= 0 || std::abs(p.slope[i]) >= 1e-9) p.active[n++] = i;
                for (int a = 0; a < n; ++a) {
                    const int i = p.active[a];
                    const double drain = p.laws[i].fet >= 0 ? p.slope[i] * p.laws[i].resistance : 0.0, gate = p.laws[i].fet >= 0 ? p.gateSlope[i] : 0.0;
                    for (int b = 0; b < n; ++b) {
                        const int j = p.active[b];
                        p.matrix[a * n + b] = (i == j ? 1.0 + drain : 0.0) - p.slope[i] * p.mutual[i * m + j] - gate * p.gateColumns[j * m + i];
                    }
                    p.step[a] = p.correction[i];
                }
                work_ += n * (n * n / 3 + 2 * n) + int(stage.size()) * m;
                if (!detail::factorLUData(p.matrix.data(), p.pivots.data(), n)) return false;
                detail::solveLUData(p.matrix.data(), p.pivots.data(), p.step.data(), n);
                for (int a = 0; a < n; ++a) p.correction[p.active[a]] = p.step[a];
                ++junctionCorrections_;
                for (const int j : stage) {
                    const double by = std::clamp(p.correction[j], -8.0, 8.0);
                    if (by == 0.0) continue;
                    if (!std::isfinite(by)) return false;
                    p.q[j] += by;
                    double* LIVEWDF_RESTRICT raw = p.raw.data();
                    double* LIVEWDF_RESTRICT gate = p.gate.data();
                    const double* LIVEWDF_RESTRICT column = &p.columns[j * m];
                    const double* LIVEWDF_RESTRICT gateColumn = &p.gateColumns[j * m];
                    for (int i = 0; i < m; ++i) raw[i] += column[i] * by;
                    if (!p.fets.empty())
                        for (int i = 0; i < m; ++i) gate[i] += gateColumn[i] * by;
                }
            }
        }
        settled = !most;
        left -= most;
        if (capSolves_) cap_.remaining -= most;
    }
    return true;
}

bool EngineStep::solveJunctionBlock(std::span<const int> block) noexcept {
    auto& p = loadedJunction_;
    const int m = static_cast<int>(p.laws.size());
    if (p.split) {
        std::fill(p.correction.begin(), p.correction.end(), 0.0);
        work_ += m;
    }
    double error = 0.0;
    int flips = 0;
    // 0.1 nA left over on a port near an open circuit is millivolts there, so a current also settles to ten Preview stops in volts.
    const auto residual = [&](int i) {
        const auto& law = p.laws[i];
        return std::abs(p.correction[i]) * (law.pole >= 0 ? 1.0 : std::max(1.0, law.resistance * (1e-8 / kPreviewTolerance)));
    };
    constexpr int usualCorrections = 8, extraCorrections = 4;
    for (int iteration = 0; iteration <= usualCorrections + extraCorrections; ++iteration) {
        const double previousError = error;
        error = 0.0;
        work_ += int(block.size()) * (tableWork + m);
        for (const int i : block) {
            auto& law = p.laws[i];
            const double* row = &p.mutual[i * m];
            const double x = p.drive[i] + dot(row, p.q.data(), m);
            if (!std::isfinite(x)) return false;
            p.raw[i] = x;
            double y, slope;
            work_ += law.card >= 0 || law.fet >= 0 || law.ota ? lawWork : 0;
            if (law.card >= 0) {
                const int c = law.card + 1;
                const double *rowBe = &p.mutual[(c - 1) * m], *rowBc = &p.mutual[c * m];
                const double ohmsBe = p.laws[c - 1].resistance, ohms = p.laws[c].resistance;
                const auto e = cardRemainder(bjts_[law.bjt], law.forward, p.q[c - 1], p.q[c], p.raw[c - 1] - ohmsBe * p.q[c - 1],
                                             p.raw[c] - ohms * p.q[c]);
                for (int j = 0; j < m; ++j) p.matrix[i * m + j] = (i == j ? 1.0 : 0.0) - e.dvbe * rowBe[j] - e.dvbc * rowBc[j];
                p.matrix[i * m + c - 1] -= e.da - e.dvbe * ohmsBe;
                p.matrix[i * m + c] -= e.dc - e.dvbc * ohms;
                p.correction[i] = e.y - p.q[i];
                error = std::max(error, std::abs(p.correction[i]));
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
                    gate = &p.voltageMap[(f.port + 1) * m];
                    const double vgs = p.open[f.port + 1] + dot(gate, p.q.data(), m);
                    const auto e = fetPoint(comp_, f.kind, f.device, vgs, vds);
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
                error = std::max(error, residual(i));
                continue;
            }
            if (law.resistor >= 0) {
                y = resistorLaw(law, x, slope);
                if (!(slope > 0.0)) return false;
            } else if (law.regenerative()) {
                // Both rails can solve the sample: the feedback carries the output on from where it stood. One flip a sample.
                const bool high = x > (1.0 + law.resistance) * opAmpVp_[law.pole];
                if (iteration && high != law.high && ++flips > 1) return false;
                law.high = high;
                y = high ? p.high[i] : p.low[i];
                slope = 0.0;
            } else if (law.pole >= 0) {
                const double gain = 1.0 / (1.0 + law.resistance);
                y = std::clamp(x * gain, p.low[i], p.high[i]);
                slope = (y > p.low[i] && y < p.high[i]) ? gain : 0.0;
            } else {
                y = law.at(x, slope);
            }
            p.correction[i] = y - p.q[i];
            error = std::max(error, residual(i));
            p.slope[i] = slope;
        }
        if (error * p.fineness <= 1e-7) break;
        if (capSolves_) {
            // The bounded pass shares its steps with this route, which goes past its own only while its error halves. Every plan
            // tried in a sample draws on the same steps, and the last `kRouteSteps` stay with the bounded pass.
            if (cap_.remaining <= kRouteSteps || (iteration >= kRouteSteps && error > .5 * previousError))
                return false;
            --cap_.remaining;
        } else if (iteration >= usualCorrections) {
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
        // A junction deep in cutoff has no slope (under a picosiemens: the cubic tables never give zero), so its row is
        // the identity: its correction is its residual, and only the other rows need elimination for the step.
        int n = 0;
        for (const int i : block) {
            const bool fet = p.laws[i].fet >= 0 || p.laws[i].ota || p.laws[i].card >= 0;
            if (!fet && std::abs(p.slope[i]) < 1e-9) continue;
            p.step[n] = fet ? p.correction[i] - dot(&p.matrix[i * m], p.correction.data(), m)
                            : p.slope[i] * dot(&p.mutual[i * m], p.correction.data(), m);
            p.active[n++] = i;
        }
        work_ += n * (n * n / 3 + 2 * n + m);
        for (int a = 0; a < n; ++a) {
            const int i = p.active[a];
            const bool fet = p.laws[i].fet >= 0 || p.laws[i].ota || p.laws[i].card >= 0;
            const double slope = p.slope[i];
            const double* LIVEWDF_RESTRICT row = &p.mutual[i * m];
            double* LIVEWDF_RESTRICT packed = &p.matrix[a * n];
            for (int b = 0; b < n; ++b) {
                const int j = p.active[b];
                packed[b] = fet ? p.matrix[i * m + j] : (i == j ? 1.0 : 0.0) - slope * row[j];
            }
        }
        ++junctionCorrections_;
        if (!detail::factorLUData(p.matrix.data(), p.pivots.data(), n)) return false;
        detail::solveLUData(p.matrix.data(), p.pivots.data(), p.step.data(), n);
        for (int a = 0; a < n; ++a) p.correction[p.active[a]] += p.step[a];
        double fraction = 1.0;
        for (const int i : block) {
            if (!std::isfinite(p.correction[i])) return false;
            if (p.laws[i].pole < 0 || p.laws[i].regenerative()) continue;
            const double dz = dot(&p.mutual[i * m], p.correction.data(), m);
            const double gain = 1.0 + p.laws[i].resistance;
            const double lo = p.low[i] * gain, hi = p.high[i] * gain, x = p.raw[i];
            if ((x < lo && x + dz > hi) || (x > hi && x + dz < lo))
                fraction = std::min(fraction, (.5 * (lo + hi) - x) / dz);
        }
        const double remaining = std::max(1, usualCorrections - iteration);
        for (const int j : block) {
            const double step = fraction * p.correction[j];
            double limit = 8.0;
            // Diode unknowns use mA. A large physical current can lie beyond
            // the distance the remaining bounded corrections could traverse.
            if (p.laws[j].diode >= 0 && std::abs(step) > limit * remaining)
                limit = std::min(8.0 * usualCorrections, std::abs(step) / remaining);
            p.q[j] += std::clamp(step, -limit, limit);
        }
    }
    return true;
}

/// What the plan left out stays out: the leak of a folded pair, cut-off junctions in cutoff, and the transistors taken as linear near their bias.
bool EngineStep::loadedJunctionsHold() noexcept {
    const auto& p = loadedJunction_;
    for (const auto& pair : p.pairs) {
        const double coupled = p.mutual[pair.index * (p.laws.size() + 1)], kilohms = p.laws[pair.index].resistance - coupled;
        const double slope = p.slope[pair.index] / (1.0 - coupled * p.slope[pair.index]);
        if (pair.leakHolds(vt_[pair.firstPort], vt_[pair.secondPort], kilohms * (1.0 - kilohms * slope))) return ++junctionRefusals_, false;
    }
    for (const auto& guard : p.reverseCutoffs) {
        const auto& b = bjts_[guard.device];
        const double vbc = (b.pnp ? -1.0 : 1.0) * (vt_[guard.port + 1] - vt_[guard.port]);
        if (!(vbc <= guard.maxVbc)) return false;
    }
    return buffersHold(p.buffers);
}

bool EngineStep::buffersHold(std::span<const Plan::Buffer> buffers, double share) const noexcept {
    for (const auto& buffer : buffers) {
        const double sign = bjts_[buffer.device].pnp ? -1.0 : 1.0;
        const double vbe = sign * vt_[buffer.port + 1], vce = vt_[buffer.port];
        if (std::abs(vbe - buffer.vbe) > share * buffer.vbeReach || std::abs(vce - buffer.vce) > share * buffer.vceReach ||
            vbe - sign * vce > .15)
            return false;
    }
    return true;
}

} // namespace wdf

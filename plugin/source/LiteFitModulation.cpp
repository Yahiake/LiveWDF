// Prepare Lite for a modulation or delay device. Its structure comes from rules over the circuit (format/CircuitMatch.h):
// the oscillator side the player runs exactly, and either the swept all-pass stages (ModulationLite) or the bucket-brigade
// chain with the sections around it (BbdLite). A section sums its paths into its target net; its recipe of filters is the one
// the shipped BBD Lites were fitted with, by the section's role.
#include "LiteFitCore.h"
#include "LitePool.h"
#include "ModulationLite.h"
#include "format/CircuitMatch.h"
#include "format/Document.h"
#include "format/Json.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <numeric>
#include <sstream>
#include <utility>

namespace livewdf::litefit {
namespace {
using namespace wdf::match;
using J = wdf::json::Value;
using Object = std::map<std::string, J>;
using Array = std::vector<J>;

const std::set<std::string> controlled{"jfet", "mosfet", "ca3080", "photores", "vca", "that2180", "dbx200"}, pots{"pot", "varres"},
    vcas{"vca", "ne570", "that2180", "dbx200"};

struct Path {
    std::string from, knob, layers;
};
struct Section {
    std::vector<Path> paths;
    std::string post, target;
};

Array strings(const std::vector<std::string>& items) { return Array(items.begin(), items.end()); }
Array numbers(std::initializer_list<double> items) { return Array(items.begin(), items.end()); }

// the oscillator side from its control nets, every ground symbol with it
std::vector<std::string> oscillatorSide(const View& v, const std::vector<int>& nets) {
    std::vector<std::string> ids;
    for (const int i : v.side(nets))
        ids.push_back(v.parts[i].id);
    for (const auto& p : v.parts)
        if (p.kind == "gnd" && std::ranges::find(ids, p.id) == ids.end())
            ids.push_back(p.id);
    return ids;
}

std::vector<int> indices(const View& v, const std::vector<std::string>& ids) {
    std::vector<int> out;
    for (const auto& id : ids)
        out.push_back(v.part(id));
    return out;
}

// "lp7000", "hp5", "id2000", "lp10000q1.3": a biquad started as that response (an id the sum of all three); "clip"; a compander
// ("cmp@o" senses its own output o, "exp" its input)
J layer(const std::string& spec) {
    if (spec == "clip")
        return Object{{"clip", numbers({.3, 0., 1.})}};
    if (spec.starts_with("cmp") || spec.starts_with("exp")) {
        const double tau = .0022;
        const J detector = Object{{"format", "livewdf-dynamics-light"}, {"removed", Array{"-"}}, {"control", Object{{"part", "-"}, {"pin", 0}}},
                                  {"sense", Object{{"part", "-"}, {"pin", 0}}}, {"highpass", Object{{"hz", 20.}, {"q", .707}}},
                                  {"peak", Object{{"hz", 1000.}, {"q", .7}}}, {"clip_volts", 1e6}, {"diode_volts", 0.}, {"diode_sharpness", 1e5},
                                  {"quiescent_volts", 0.}, {"knots", numbers({0.})}, {"slopes", numbers({1.})},
                                  {"attack", Object{{"values", numbers({tau})}}}, {"release", Object{{"values", numbers({tau})}}},
                                  {"gain", Object{{"values", numbers({1.})}}}, {"peak_gain", Object{{"values", numbers({1.})}}}};
        const bool compressor = spec.starts_with("cmp");
        return Object{{"compander", detector}, {"k", 1.}, {"e0", .01}, {"gamma", compressor ? -.5 : .5}, {"feedback", compressor}};
    }
    const auto q = spec.find('q');
    const double hz = std::stod(spec.substr(2, q - 2)), quality = q == std::string::npos ? .707 : std::stod(spec.substr(q + 1));
    const double w = 2 * std::numbers::pi * hz / 48000, cw = std::cos(w), alpha = std::sin(w) / (2 * quality), a0 = 1 + alpha;
    const auto kind = spec.substr(0, 2);
    const double lp = kind == "lp" || kind == "id", bp = kind == "bp" || kind == "id", hp = kind == "hp" || kind == "id";
    const double b0 = lp * (1 - cw) / 2 + bp * alpha + hp * (1 + cw) / 2, b1 = lp * (1 - cw) - hp * (1 + cw), b2 = lp * (1 - cw) / 2 - bp * alpha + hp * (1 + cw) / 2;
    return Object{{"biquad", numbers({b0 / a0, b1 / a0, b2 / a0, -2 * cw / a0, (1 - alpha) / a0})}};
}

Array layers(const std::string& specs) {
    Array out;
    std::istringstream in(specs);
    for (std::string spec; std::getline(in, spec, ',');)
        if (!spec.empty())
            out.push_back(layer(spec));
    return out;
}

// The all-pass sweep: controlled elements whose control terminal an oscillator drives. One element alone is a tremolo: a BbdLite
// without chips, its gain a table over the control (LiteFitDelay.cpp measures and fits it).
J allPass(const View& v) {
    const auto oscillating = v.oscillating();
    std::vector<std::string> elements;
    std::vector<int> controls;
    for (const auto& m : find(v, {{{"element", controlled, {{"@control", "lfo"}}}}, [&](const Match& m) { return oscillating[m.nets.at("lfo")]; }})) {
        elements.push_back(v.parts[m.parts.at("element")].id);
        if (std::ranges::find(controls, m.nets.at("lfo")) == controls.end())
            controls.push_back(m.nets.at("lfo"));
    }
    std::ranges::sort(elements);
    elements.erase(std::unique(elements.begin(), elements.end()), elements.end());
    if (elements.empty())
        return {};
    auto lfo = oscillatorSide(v, controls);
    const auto inCut = [&](const std::string& id) { return std::ranges::find(lfo, id) != lfo.end(); };
    // a Color: a switch in the cut ganged (same label) with one outside it
    std::string color;
    for (const auto& m : find(v, {{{"switch", {"switch_res"}, {}}}})) {
        const auto& s = v.parts[m.parts.at("switch")];
        if (color.empty() && s.user && inCut(s.id) && std::ranges::any_of(v.parts, [&](const View::Part& p) {
                return p.kind == "switch_res" && !s.label.empty() && p.label == s.label && !inCut(p.id);
            }))
            color = s.id;
    }
    // an OTA's bias pin draws current, so its node depends on the load: the cut ends at the input of the stage driving it, without
    // the resistors from that stage's output to the bias net
    auto output = v.pinOn(controls[0], indices(v, lfo));
    for (const auto& m : find(v, {{{"ota", {"ca3080"}, {{"@control", "bias"}}}, {"driver", {"opamp", "idealopamp", "vcvs", "bjt"}, {{"@in", "drive"}, {"@out", "o"}}},
                                   {"r", {"res", "varres"}, {{"@any", "o"}, {"@any", "bias"}}}},
                                  [&](const Match& m) { return m.nets.at("drive") != m.nets.at("o") && inCut(v.parts[m.parts.at("driver")].id); }})) {
        output = v.pinOn(m.nets.at("drive"), {m.parts.at("driver")});
        std::erase(lfo, v.parts[m.parts.at("r")].id);
    }
    Object lfoField{{"parts", strings(lfo)}, {"output", output}}, control;
    if (elements.size() == 1) {
        const auto step = [](int in, int out, J first, const std::string& specs) {
            Array chain{std::move(first)};
            for (auto& l : layers(specs))
                chain.push_back(std::move(l));
            chain.push_back(Object{{"gain", numbers({1., 0.})}});
            return Object{{"in", in}, {"out", out}, {"add", false}, {"layers", chain}};
        };
        return J(Object{{"kind", "bbd-lite"}, {"lfo", lfoField}, {"common_volts", 0.}, {"clock_gain", 1.}, {"chips", Array{}}, {"signals", 3}, {"output", 1},
                        {"steps", Array{step(0, 2, Object{{"gain", numbers({1., 0.})}}, "hp5,id2000,clip"),
                                        step(2, 1, Object{{"control_gain", numbers({1., 1.})}, {"lo", 0.}, {"hi", 1.}}, "lp7000,hp5")}}});
    }
    if (!color.empty())
        lfoField["color"] = color;
    // a photocell's conductance lags its lamp: the player lags the control with the cell's own times
    for (const auto& id : elements)
        if (const auto& cell = v.parts[v.part(id)].values; cell.contains("attackSeconds") || cell.contains("releaseSeconds"))
            control = Object{{"attack_s", cell.contains("attackSeconds") ? cell.at("attackSeconds") : 0.},
                             {"release_s", cell.contains("releaseSeconds") ? cell.at("releaseSeconds") : 0.}, {"lag_gamma", cell.contains("gamma") ? cell.at("gamma") : 1.}};
    return J(Object{{"kind", "modulation-lite"}, {"lfo", lfoField}, {"control", control}, {"loop", Object{{"tap", static_cast<int>(elements.size())}}}});
}

// The bucket-brigade chain: chips in signal order, the clock side, and the sections that play the circuit around them.
std::string bucketBrigade(const View& v) {
    const auto chipRule = find(v, {{{"chip", {"bbd"}, {{"in", "in"}, {"out", "out"}, {"clock", "clock"}}}}});
    if (chipRule.empty())
        return {};
    std::vector<bool> chips(v.parts.size(), false);
    for (const auto& m : chipRule)
        chips[static_cast<size_t>(m.parts.at("chip"))] = true;
    // in signal order: the next chip is the one the previous chip's output reaches first
    std::vector<Match> chain, todo;
    const auto fromIn = v.reach(v.in, chips);
    for (const auto& m : chipRule)
        (fromIn[m.nets.at("in")] >= 0 ? todo : chain).push_back(m);
    for (auto unreached = std::exchange(chain, {}); !todo.empty();) {
        const auto from = chain.empty() ? fromIn : v.reach(chain.back().nets.at("out"), chips);
        const auto next = std::ranges::min_element(todo, {}, [&](const Match& m) { const int d = from[m.nets.at("in")]; return d < 0 ? 1 << 30 : d; });
        chain.push_back(*next);
        todo.erase(next);
        if (todo.empty())
            chain.insert(chain.end(), unreached.begin(), unreached.end());
    }
    std::vector<int> clocks;
    for (const auto& m : chain)
        clocks.push_back(m.nets.at("clock"));
    std::ranges::sort(clocks);
    clocks.erase(std::unique(clocks.begin(), clocks.end()), clocks.end());
    const auto lfo = oscillatorSide(v, clocks);
    const int firstIn = chain.front().nets.at("in"), lastOut = chain.back().nets.at("out"), n = static_cast<int>(chain.size()) - 1;
    std::vector<int> afterOrder;
    const auto afterChip = v.reach(lastOut, chips, -1, &afterOrder);
    const bool feedback = afterChip[firstIn] >= 0;
    std::vector<Section> sections;
    std::string wet, sense;
    const auto chipStages = [&] {
        for (int k = 1; k <= n; ++k)
            sections.push_back({{{"u" + std::to_string(k - 1), "", "hp5"}}, "", "c" + std::to_string(k)});
    };
    if (!feedback) {
        sections.push_back({{{"x", "", "hp5,id2000,clip,lp7000,lp10000q1.3"}}, "", "c0"});
        chipStages();
        sections.push_back({{{"u" + std::to_string(n), "", "hp2,lp7000,lp10000q1.3"}}, "id2000,hp2", "y"});
        if (fromIn[v.out] >= 0)
            sections.back().paths.push_back({"x", "", "hp5,id2000"});
    } else {
        // the wet net: the farthest net after the chain that every path to the output and back to the chain passes
        int w = lastOut;
        for (const int m : afterOrder)
            if (afterChip[m] > afterChip[w])
                if (const auto without = v.reach(lastOut, chips, m); without[v.out] < 0 && without[firstIn] < 0)
                    w = m;
        std::vector<int> fromWet;
        v.reach(w, chips, -1, &fromWet);
        std::vector<bool> loop(v.supply.size(), false), toOut(v.supply.size(), false), beforeWet(v.supply.size(), false);
        for (const int m : fromWet) {
            const auto without = v.reach(m, chips, w);
            loop[m] = m != w && without[firstIn] >= 0;
            toOut[m] = m != w && without[v.out] >= 0;
        }
        for (const int m : afterOrder)
            beforeWet[m] = v.reach(m, chips)[w] >= 0;
        // regen: a pot in the loop; mix: a pot between the wet net and the output
        const auto pot = [&](const std::vector<bool>& region) {
            const auto found = find(v, {{{"pot", pots, {{"@any", "n"}}}}, [&](const Match& m) { return v.parts[m.parts.at("pot")].user && region[m.nets.at("n")]; }});
            return found.empty() ? std::string() : v.parts[found[0].parts.at("pot")].id;
        };
        const auto regen = pot(loop), mix = pot(toOut);
        // the compander: a VCA in the loop before the chain compresses, one between the chain and the wet net expands
        const auto compressor = find(v, {{{"vca", vcas, {{"in", "a"}, {"out", "b"}}}}, [&](const Match& m) {
            const int a = m.nets.at("a"), b = m.nets.at("b");
            return (loop[b] || b == firstIn) && (loop[a] || a == w);
        }});
        const bool expander = !find(v, {{{"vca", vcas, {{"in", "a"}, {"out", "b"}}}}, [&](const Match& m) {
                                   return (beforeWet[m.nets.at("b")] || m.nets.at("b") == w) && beforeWet[m.nets.at("a")];
                               }}).empty();
        std::vector<int> among{v.part(regen), v.part(mix)}, every;
        std::erase(among, static_cast<int>(v.parts.size()));
        for (int i = 0; i < static_cast<int>(v.parts.size()); ++i)
            every.push_back(i), among.push_back(i);
        wet = v.pinOn(w, among);
        const Path dry{"x", "", "hp5,id2000"}, feed{"w", regen, "hp2"};
        if (!compressor.empty()) {
            // its output o: the first voltage-driven net after the VCA, inside the loop
            std::vector<int> order;
            const auto after = v.reach(compressor[0].nets.at("b"), chips, -1, &order);
            int o = -1;
            for (const auto& p : v.parts)
                for (const auto& pin : p.pins)
                    if ((pin.flags & drives) && loop[pin.net] && after[pin.net] >= 0 && (o < 0 || std::pair(after[pin.net], pin.net) < std::pair(after[o], o)))
                        o = pin.net;
            sense = v.pinOn(o, every);
            sections.push_back({{dry, feed}, "cmp@o", "o"});
            sections.push_back({{{"o", "", "hp2,lp4000,lp6000q1.3,lp9000"}}, "", "c0"});
        } else {
            sections.push_back({{dry, feed}, "clip,lp7000,lp10000q1.3", "c0"});
        }
        chipStages();
        sections.push_back({{{"u" + std::to_string(n), "", "hp5,lp6000,lp9000q1.3,lp12000"}}, expander ? "exp,hp2" : "hp2", "w"});
        sections.push_back({{{"w", mix, "hp2"}, dry}, "hp2", "y"});
        // what feeds the chain runs last, so the loop closes through the chips' one-sample hold
        std::ranges::stable_partition(sections, [](const Section& s) { return s.target[0] != 'c'; });
    }
    if (!feedback)
        std::ranges::stable_partition(sections, [](const Section& s) { return s.target != "y"; });
    std::vector<std::string> signals{"x", "y"};
    if (feedback)
        signals.push_back("w");
    if (!sense.empty())
        signals.push_back("o");
    for (int k = 0; k <= n; ++k)
        signals.push_back("c" + std::to_string(k)), signals.push_back("u" + std::to_string(k));
    const int scratch = static_cast<int>(signals.size());
    const auto signal = [&](const std::string& name) { return static_cast<int>(std::ranges::find(signals, name) - signals.begin()); };
    Array steps, chipList;
    for (const auto& section : sections) {
        for (size_t k = 0; k < section.paths.size(); ++k) {
            const auto& path = section.paths[k];
            Array chainLayers{Object{{"gain", numbers({1., 0.})}}};
            for (auto& l : layers(path.layers))
                chainLayers.push_back(std::move(l));
            chainLayers.push_back(path.knob.empty() ? J(Object{{"gain", numbers({1., 0.})}}) : J(Object{{"knob", path.knob}, {"curve", numbers({0., .25, .5, .75, 1.})}}));
            steps.push_back(Object{{"in", signal(path.from)}, {"out", scratch}, {"add", k > 0}, {"layers", chainLayers}});
        }
        auto post = layers(section.post);
        post.push_back(Object{{"gain", numbers({1., 0.})}});
        steps.push_back(Object{{"in", scratch}, {"out", signal(section.target)}, {"add", false}, {"layers", post}});
        if (section.target[0] == 'c') {
            const auto k = section.target.substr(1);
            steps.push_back(Object{{"chip", std::stoi(k)}});
            chipList.push_back(Object{{"part", v.parts[chain[std::stoul(k)].parts.at("chip")].id}, {"in", signal("c" + k)}, {"out", signal("u" + k)},
                                      {"rest_input", 0.}});
        }
    }
    std::ranges::sort(chipList, {}, [](const J& c) { return c["in"].asDouble(); });
    return J(Object{{"kind", "bbd-lite"}, {"lfo", Object{{"parts", strings(lfo)}, {"output", v.pinOn(clocks[0], indices(v, lfo))}}},
                    {"common_volts", 0.}, {"clock_gain", 1.}, {"chips", chipList}, {"signals", scratch + 1}, {"output", signal("y")}, {"steps", steps}})
        .serialize();
}

}  // namespace

// one pole pair's lowpass, bandpass and highpass mix, log2 pole Hz, log Q (automod_allpass/fit.py coefs): the numerator stays
// well conditioned with the poles near DC
J mixed(const double* p) {
    const double w = 2 * std::numbers::pi * std::clamp(std::exp2(p[3]), .5, 20000.) / 48000, cw = std::cos(w), alpha = std::sin(w) / (2 * std::exp(p[4]));
    const double lp = (1 - cw) / 2 * p[0], hp = (1 + cw) / 2 * p[2], bp = std::sin(w) / 2 * p[1], a0 = 1 + alpha;
    return numbers({(lp + bp + hp) / a0, (2 * lp - 2 * hp) / a0, (lp - bp + hp) / a0, -2 * cw / a0, (1 - alpha) / a0});
}

namespace {

// mixed()'s chain: dL/d(b0, b1, b2, a1, a2) onto its five raw values
void mixedBackward(const double* p, const double* gc, double* g) {
    const double hz = std::exp2(p[3]), w = 2 * std::numbers::pi * std::clamp(hz, .5, 20000.) / 48000, cw = std::cos(w), sw = std::sin(w);
    const double e = std::exp(p[4]), alpha = sw / (2 * e), a0 = 1 + alpha;
    const auto c = mixed(p);
    double gn[5], gAlpha = 0;
    for (size_t i = 0; i < 5; ++i)
        gn[i] = gc[i] / a0, gAlpha -= gc[i] * c[i].asDouble() / a0;
    gAlpha -= gn[4];
    const double gLow = gn[0] + 2 * gn[1] + gn[2], gBand = gn[0] - gn[2], gHigh = gn[0] - 2 * gn[1] + gn[2];
    const double gCos = -2 * gn[3] - gLow * p[0] / 2 + gHigh * p[2] / 2, gSin = gBand * p[1] / 2 + gAlpha / (2 * e);
    g[0] += gLow * (1 - cw) / 2, g[1] += gBand * sw / 2, g[2] += gHigh * (1 + cw) / 2, g[4] -= gAlpha * alpha;
    g[3] += hz > .5 && hz < 20000. ? (cw * gSin - sw * gCos) * w * std::numbers::ln2 : 0.;
}

// the pieces trained on: count of the pool's kept pieces spread over their input levels
std::vector<int> trainingPieces(const Pool& pool, int count) {
    const Flat flat = flatten(pool);
    auto byLevel = flat.kept;
    std::ranges::stable_sort(byLevel, {}, [&](int i) { return flat.level[static_cast<size_t>(i)]; });
    const int kept = static_cast<int>(byLevel.size()), n = std::min(count, kept);
    std::vector<int> list;
    for (int i = 0; i < n; i++)
        list.push_back(byLevel[static_cast<size_t>(i * kept / n)]);
    return list;
}

double median(std::vector<double> v) {
    std::ranges::sort(v);
    return (v[(v.size() - 1) / 2] + v[v.size() / 2]) / 2;
}

// The swept stages' numbers fitted to Full over the pool: automod_allpass/fit.py's Model with its base flags, the stage signal
// terms and the LFO thump, on the core's L-BFGS with ModulationLite's backward pass. Full's control net is recorded per piece and mapped onto
// the cut's volts, which is what the player feeds: the controlled elements load that node in Full only.
Result fitAllPass(const wdf::LiveWDFDocument& document, J profile, const Pool& pool, int threads, bool callTimers, const std::atomic<bool>& cancel,
                  const std::function<void(const std::string&, double)>& report, const std::function<void(const std::string&)>& log) {
    const auto began = std::chrono::steady_clock::now();
    Result result;
    result.outcome = Result::Outcome::failed;
    std::vector<std::string> cutParts;
    for (const auto& part : profile["lfo"]["parts"].arrVal)
        cutParts.push_back(part.asString());
    const auto output = profile["lfo"]["output"].asString(), colorSwitch = profile["lfo"]["color"].asString();
    const auto name = [](const wdf::SchematicComponent& p) {
        const auto label = p.properties.find("label");
        return label != p.properties.end() && !label->second.empty() ? label->second : p.id;
    };
    const auto user = [](const wdf::SchematicComponent& p) {
        const auto internal = p.properties.find("internal");
        return p.values.contains("pos") && (internal == p.properties.end() || internal->second != "true");
    };

    // the calibration on 6 s of silence (autolite_mod.py calibrate_allpass): Full's node = a x the cut's + b, at default, each knob at
    // 0 and 1, the Color switch both ways
    auto full = document;
    full.profileSections.clear();
    full.powerAmpProfile.clear();
    auto cut = full;
    std::erase_if(cut.components, [&](const auto& p) { return p.type != "in" && p.type != "out" && std::ranges::find(cutParts, p.id) == cutParts.end(); });
    std::vector<std::pair<std::string, double>> settings{{"", 0.}};
    for (const auto& p : document.components)
        if (user(p) && std::ranges::find(settings, std::pair(name(p), 0.)) == settings.end())
            settings.insert(settings.end(), {{name(p), 0.}, {name(p), 1.}});
    const auto color = std::ranges::find(document.components, colorSwitch, &wdf::SchematicComponent::id);
    if (color != document.components.end())
        settings.insert(settings.end(), {{name(*color), 0.}, {name(*color), 1.}});
    std::vector<wdf::LiveWDFDocument> docs;
    for (const auto& [control, value] : settings)
        for (const auto* from : {&full, &cut}) {
            auto at = *from;
            for (auto& p : at.components)
                if (name(p) == control && p.type == "switch_res")
                    p.properties["select"] = std::to_string(static_cast<int>(value));
                else if (name(p) == control && p.values.contains("pos"))
                    p.values["pos"] = value;
            docs.push_back(probeAt(at, output));
        }
    const int rate = 48000, quiet = 6 * rate;
    const std::vector<float> silence(static_cast<size_t>(quiet));
    std::vector<float> volts(docs.size() * silence.size());
    std::vector<RenderJob> jobs;
    for (size_t d = 0; d < docs.size(); ++d)
        jobs.push_back({&docs[d], {}, silence.data(), volts.data() + d * silence.size()});
    report("measuring the oscillator", 0);
    if (!renderJobs(jobs, {}, quiet, threads, callTimers, cancel))
        return result.message = "the oscillator did not render", result;
    std::vector<double> ratios, means;
    for (size_t d = 0; d < docs.size(); d += 2) {
        double mean[2], swing[2];
        for (size_t w = 0; w < 2; ++w) {
            const float* v = volts.data() + (d + w) * silence.size() + rate;
            const auto [lo, hi] = std::minmax_element(v, v + quiet - rate);
            mean[w] = std::accumulate(v, v + quiet - rate, 0.) / (quiet - rate);
            swing[w] = *hi - *lo;
        }
        if (swing[1] > 1e-3)
            ratios.push_back(swing[0] / swing[1]);
        means.insert(means.end(), {mean[0], mean[1]});
    }
    const double a = ratios.empty() ? 1. : median(ratios);
    std::vector<double> offsets;
    for (size_t d = 0; d < means.size(); d += 2)
        offsets.push_back(means[d] - a * means[d + 1]);
    const double b = median(offsets);

    // Full's control net over the pieces trained on, in the cut's volts
    const auto probed = probeAt(full, output);
    const size_t length = static_cast<size_t>(pool.length), count = static_cast<size_t>(pool.pieces()), k = pool.knobs.size();
    std::vector<std::string> ids;
    std::vector<size_t> columns;
    for (size_t q = 0; q < k; ++q)
        for (const auto& p : full.components)
            if (p.values.contains("pos") && name(p) == pool.knobs[q].name)
                ids.push_back(p.id), columns.push_back(q);
    const Setting plan = setting(Kind::modulation);
    const auto train = trainingPieces(pool, plan.pieces);
    std::vector<float> recorded(count * length);
    jobs.clear();
    for (const int piece : train) {
        const auto i = static_cast<size_t>(piece);
        std::vector<double> row;
        for (const size_t q : columns)
            row.push_back(pool.positions[i * k + q]);
        jobs.push_back({&probed, row, pool.input.data() + i * length, recorded.data() + i * length});
    }
    report("recording the oscillator", .1);
    if (!renderJobs(jobs, ids, pool.length, threads, callTimers, cancel))
        return result.message = "the oscillator did not render over the pool", result;
    std::vector<double> control(recorded.size());
    for (size_t t = 0; t < control.size(); ++t)
        control[t] = (recorded[t] - b) / a;
    double lo = 1e300, hi = -1e300;
    for (const int i : train) {
        const auto [low, high] = std::minmax_element(control.begin() + i * static_cast<std::ptrdiff_t>(length), control.begin() + (i + 1) * static_cast<std::ptrdiff_t>(length));
        lo = std::min(lo, *low), hi = std::max(hi, *high);
    }
    profile["control"]["lo"] = lo;
    profile["control"]["hi"] = hi;
    // the pool holds the switches where the document ships them (POOL-SPEC rule 10), so the Lite claims no Color: a moved one plays Full
    profile["lfo"].objVal.erase("color");

    // parameters: knots, then per stage offset, Nyquist gain, signal k and q; per Color loop gain (atanh), input gain, dry, thump gain;
    // the loop highpass (log2 Hz, gain), the in, out and three thump biquads as pole-pair mixes
    const size_t stages = static_cast<size_t>(profile["loop"]["tap"].asInt()), knots = 12, perStage = knots, perColor = perStage + 4 * stages,
                 highpass = perColor + 8, in = highpass + 2, out = in + 5, thump = out + 5, level = thump + 15, size = level + 9;
    Vec x(size, 0.);
    for (size_t j = 0; j < stages; ++j)
        x[perStage + stages + j] = -1;
    for (size_t c = 0; c < 2; ++c)
        x[perColor + 2 + c] = x[perColor + 4 + c] = x[perColor + 6 + c] = 1;
    x[highpass] = std::log2(30.), x[highpass + 1] = 1;
    std::fill(x.begin() + static_cast<std::ptrdiff_t>(level), x.end(), 1.);
    // a user pot outside the cut scales the output through a curve over its position (fit.py --out-knob)
    const auto audioPot = std::ranges::find_if(document.components, [&](const auto& p) { return user(p) && std::ranges::find(cutParts, p.id) == cutParts.end(); });
    const bool scaled = audioPot != document.components.end();
    const size_t levelColumn = scaled ? static_cast<size_t>(std::ranges::find(pool.knobs, name(*audioPot), &Knob::name) - pool.knobs.begin()) : k;
    for (const auto& [at, hz] : {std::pair{in, 20.}, {out, 5.}, {thump, 1.}, {thump + 5, 8.}, {thump + 10, 2.}})
        x[at + 2] = at < thump, x[at + 3] = std::log2(hz), x[at + 4] = std::log(at < thump ? .5 : .7);
    const auto range = [&](size_t from, size_t n) { return Array(x.begin() + static_cast<std::ptrdiff_t>(from), x.begin() + static_cast<std::ptrdiff_t>(from + n)); };
    const auto json = [&](const Vec& p) {
        x = p;
        profile["control"]["knots_log2_hz"] = range(0, knots);
        profile["stages"] = Object{{"offset_log2", range(perStage, stages)}, {"nyquist_gain", range(perStage + stages, stages)},
                                   {"signal_k", range(perStage + 2 * stages, stages)}, {"signal_q", range(perStage + 3 * stages, stages)}};
        profile["loop"]["g"] = numbers({.98 * std::tanh(p[perColor]), .98 * std::tanh(p[perColor + 1])});
        profile["loop"]["input_gain"] = range(perColor + 2, 2);
        profile["loop"]["highpass_hz_gain"] = numbers({std::exp2(p[highpass]), p[highpass + 1]});
        profile["dry"] = range(perColor + 4, 2);
        profile["in_biquad"] = mixed(&p[in]);
        profile["out_biquad"] = mixed(&p[out]);
        profile["thump"] = Object{{"biquads", Array{mixed(&p[thump]), mixed(&p[thump + 5]), mixed(&p[thump + 10])}}, {"gain", range(perColor + 6, 2)}};
        if (scaled)
            profile["out_knob"] = Object{{"part", audioPot->id}, {"curve", range(level, 9)}, {"default", audioPot->values.at("pos")}};
        return profile.serialize();
    };
    // the loss: squared error after the lead-in, each piece over its own power, down to 15 dB under the mean (fit.py loss_terms)
    std::vector<double> weight(count), lagged(control.size());
    double meanPower = 0;
    ModulationLite lagging;
    lagging.load(json(x));
    lagging.prepare(rate);
    for (const int i : train) {
        const float* y = pool.target.data() + static_cast<size_t>(i) * length;
        weight[static_cast<size_t>(i)] = std::inner_product(y + leadIn, y + length, y + leadIn, 0.) / static_cast<double>(length - leadIn);
        meanPower += weight[static_cast<size_t>(i)] / static_cast<double>(train.size());
        lagging.reset();
        for (size_t t = static_cast<size_t>(i) * length; t < (static_cast<size_t>(i) + 1) * length; ++t)
            lagged[t] = lagging.lag(control[t]);
    }
    for (auto& w : weight)
        w = 1 / (std::max(w, .03 * meanPower) * static_cast<double>((length - leadIn) * train.size()));
    // one piece from reset: weighted sums of e^2, y target and y^2; with g, dL/d of the model's values added to g
    std::vector<std::vector<double>> tapes(static_cast<size_t>(std::max(threads, 1)));
    const auto play = [&](ModulationLite lite, size_t i, std::vector<double>* tape, std::vector<double>* g) {
        const std::atomic<float> position{levelColumn < k ? pool.positions[i * k + levelColumn] : 0.f};
        if (scaled && levelColumn < k)
            lite.bindKnob(audioPot->id, &position);
        if ((lite.tape = tape))
            tape->clear();
        const float *input = pool.input.data() + i * length, *target = pool.target.data() + i * length;
        std::array<double, 3> sums{};
        std::vector<double> gy(g != nullptr ? length : 0);
        for (size_t t = 0; t < length; ++t)
            if (const double y = lite.step(input[t], lagged[i * length + t], control[i * length + t], 0), e = y - target[t]; t >= leadIn) {
                sums[0] += e * e * weight[i], sums[1] += y * target[t] * weight[i], sums[2] += y * y * weight[i];
                if (g != nullptr)
                    gy[t] = 2 * e * weight[i];
            }
        if (g != nullptr)
            lite.backward(gy.data(), *g);
        return sums;
    };

    // the start: the best straight log-frequency sweep and dry sign on a few pieces (fit.py's init sweep), each at its least-squares
    // output level, which also takes the input polarity
    std::vector<Vec> starts;
    for (const double low : {30., 60., 120., 250., 500.})
        for (const double high : {500., 1000., 2000., 4000., 8000., 16000.})
            for (const double dry : {1., -1.}) {
                auto s = x;
                for (size_t i = 0; i < knots; ++i)
                    s[i] = std::log2(low) + (std::log2(high) - std::log2(low)) * static_cast<double>(i) / (knots - 1);
                s[perColor + 4] = s[perColor + 5] = dry;
                starts.push_back(s);
            }
    std::vector<int> few;
    for (size_t i = 0; i < train.size(); i += std::max<size_t>(1, train.size() / 32))
        few.push_back(train[i]);
    report("fitting the swept stages", .2);
    std::vector<ModulationLite> lites(starts.size());
    for (size_t v = 0; v < starts.size(); ++v)
        lites[v].load(json(starts[v])), lites[v].prepare(rate);
    std::vector<std::array<double, 3>> each(starts.size() * few.size());
    parallel(threads, each.size(), &cancel, [&](size_t, size_t job) {
        each[job] = play(lites[job / few.size()], static_cast<size_t>(few[job % few.size()]), nullptr, nullptr);
        return true;
    });
    std::vector<double> zy(starts.size()), zz(starts.size()), fits(starts.size());
    for (size_t job = 0; job < each.size(); ++job)
        zy[job / few.size()] += each[job][1], zz[job / few.size()] += each[job][2];
    for (size_t v = 0; v < starts.size(); ++v)
        fits[v] = zz[v] > 0 && std::isfinite(zy[v]) ? -zy[v] * zy[v] / zz[v] : 0.;
    const auto best = static_cast<size_t>(std::ranges::min_element(fits) - fits.begin());
    Vec start = starts[best];
    for (size_t j = 0; j < 3; ++j)
        start[out + j] *= zz[best] > 0 ? zy[best] / zz[best] : 1.;

    // the loss and its gradient through the model's backward pass, mapped onto the raw parameters
    const auto loss = [&](const Vec& p, Vec* gradient) {
        ModulationLite lite;
        if (gradient != nullptr)
            gradient->assign(p.size(), 0.);
        if (!lite.load(json(p)))
            return 1e30;
        lite.prepare(rate);
        const size_t n = lite.gradientSize();
        std::vector<std::vector<double>> g(gradient != nullptr ? train.size() : 0, std::vector<double>(n));
        std::vector<double> sums(train.size());
        parallel(threads, train.size(), &cancel, [&](size_t thread, size_t job) {
            sums[job] = play(lite, static_cast<size_t>(train[job]), gradient ? &tapes[thread] : nullptr, gradient ? &g[job] : nullptr)[0];
            return true;
        });
        const double total = std::accumulate(sums.begin(), sums.end(), 0.);
        if (gradient == nullptr)
            return std::isfinite(total) ? total : 1e30;
        std::vector<double> m(n);
        for (const auto& piece : g)
            std::ranges::transform(m, piece, m.begin(), std::plus<>());
        if (!std::isfinite(total) || !std::ranges::all_of(m, [](double v) { return std::isfinite(v); }))
            return 1e30;
        auto& gp = *gradient;
        const double* scalar = &m[perColor];
        std::copy(m.begin(), m.begin() + static_cast<std::ptrdiff_t>(perColor), gp.begin());
        gp[perColor] = scalar[0] * .98 * (1 - std::pow(std::tanh(p[perColor]), 2));
        gp[perColor + 2] = scalar[1], gp[perColor + 4] = scalar[2], gp[perColor + 6] = scalar[3];
        const double pole = std::exp(-2 * std::numbers::pi * std::exp2(p[highpass]) / rate);
        gp[highpass] = scalar[4] * pole * std::log(pole) * std::numbers::ln2, gp[highpass + 1] = scalar[5];
        for (const auto& [at, i] : {std::pair{in, 0}, {out, 1}, {thump, 2}, {thump + 5, 3}, {thump + 10, 4}})
            mixedBackward(&p[at], scalar + 6 + 5 * i, &gp[at]);
        if (scaled)
            std::copy(m.begin() + static_cast<std::ptrdiff_t>(perColor + 31), m.end(), gp.begin() + static_cast<std::ptrdiff_t>(level));
        return total;
    };
    const double startLoss = loss(start, nullptr);
    const Vec fitted = lbfgs([&](const Vec& p, Vec& g) { return loss(p, &g); }, start, plan.iterations,
                             [&](int it, double, int) { report("fitting the swept stages", .2 + .8 * it / plan.iterations); });
    if (cancel)
        return result.outcome = Result::Outcome::cancelled, result;
    log("modulation fit: control = (Full's " + output + " - " + std::to_string(b) + " V) / " + std::to_string(a) + ", loss " +
        std::to_string(10 * std::log10(startLoss)) + " dB at the start, " + std::to_string(10 * std::log10(loss(fitted, nullptr))) + " dB fitted, " +
        std::to_string(std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count()) + " s");
    result.profileJson = json(fitted);
    result.outcome = Result::Outcome::ok;
    report("done", 1);
    return result;
}

}  // namespace

bool tremolo(const wdf::LiveWDFDocument& document) { return allPass(view(document))["kind"].asString() == "bbd-lite"; }

Result prepareModulationLite(const wdf::LiveWDFDocument& document, const Pool& pool, int threads, bool callTimers, const std::atomic<bool>& cancel,
                             const std::function<void(const std::string&, double)>& report, const std::function<void(const std::string&)>& log) {
    Result result;
    const auto v = view(document);
    result.profileJson = bucketBrigade(v);
    const auto swept = allPass(v);
    if (result.profileJson.empty() && swept["kind"].asString() == "bbd-lite")
        result.profileJson = swept.serialize();
    if (!result.profileJson.empty()) {
        if (log)
            log("structure only: the numbers are starts, not fitted yet");
        result.outcome = Result::Outcome::ok;
        return result;
    }
    if (swept.objVal.empty()) {
        result.outcome = Result::Outcome::failed;
        result.message = "no swept stages or bucket-brigade chain in the circuit";
        return result;
    }
    return fitAllPass(document, swept, pool, threads, callTimers, cancel, report, log);
}

}  // namespace livewdf::litefit

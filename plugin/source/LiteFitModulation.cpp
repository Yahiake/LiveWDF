// Prepare Lite for a modulation or delay device. Its structure comes from rules over the circuit (format/CircuitMatch.h):
// the oscillator side the player runs exactly, and either the swept all-pass stages (ModulationLite) or the bucket-brigade
// chain with the sections around it (BbdLite). A section sums its paths into its target net; its recipe of filters is the one
// the shipped BBD Lites were fitted with, by the section's role.
#include "LitePool.h"
#include "format/CircuitMatch.h"
#include "format/Document.h"
#include "format/Json.h"

#include <algorithm>
#include <cmath>
#include <numbers>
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

// The all-pass sweep: controlled elements whose control terminal an oscillator drives.
std::string allPass(const View& v) {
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
    if (elements.size() < 2)
        return {};
    const auto lfo = oscillatorSide(v, controls);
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
    const int stages = static_cast<int>(elements.size()), colors = color.empty() ? 1 : 2;
    Object lfoField{{"parts", strings(lfo)}, {"output", v.pinOn(controls[0], indices(v, lfo))}};
    if (!color.empty())
        lfoField["color"] = color;
    const auto each = [&](double value, int count) { return Array(static_cast<size_t>(count), value); };
    const J identity = numbers({1., 0., 0., 0., 0.});
    return J(Object{{"kind", "modulation-lite"}, {"lfo", lfoField},
                    {"control", Object{{"lo", 0.}, {"hi", 1.}, {"knots_log2_hz", each(std::log2(1000.), 12)}}},
                    {"stages", Object{{"offset_log2", each(0., stages)}, {"nyquist_gain", each(-1., stages)}, {"signal_k", each(0., stages)},
                                      {"signal_q", each(0., stages)}}},
                    {"loop", Object{{"tap", stages}, {"g", each(0., colors)}, {"input_gain", each(1., colors)}, {"highpass_hz_gain", numbers({30., 1.})}}},
                    {"in_biquad", identity}, {"out_biquad", identity}, {"dry", 1.},
                    {"thump", Object{{"biquads", Array(3, numbers({0., 0., 0., 0., 0.}))}, {"gain", each(0., colors)}}}})
        .serialize();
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
            chainLayers.push_back(path.knob.empty() ? J(Object{{"gain", numbers({1., 0.})}}) : J(Object{{"knob", path.knob}, {"curve", numbers({1., 1., 1., 1., 1.})}}));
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

Result prepareModulationLite(const wdf::LiveWDFDocument& document, const std::function<void(const std::string&)>& log) {
    Result result;
    const auto v = view(document);
    result.profileJson = bucketBrigade(v);
    if (result.profileJson.empty())
        result.profileJson = allPass(v);
    result.outcome = result.profileJson.empty() ? Result::Outcome::failed : Result::Outcome::ok;
    result.message = result.profileJson.empty() ? "no swept stages or bucket-brigade chain in the circuit" : "";
    if (log && !result.profileJson.empty())
        log("structure only: the numbers are starts, not fitted yet");
    return result;
}

}  // namespace livewdf::litefit

// Prepare Lite for a dynamics device: the sidechain shape of fit-tools/autolite_dyn.py, in process. The cut is the product's
// dynamics section (SectionDetect.cpp detectDynamics): its nonlinear parts go, its passives stay, and a rail on the held control
// net plays DynamicsLight. The sidechain reads the deepest net from the section's edge, through the kept parts, whose voltage
// the cut leaves as Full has it (a soft tone, rail at rest). A knob takes the law it moves most on Full's control (bursts at
// its ends) unless the cut's sense still follows it. The detector is fitted teacher-forced on Full's sense and control volts
// over the pool, the loss weighted by the gain element's measured law (Thompson and Heilemann 2026 train on the control volts).
#include "DynamicsLight.h"
#include "LiteFitCore.h"
#include "LitePool.h"
#include "format/Document.h"
#include "format/PartLibrary.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <numeric>
#include <optional>
#include <set>
#include <span>
#include <sstream>

namespace livewdf::litefit {
namespace {
constexpr int rate = 48000, features = 11, lawCount = 4;
constexpr double knots[] = {0., .02, .05, .1, .2, .4, .8, 1.6, 3.2, 6.4};
constexpr const char* laws[] = {"attack", "release", "gain", "peak_gain"};

using Doc = wdf::LiveWDFDocument;
using Pin = std::pair<std::string, int>;

double median(std::vector<float> v) {
    std::ranges::nth_element(v, v.begin() + std::ssize(v) / 2);
    return v[v.size() / 2];
}

double meanSquare(const float* y, int n) {
    double sum = 0;
    for (int i = 0; i < n; ++i)
        sum += static_cast<double>(y[i]) * y[i];
    return sum / n;
}

std::vector<float> tones(std::initializer_list<std::pair<double, double>> amplitudeHz, int samples) {
    std::vector<float> x(static_cast<size_t>(samples));
    for (int i = 0; i < samples; ++i)
        for (const auto& [a, hz] : amplitudeHz)
            x[static_cast<size_t>(i)] += static_cast<float>(a * std::sin(2 * std::numbers::pi * hz * i / rate));
    return x;
}

struct Trace {
    double rest, steady, low, soft, rise, fall;
    bool fresh;  // the loud burst found the control at rest: a long release still under way makes its rise mean nothing
};
}  // namespace

std::vector<double> gainLaw(const std::function<wdf::LiveWDFDocument(double)>& heldAt, double from, double width, int grid, int threads, bool callTimers,
                            const std::atomic<bool>& cancel) {
    constexpr int lawSamples = rate / 2;
    const auto tone = tones({{.02, 1000.}}, lawSamples);
    std::vector<Doc> held;
    for (int g = 0; g < grid; ++g)
        held.push_back(heldAt(from + width * g / (grid - 1)));
    std::vector<float> lawOut(static_cast<size_t>(grid * lawSamples));
    std::vector<RenderJob> jobs;
    for (int g = 0; g < grid; ++g)
        jobs.push_back({&held[static_cast<size_t>(g)], {}, tone.data(), lawOut.data() + g * lawSamples});
    if (!renderJobs(jobs, {}, lawSamples, threads, callTimers, cancel))
        return {};
    std::vector<double> lawDb(static_cast<size_t>(grid));
    for (int g = 0; g < grid; ++g)
        lawDb[static_cast<size_t>(g)] = 10 * std::log10(meanSquare(lawOut.data() + g * lawSamples + lawSamples * 3 / 4, lawSamples / 4) + 1e-20);
    return lawDb;
}

Result prepareDynamicsLite(const Doc& document, const wdf::ProfileSection& given, const Pool& pool, int threads, bool callTimers,
                           const std::atomic<bool>& cancel, const std::function<void(const std::string&, double)>& report,
                           const std::function<void(const std::string&)>& say) {
    Result result;
    const auto log = [&](const std::string& line) { if (say) say(line); };
    Doc doc = document;
    doc.powerAmpProfile.clear();
    doc.profileSections.clear();
    auto section = given;
    for (const auto& found : document.detectedSections())
        if (found.type == "dynamics" && !found.parts.empty() && (section.parts.empty() || section.ports.empty()))
            section = found;
    const auto control = std::ranges::find(section.ports, std::string("control"), &wdf::ProfileSection::Port::role);
    if (section.parts.empty() || control == section.ports.end()) {
        result.message = "the circuit has no sidechain the product can cut";
        return result;
    }
    // the cut: the section's nonlinear parts go
    const auto& parts = doc.components;
    const auto member = [&](const auto& p) { return std::ranges::find(section.parts, p.id) != section.parts.end(); };
    const auto removed = [&](const auto& p) {
        static const std::set<std::string> linear{"res", "cap", "ind", "pot", "varres", "ctrlres", "switch_res"};
        return member(p) && !linear.contains(p.type);
    };
    std::vector<std::string> gone;
    for (const auto& p : parts)
        if (removed(p))
            gone.push_back(p.id);
    const auto netOf = [&](const std::string& id, const std::string& pin) { return std::ranges::find(parts, id, &wdf::SchematicComponent::id)->pins.at(pin); };
    const auto controlNet = netOf(control->part, control->pin);
    // a kept part's pin on the net, for the control the gain element's
    const auto pinOn = [&](const std::string& net, bool gainFirst) {
        static const std::set<std::string> gain{"photores", "vca", "that2180", "dbx200", "ca3080", "jfet", "mosfet", "triode", "pentode"};
        std::optional<std::tuple<bool, std::string, int>> best;
        for (const auto& p : parts) {
            const auto& names = editor::partPins(p);
            for (size_t i = 0; i < names.size(); ++i)
                if (!removed(p) && p.pins.contains(names[i]) && p.pins.at(names[i]) == net && p.type != "gnd" && p.type != "net_label" && p.type != "in" &&
                    p.type != "out" && p.type != "scope")
                    if (const std::tuple candidate{gainFirst && !gain.contains(p.type), p.id, static_cast<int>(i)}; !best || candidate < *best)
                        best = candidate;
        }
        return best ? Pin{std::get<1>(*best), std::get<2>(*best)} : Pin{};
    };
    const Pin controlPin = pinOn(controlNet, true);
    // sense candidates: from the section's edge through its kept parts, never across the control or a supply
    std::set<std::string> supply{doc.groundNode};
    for (const auto& p : parts)
        if (p.type == "rail")
            for (const auto& [_, net] : p.pins)
                supply.insert(net);
    std::vector<std::string> order;
    for (const auto& port : section.ports)
        if (port.role == "sense" && std::ranges::find(order, netOf(port.part, port.pin)) == order.end())
            order.push_back(netOf(port.part, port.pin));
    for (size_t at = 0; at < order.size() && order.size() < 8; ++at)
        for (const auto& p : parts)
            if (member(p) && !removed(p) && std::ranges::any_of(p.pins, [&](const auto& pin) { return pin.second == order[at]; }))
                for (const auto& [_, net] : p.pins)
                    if (net != controlNet && !supply.contains(net) && std::ranges::find(order, net) == order.end() && order.size() < 8)
                        order.push_back(net);
    if (controlPin.first.empty() || order.empty()) {
        result.message = "the sidechain's control or sense has no kept part";
        return result;
    }
    const auto cutAt = [&](double volts) {
        Doc light;
        std::string error;
        doc.makeDynamicsLightDocument(gone, controlPin.first, controlPin.second, volts, "LIGHT_CONTROL", light, error);
        return light;
    };
    report("measuring the sidechain", 0);

    // the rest volts, then each candidate in Full and in the cut on a soft tone
    const int soft = rate;
    const auto x = tones({{.01, 150.}, {.01, 1000.}, {.01, 4000.}}, soft);
    std::vector<Doc> docs{probeAt(doc, controlPin)};
    std::vector<float> y(static_cast<size_t>(soft));
    if (!renderJobs({{&docs[0], {}, x.data(), y.data()}}, {}, soft, 1, callTimers, cancel))
        return result.message = "the circuit did not render", result;
    const double rest = median({y.begin() + soft / 2, y.end()});
    const Doc restCut = cutAt(rest);
    std::vector<Pin> candidates;
    std::vector<std::string> nets;
    for (const auto& net : order)
        if (const auto pin = pinOn(net, false); !pin.first.empty())
            candidates.push_back(pin), nets.push_back(net), docs.push_back(probeAt(doc, pin)), docs.push_back(probeAt(restCut, pin));
    std::vector<RenderJob> jobs;
    y.assign(docs.size() * soft, 0.f);
    for (size_t d = 1; d < docs.size(); ++d)
        jobs.push_back({&docs[d], {}, x.data(), y.data() + d * soft});
    if (!renderJobs(jobs, {}, soft, threads, callTimers, cancel))
        return result.message = "the cut did not render", result;
    Pin sense = candidates.front();
    std::string choice;
    for (size_t c = 0; c < candidates.size(); ++c) {
        const float* full = y.data() + (1 + 2 * c) * soft + soft / 2;
        const float* cut = full + soft;
        double meanFull = 0, meanCut = 0, power = 0, miss = 0;
        for (int i = 0; i < soft / 2; ++i)
            meanFull += full[i] / (soft / 2.), meanCut += cut[i] / (soft / 2.);
        for (int i = 0; i < soft / 2; ++i)
            power += std::pow(full[i] - meanFull, 2), miss += std::pow(cut[i] - meanCut - full[i] + meanFull, 2);
        const double db = 10 * std::log10(miss / (power + 1e-30) + 1e-12);
        const bool clean = std::ranges::none_of(parts, [&](const auto& p) {
            return removed(p) && std::ranges::any_of(p.pins, [&](const auto& pin) { return pin.second == nets[c]; });
        });
        choice += " " + candidates[c].first + "." + std::to_string(candidates[c].second) + " " + std::to_string(static_cast<int>(db)) + " dB";
        if (db < -20 && power > 1e-12 * soft / 2 && clean)
            sense = candidates[c];
    }
    log("dynamics: removed " + std::to_string(gone.size()) + " parts, control " + controlPin.first + "." + std::to_string(controlPin.second) +
        " at rest " + std::to_string(rest) + " V, sense " + sense.first + "." + std::to_string(sense.second) + " of" + choice);
    const Doc senseFull = probeAt(doc, sense), controlFull = docs[0], senseCut = probeAt(restCut, sense);

    // the pool's pieces again at the control and the sense
    const size_t piece = static_cast<size_t>(pool.length);
    const size_t k = pool.knobs.size(), n = static_cast<size_t>(pool.pieces());
    // every player knob, the pool's dead ones too: a time knob does nothing on the pool probe's loudest second
    struct Player {
        std::string name;
        std::vector<std::string> members;
        double defaultValue;
        size_t column;  // in the pool, k: not in it
    };
    std::vector<Player> knobs;
    for (const auto& p : parts)
        if (p.values.contains("pos") && (!p.properties.contains("internal") || p.properties.at("internal") != "true")) {
            const auto name = p.properties.contains("label") && !p.properties.at("label").empty() ? p.properties.at("label") : p.id;
            auto knob = std::ranges::find(knobs, name, &Player::name);
            if (knob == knobs.end())
                knob = knobs.insert(knobs.end(), {name, {}, p.values.at("pos"),
                                                  static_cast<size_t>(std::ranges::find(pool.knobs, name, &Knob::name) - pool.knobs.begin())});
            knob->members.push_back(p.id);
        }
    const auto position = [&](size_t q, size_t i) { return knobs[q].column < k ? pool.positions[i * k + knobs[q].column] : knobs[q].defaultValue; };
    std::vector<std::string> ids;
    for (const auto& knob : knobs)
        ids.insert(ids.end(), knob.members.begin(), knob.members.end());
    const auto row = [&](const std::function<double(size_t)>& at) {
        std::vector<double> values;
        for (size_t q = 0; q < knobs.size(); ++q)
            values.insert(values.end(), knobs[q].members.size(), at(q));
        return values;
    };
    std::vector<float> volts(2 * n * piece);
    jobs.clear();
    for (size_t i = 0; i < 2 * n; ++i)
        jobs.push_back({i < n ? &controlFull : &senseFull, row([&](size_t q) { return position(q, i % n); }),
                        pool.input.data() + i % n * piece, volts.data() + i * piece});
    if (!renderJobs(jobs, ids, pool.length, threads, callTimers, cancel))
        return result.message = "the pool did not render at the sidechain", result;
    const float *controlVolts = volts.data(), *senseVolts = volts.data() + n * piece;
    report("measuring the knobs", .6);

    // each knob's law: Full's control and the cut's sense on bursts at its ends (autolite_dyn.py roles), and the control halfway
    const int marks[] = {0, rate / 2, rate * 11 / 10, rate * 31 / 10, rate * 37 / 10, rate * 57 / 10, rate * 63 / 10, rate * 83 / 10};
    const size_t length = static_cast<size_t>(marks[7]);
    std::vector<float> burst(length);
    for (const auto [from, a, hz] : {std::tuple{1, .03, 1000.}, {3, .5, 1000.}, {5, .5, 150.}})
        for (int i = 0; i < rate * 6 / 10; ++i)
            burst[static_cast<size_t>(marks[from] + i)] = static_cast<float>(a * std::sin(2 * std::numbers::pi * hz * i / rate) *
                                                                             std::min({1., i / 96., (rate * 6 / 10 - i) / 96.}));
    // each knob's bursts at the pool's row where Full's control moves most, the base at the defaults: at a compressor's default threshold its
    // time knobs do nothing
    size_t busiest = 0;
    double most = -1;
    for (size_t i = 0; i < n; ++i) {
        std::vector<float> c(controlVolts + i * piece + leadIn, controlVolts + (i + 1) * piece);
        std::ranges::nth_element(c, c.begin() + c.size() * 95 / 100);
        const double high = c[c.size() * 95 / 100];
        std::ranges::nth_element(c, c.begin() + c.size() * 5 / 100);
        if (std::abs(high - c[c.size() * 5 / 100]) > most)
            most = std::abs(high - c[c.size() * 5 / 100]), busiest = i;
    }
    const auto at = [&](size_t knob, double v) { return row([&](size_t q) { return q == knob ? v : position(q, busiest); }); };
    std::vector<float> traces((1 + 5 * knobs.size()) * length);
    jobs = {{&controlFull, row([&](size_t q) { return knobs[q].defaultValue; }), burst.data(), traces.data()}};
    for (size_t q = 0; q < 5 * knobs.size(); ++q)
        jobs.push_back({q % 5 % 4 < 2 ? &controlFull : &senseCut, at(q / 5, q % 5 == 4 ? .5 : q % 2), burst.data(), traces.data() + (1 + q) * length});
    if (!renderJobs(jobs, ids, static_cast<int>(length), threads, callTimers, cancel))
        return result.message = "the knob probe did not render", result;
    std::vector<Trace> measured;
    for (size_t trace = 0; trace < 1 + 5 * knobs.size(); ++trace) {
        const float* c = traces.data() + trace * length;
        Trace t{median({c + marks[0] + 4800, c + marks[1]}), median({c + marks[4] - 4800, c + marks[4]}), median({c + marks[6] - 4800, c + marks[6]}),
                median({c + marks[2] - 4800, c + marks[2]}), 0, 0, false};
        const double span = t.steady - t.rest;
        t.fresh = std::abs(c[marks[3] - 1] - t.rest) < .1 * std::abs(span);
        for (int i = marks[3]; std::abs(span) > 1e-6 && i < marks[4] && t.rise <= 0; ++i)
            t.rise = (c[i] - t.rest) / span > .63 ? std::max(1, i - marks[3]) / double(rate) : 0;
        // the fall from where the control leaves its level, so a gate's hold does not read as release
        int leaves = marks[4];
        for (int i = marks[4]; std::abs(span) > 1e-6 && i < marks[5] && t.fall <= 0; ++i) {
            leaves = (c[i] - t.rest) / span > .9 ? i : leaves;
            t.fall = (c[i] - t.rest) / span < .37 || i + 1 == marks[5] ? std::max(1, i - leaves) / double(rate) : 0;
        }
        measured.push_back(t);
    }
    const auto measure = [&](size_t trace) { return measured[trace]; };
    const Trace base = measure(0);
    double swing = 1e-9;
    for (size_t q = 0; q < knobs.size(); ++q)
        for (const size_t end : {1 + 5 * q, 2 + 5 * q})
            swing = std::max({swing, std::abs(measure(end).steady - measure(end).rest), std::abs(base.steady - base.rest)});
    std::array<size_t, lawCount> lawKnob;
    lawKnob.fill(knobs.size());
    std::array<double, lawCount> lawStart{std::max(base.rise, 2e-5), std::max(base.fall, 1e-3), 1, 1};
    std::vector<std::tuple<bool, double, size_t, std::array<double, lawCount + 1>>> scored;
    for (size_t q = 0; q < knobs.size(); ++q) {
        const auto a = measure(1 + 5 * q), b = measure(2 + 5 * q);
        const auto db = [&](size_t trace) { return 10 * std::log10(meanSquare(traces.data() + trace * length + marks[3], marks[4] - marks[3]) + 1e-20); };
        const bool carried = std::abs(db(3 + 5 * q) - db(4 + 5 * q)) > 1, pooled = knobs[q].column < k;
        const bool moves = std::min(std::abs(a.steady - a.rest), std::abs(b.steady - b.rest)) > .05 * swing;
        const auto lg = [&](double u, double v) { return moves ? std::abs(std::log(std::max(u, 2e-5) / std::max(v, 2e-5))) : 0.; };
        // a knob the pool leaves at its default can only set times, from the bursts
        const std::array<double, lawCount + 1> s{a.fresh && b.fresh ? lg(a.rise, b.rise) : 0, lg(a.fall, b.fall), pooled * std::max(std::abs(a.steady - b.steady), std::abs(a.soft - b.soft)) / swing * 2,
                                                 pooled * std::abs((a.low - a.rest) - (b.low - b.rest) - (a.steady - b.steady)) / swing * 2,
                                                 pooled * std::abs(a.rest - b.rest) / swing * 4};
        scored.emplace_back(carried, -std::ranges::max(s), q, s);
    }
    std::ranges::sort(scored);
    std::string roles;
    std::array<bool, lawCount + 1> taken{};
    for (const auto& [carried, _, q, s] : scored) {
        std::vector<int> ranked;
        for (int l = 0; l <= lawCount; ++l)
            if (s[static_cast<size_t>(l)] > .1)
                ranked.push_back(l);
        std::ranges::sort(ranked, [&](int u, int v) { return s[static_cast<size_t>(u)] > s[static_cast<size_t>(v)]; });
        if (carried && ranked.size() > 1)
            ranked.resize(1);
        const auto law = std::ranges::find_if(ranked, [&](int l) { return !taken[static_cast<size_t>(l)]; });
        const auto& name = knobs[q].name;
        roles += " " + name + ": " + (law != ranked.end() ? *law == lawCount ? "rest (no law)" : laws[*law] : carried ? "sense" : "none") + ",";
        if (law != ranked.end() && !taken[static_cast<size_t>(*law)]) {
            taken[static_cast<size_t>(*law)] = true;
            if (*law < lawCount)
                lawKnob[static_cast<size_t>(*law)] = q;
        }
    }
    log("dynamics laws:" + roles + " attack " + std::to_string(base.rise) + " s, release " + std::to_string(base.fall) + " s");

    // the gain element's law: a soft tone through the cut at volts across Full's control range
    std::vector<float> sorted;
    for (size_t i = 0; i < n; ++i)
        sorted.insert(sorted.end(), controlVolts + i * piece + leadIn, controlVolts + (i + 1) * piece);
    std::ranges::sort(sorted);
    const double low = sorted[sorted.size() / 200], high = sorted[sorted.size() - 1 - sorted.size() / 200], span = std::max(high - low, 1e-6);
    sorted = {};
    constexpr int grid = 12;
    // floored 60 dB under the top as autolite_dyn.py did: a closed gate's cliff to the noise floor outweighs the open level
    const auto law = [&](double from, double width) {
        auto db = gainLaw(cutAt, from, width, grid, threads, callTimers, cancel);
        for (const double top = db.empty() ? 0 : std::ranges::max(db); auto& v : db)
            v = std::max(v, top - 60);
        return db;
    };
    const auto lawDb = law(low - .05 * span, 1.1 * span);
    if (lawDb.empty())
        return result.message = "the gain law did not render", result;
    // the loss in dB of gain to first order: each sample weighs the law's slope squared, plus 10 dB per swing at a tenth
    const double step = 1.1 * span / (grid - 1);
    const auto slopeAt = [&](double v) {
        const int g = std::clamp(static_cast<int>((v - low + .05 * span) / step), 0, grid - 2);
        return (lawDb[static_cast<size_t>(g) + 1] - lawDb[static_cast<size_t>(g)]) / step;
    };
    std::vector<float> weight(n * piece);
    for (size_t i = 0; i < n * piece; ++i)
        weight[i] = static_cast<float>(std::pow(slopeAt(controlVolts[i]), 2) + .1 * std::pow(10 / span, 2));
    report("fitting the sidechain", .75);

    // the fit: law tables (three points on a knob, else one), the clip, the peak frequency (all in logs) and the diode drop by the core's L-BFGS, and per
    // candidate the control map by sign-constrained weighted least squares, from the control Full rests at in silence: the pool holds none
    std::vector<int> first;
    std::vector<double> start;
    double senseTop = 1e-9;
    for (size_t i = 0; i < n * piece; i += 7)
        senseTop = std::max(senseTop, static_cast<double>(std::abs(senseVolts[i])));
    lawStart[2] = 2 / senseTop;
    const auto pooled = [&](size_t l) { return lawKnob[l] < knobs.size() && knobs[lawKnob[l]].column < k; };
    for (size_t l = 0; l < lawCount; ++l) {
        first.push_back(static_cast<int>(start.size()));
        start.insert(start.end(), pooled(l) ? 3 : 1, std::log(lawStart[l]));
    }
    std::vector<double> gainTable;  // the calibrated gain law, one value per eighth of its knob as autolite_dyn.py's calibrate wrote it
    // a time knob off the pool scales the fitted time as it scales the measured one
    const auto table = [&](const std::vector<double>& p, size_t l) {
        if (l == 2 && !gainTable.empty())
            return gainTable;
        std::vector<double> values;
        for (size_t v = 0; v < (lawKnob[l] < knobs.size() ? 3 : 1); ++v) {
            const size_t q = lawKnob[l], trace = 1 + 5 * q + std::array<size_t, 3>{0, 4, 1}[v];
            values.push_back(pooled(l) ? std::exp(p[static_cast<size_t>(first[l]) + v])
                             : q == knobs.size() ? std::exp(p[static_cast<size_t>(first[l])])
                             : std::exp(p[static_cast<size_t>(first[l])]) * std::max(l ? measure(trace).fall : measure(trace).rise, 2e-5) /
                                   std::max(l ? base.fall : base.rise, 2e-5));
        }
        return values;
    };
    start.push_back(std::log(2.));
    start.push_back(std::log(1000.));
    start.push_back(.1);
    const auto json = [&](const std::vector<double>& p, const std::array<double, features>& map) {
        std::ostringstream s;
        s.precision(10);
        s << R"({"format": "livewdf-dynamics-light", "version": 1, "device": ")" << document.name << R"(", "sample_rate": 48000, "removed": [)";
        for (size_t i = 0; i < gone.size(); ++i)
            s << (i ? ", " : "") << '"' << gone[i] << '"';
        s << R"(], "sense": {"part": ")" << sense.first << R"(", "pin": )" << sense.second << R"(}, "control": {"part": ")" << controlPin.first
          << R"(", "pin": )" << controlPin.second << R"(}, "highpass": {"hz": 30, "q": 0.707}, "peak": {"hz": )" << std::exp(p[p.size() - 2])
          << R"(, "q": 0.7}, "clip_volts": )" << std::exp(p[p.size() - 3]) << R"(, "diode_volts": )" << std::abs(p.back()) << R"(, "diode_sharpness": 20, "quiescent_volts": )" << map[0]
          << R"(, "knots": [)";
        for (int j = 0; j < features - 1; ++j)
            s << (j ? ", " : "") << knots[j];
        s << R"(], "slopes": [)";
        for (int j = 1; j < features; ++j)
            s << (j > 1 ? ", " : "") << map[static_cast<size_t>(j)];
        s << "]";
        for (int l = 0; l < lawCount; ++l) {
            const size_t q = lawKnob[static_cast<size_t>(l)];
            s << R"(, ")" << laws[l] << R"(": {"knob": ")" << (q < knobs.size() ? knobs[q].name : "") << R"(", "values": [)";
            const auto values = table(p, static_cast<size_t>(l));
            for (size_t v = 0; v < values.size(); ++v)
                s << (v ? ", " : "") << values[v];
            s << "]}";
        }
        return s.str() + "}";
    };
    // the plugin's own detector with the map left out (one unit slope from zero): it plays the level the map reads
    const auto unit = [&](const std::vector<double>& p) {
        std::array<double, features> slope{};
        slope[1] = 1;
        auto text = json(p, slope);
        text.replace(text.find("\"knots\""), text.find("\"slopes\"") - text.find("\"knots\""), R"("knots": [0], )");
        text.replace(text.find("\"slopes\""), text.find(']', text.find("\"slopes\"")) + 1 - text.find("\"slopes\""), R"("slopes": [1])");
        return text;
    };
    using Sums = std::array<double, features * features + features + 2>;
    const auto hinges = [&](double level) {
        std::array<double, features> phi{1};
        for (int j = 0; j < features - 1; ++j)
            phi[static_cast<size_t>(j) + 1] = std::clamp(level - knots[j], 0., j + 2 < features ? knots[j + 1] - knots[j] : 1e300);
        return phi;
    };
    // the hinges past the level are 0, and so are their terms
    const auto add = [&](Sums& sum, const std::array<double, features>& phi, double w, double c) {
        for (size_t a = 0; a < features && phi[a] != 0; ++a) {
            for (size_t b = a; b < features && phi[b] != 0; ++b)
                sum[a * features + b] += w * phi[a] * phi[b];
            sum[features * features + a] += w * phi[a] * c;
        }
        sum[features * features + features] += w * c * c;
        sum[features * features + features + 1] += w;
    };
    const auto normal = [&](const std::vector<double>& p, const std::vector<size_t>& use) {
        const auto text = unit(p);
        std::vector<Sums> sums(use.size());
        std::vector<std::unique_ptr<DynamicsLight>> detectors(static_cast<size_t>(threads));
        parallel(threads, use.size(), &cancel, [&](size_t t, size_t u) {
            auto& detector = detectors[t];
            if (!detector) {
                detector = std::make_unique<DynamicsLight>();
                detector->load(text);
                detector->prepare(rate);
            }
            const size_t i = use[u];
            for (size_t l = 0; l < lawCount; ++l)
                if (lawKnob[l] < knobs.size())
                    detector->setKnob(static_cast<int>(l), static_cast<float>(position(lawKnob[l], i)));
            detector->reset();
            double level = 0;
            for (size_t s = i * piece; s < (i + 1) * piece; ++s) {
                if (s >= i * piece + leadIn)
                    add(sums[u], hinges(level), weight[s], controlVolts[s]);
                level = detector->process(senseVolts[s]);
            }
            return true;
        });
        for (size_t u = 1; u < sums.size(); ++u)
            for (size_t j = 0; j < sums[0].size(); ++j)
                sums[0][j] += sums[u][j];
        return sums[0];
    };
    const auto lawsAt = [&](const std::function<double(size_t)>& of) {
        std::array<double, lawCount> knob{};
        for (size_t l = 0; l < lawCount; ++l)
            knob[l] = lawKnob[l] < knobs.size() ? of(lawKnob[l]) : 0;
        return knob;
    };
    // the two table points a knob position falls between and the upper one's share, as DynamicsLight::Law::at
    const auto between = [](size_t points, double place) {
        const double scaled = std::clamp(static_cast<double>(static_cast<float>(place)), 0., 1.) * static_cast<double>(points - 1);
        const size_t i = points == 1 ? 0 : std::min(static_cast<size_t>(scaled), points - 2);
        return std::pair{i, scaled - static_cast<double>(i)};
    };
    // the detector again, carrying the level's derivatives in the log of each law (attack, release, gain, peak gain), the log clip, the log
    // peak frequency and the diode drop forward through the recursion: every parameter's derivative in one replay
    using Tangent = std::array<double, lawCount + 3>;
    const auto tangents = [&](const Vec& p, const std::array<double, lawCount>& knob, const float* input, size_t count, const auto& visit) {
        std::array<double, lawCount> current{};
        for (size_t l = 0; l < lawCount; ++l) {
            const auto values = table(p, l);
            const auto [i, f] = between(values.size(), knob[l]);
            current[l] = f == 0 ? values[i] : values[i] * std::pow(values[i + 1] / values[i], f);
        }
        const double clip = std::exp(p[p.size() - 3]), hz = std::exp(p[p.size() - 2]), diode = std::abs(p.back());
        const double attack = -std::expm1(-1. / (rate * current[0])), release = -std::expm1(-1. / (rate * current[1]));
        const std::array<double, 2> dMix{-(1 - attack) / (rate * current[0]), -(1 - release) / (rate * current[1])};
        std::array<double, 5> highPass;
        DynamicsLight::design(highPass[0], highPass[1], highPass[2], highPass[3], highPass[4], true, 30, .707, 0, rate);
        const auto peakAt = [&](double logHz, double logGain) {
            std::array<double, 5> c;
            DynamicsLight::design(c[0], c[1], c[2], c[3], c[4], false, hz * std::exp(logHz), .7, 20 * std::log10(current[3]) + 20 / std::numbers::ln10 * logGain, rate);
            return c;
        };
        // the coefficients' derivatives in the log frequency and the log peak gain, by central differences of the closed-form design
        const auto peak = peakAt(0, 0);
        std::array<std::array<double, 5>, 2> dPeak;
        for (size_t j = 0; j < 2; ++j)
            for (size_t c = 0; c < 5; ++c)
                dPeak[j][c] = (peakAt(j ? 0 : 1e-5, j ? 1e-5 : 0)[c] - peakAt(j ? 0 : -1e-5, j ? -1e-5 : 0)[c]) / 2e-5;
        double h1 = 0, h2 = 0, z1 = 0, z2 = 0, level = 0;
        std::array<double, 2> d1{}, d2{};
        Tangent dLevel{};
        bool settled = false;
        for (size_t s = 0; s < count; ++s) {
            visit(s, level, dLevel);
            const double volt = input[s];
            if (!settled && volt != 0) {
                settled = true;
                const double steady = (highPass[0] + highPass[1] + highPass[2]) / (1 + highPass[3] + highPass[4]) * volt;
                h2 = highPass[2] * volt - highPass[4] * steady, h1 = highPass[1] * volt - highPass[3] * steady + h2;
            }
            const double hp = highPass[0] * volt + h1;
            h1 = highPass[1] * volt - highPass[3] * hp + h2, h2 = highPass[2] * volt - highPass[4] * hp;
            const double u = peak[0] * hp + z1;
            std::array<double, 2> du;
            for (size_t j = 0; j < 2; ++j) {
                du[j] = dPeak[j][0] * hp + d1[j];
                d1[j] = dPeak[j][1] * hp - dPeak[j][3] * u - peak[3] * du[j] + d2[j];
                d2[j] = dPeak[j][2] * hp - dPeak[j][4] * u - peak[4] * du[j];
            }
            z1 = peak[1] * hp - peak[3] * u + z2, z2 = peak[2] * hp - peak[4] * u;
            const double driven = current[2] * u, t = std::tanh(driven / clip), clipped = clip * t, root = std::sqrt(clipped * clipped + 1e-8);
            const double over = (root - diode) * 20, rect = (over > 30 ? over : std::log1p(std::exp(over))) / 20;
            const double open = over > 30 ? 1 : 1 / (1 + std::exp(-over)), dDriven = open * clipped / root * (1 - t * t);
            const Tangent dRect{0, 0, dDriven * driven, dDriven * current[2] * du[1], open * clipped / root * (clipped - driven * (1 - t * t)),
                                dDriven * current[2] * du[0], -open};
            const bool rising = rect > level;
            const double mix = rising ? attack : release;
            for (size_t j = 0; j < dLevel.size(); ++j)
                dLevel[j] += mix * (dRect[j] - dLevel[j]);
            dLevel[rising ? 0 : 1] += dMix[rising ? 0 : 1] * (rect - level);
            level += mix * (rect - level);
        }
    };
    // the derivatives in the detector's quantities onto the parameters that set them at these knob positions
    const auto chain = [&](const Vec& p, const std::array<double, lawCount>& knob, const Tangent& d, Vec& g) {
        for (size_t l = 0; l < lawCount; ++l) {
            const auto [i, f] = between(pooled(l) ? 3 : 1, knob[l]);
            g[static_cast<size_t>(first[l]) + i] += (1 - f) * d[l];
            if (f > 0)
                g[static_cast<size_t>(first[l]) + i + 1] += f * d[l];
        }
        g[p.size() - 3] += d[4], g[p.size() - 2] += d[5], g.back() += (p.back() < 0 ? -1 : 1) * d[6];
    };
    // the hinge the level is on: its feature moves with the level, the others do not
    const auto hingeAt = [](double level) { return static_cast<size_t>(std::upper_bound(std::begin(knots), std::end(knots), level) - std::begin(knots)); };
    const auto error = [&](const auto& sum, const std::array<double, features>& map) {
        double loss = sum[features * features + features];
        for (size_t a = 0; a < features; ++a) {
            loss -= 2 * map[a] * sum[features * features + a];
            for (size_t b = 0; b < features; ++b)
                loss += map[a] * map[b] * sum[std::min(a, b) * features + std::max(a, b)];
        }
        return loss / std::max(sum[features * features + features + 1], 1e-300);
    };
    const auto solve = [&](const auto& sum, std::array<double, features>& best, bool freeRest = false) {
        double bestLoss = 1e300;
        for (const double sign : {1., -1.}) {
            std::array<double, features> map{base.rest};
            for (int sweep = 0; sweep < 300; ++sweep)
                for (size_t a = freeRest ? 0 : 1; a < features; ++a) {
                    double r = sum[features * features + a];
                    for (size_t b = 0; b < features; ++b)
                        r -= b == a ? 0 : sum[std::min(a, b) * features + std::max(a, b)] * map[b];
                    const double diagonal = sum[a * features + a];
                    map[a] = diagonal <= 0 ? 0 : a ? sign * std::max(0., sign * r / diagonal) : r / diagonal;
                }
            if (const double loss = error(sum, map); loss < bestLoss)
                bestLoss = loss, best = map;
        }
        return bestLoss;
    };
    std::vector<size_t> train, fast, heldOut;
    for (size_t i = 0; i < n; ++i)
        (i % 8 == 7 ? heldOut : train).push_back(i);
    const Setting plan = setting(Kind::dynamics);
    for (size_t i = 0; i < train.size(); i += std::max<size_t>(1, train.size() / static_cast<size_t>(std::max(1, plan.pieces))))
        fast.push_back(train[i]);
    std::array<double, features> map{};
    const auto loss = [&](const std::vector<double>& p) { return solve(normal(p, fast), map); };
    // settle the sidechain gain and the diode on a grid first, then L-BFGS
    double startLoss = 1e300;
    const auto grown = start;
    for (const double g : {-2., -1., 0., 1., 2., 3.})
        for (const double diode : {0., .1, .3}) {
            auto p = grown;
            for (int v = 0; v < (pooled(2) ? 3 : 1); ++v)
                p[static_cast<size_t>(first[2] + v)] += g * std::numbers::ln2 * 2;
            p.back() = diode;
            if (const double f = loss(p); f < startLoss)
                startLoss = f, start = p;
        }
    // the map is the loss's least-squares optimum, so the loss moves with the parameters only through the levels the detector plays
    const Objective objective = [&](const Vec& p, Vec& g) {
        const auto sum = normal(p, fast);
        const double f = solve(sum, map);
        std::vector<Vec> shares(fast.size(), Vec(p.size()));
        parallel(threads, fast.size(), &cancel, [&](size_t, size_t u) {
            const size_t i = fast[u];
            const auto knob = lawsAt([&](size_t q) { return position(q, i); });
            Tangent d{};
            tangents(p, knob, senseVolts + i * piece, piece, [&](size_t s, double level, const Tangent& dLevel) {
                const size_t j = hingeAt(level);
                if (s < leadIn || j == 0)
                    return;
                const auto phi = hinges(level);
                const double e = std::inner_product(phi.begin(), phi.end(), map.begin(), -static_cast<double>(controlVolts[i * piece + s]));
                for (size_t m = 0; m < d.size(); ++m)
                    d[m] += 2 * weight[i * piece + s] * e * map[j] * dLevel[m];
            });
            chain(p, knob, d, shares[u]);
            return true;
        });
        g.assign(p.size(), 0);
        for (const auto& share : shares)
            for (size_t j = 0; j < g.size(); ++j)
                g[j] += share[j] / std::max(sum[features * features + features + 1], 1e-300);
        return f;
    };
    const Vec fitted = lbfgs(objective, start, plan.iterations, [&](int it, double, int) { report("fitting the sidechain", .75 + .2 * it / plan.iterations); });
    if (cancel)
        return result.outcome = Result::Outcome::cancelled, result;
    const double trainLoss = solve(normal(fitted, train), map), heldLoss = error(normal(fitted, heldOut), map);
    log("dynamics fit: rms dB of gain (to first order) " + std::to_string(std::sqrt(startLoss)) + " at the start, " + std::to_string(std::sqrt(trainLoss)) +
        " fitted, " + std::to_string(std::sqrt(heldLoss)) + " on held-out pieces");

    // autolite_dyn.py calibrate(): the static law fitted to Full's on a 1 kHz staircase from -90 to +12 dBFS in 1.5 dB steps, at the default
    // and at each eighth of the gain law's knob, with a -40/-10/-40 dBFS burst and program material (the pool) at their own weight. The diode,
    // the clip, the peak, the attack and release scales and the gain law outside, the map with its rest volts inside, in dB of the gain law over the staircase's
    // control range; each error weighs as much as it moves the output (a feedback sense moves less than the input)
    report("calibrating the static law", .95);
    constexpr int steps = 69, stepLength = rate / 4, burstLength = rate * 7 / 2;
    std::map<double, std::vector<float>> stairs;
    for (const double hz : {1000., 150., 4000.})
        for (int i = 0; i < steps * stepLength + burstLength; ++i) {
            const int b = i - steps * stepLength;
            const double db = b < 0 ? -90 + 1.5 * (i / stepLength) : b >= rate * 2 / 5 && b < rate ? -10 : -40;
            stairs[hz].push_back(static_cast<float>(std::numbers::sqrt2 * std::pow(10., db / 20) * std::sin(2 * std::numbers::pi * hz * i / rate)));
        }
    std::vector<double> points{-1}, tone{1000};  // the gain knob's position per row, -1 every knob at its default, and the staircase's tone
    if (pooled(2))
        for (int eighth = 0; eighth <= 8; ++eighth)
            points.push_back(eighth / 8.), tone.push_back(1000);
    // the detector's filter sets the threshold per frequency, which a 1 kHz staircase alone cannot tell from its gain
    for (const double hz : {150., 4000.})
        points.push_back(-1), tone.push_back(hz);
    const size_t rows = points.size(), stairLength = stairs[1000].size();
    const auto knobsAt = [&](size_t r) { return points[r] < 0 ? at(knobs.size(), 0) : at(lawKnob[2], points[r]); };
    std::vector<float> stairVolts(2 * rows * stairLength);
    jobs.clear();
    // only the default row's burst is read
    for (size_t r = 0; r < 2 * rows; ++r)
        jobs.push_back({r < rows ? &controlFull : &senseFull, knobsAt(r % rows), stairs[tone[r % rows]].data(), stairVolts.data() + r * stairLength, nullptr,
                        r % rows ? steps * stepLength : 0});
    if (!renderJobs(jobs, ids, static_cast<int>(stairLength), threads, callTimers, cancel))
        return result.message = "the staircase did not render", result;
    // a run of Full's sense and control, its means over windows of `window` samples from `start`, each mean over a window's samples from `from`
    struct Run {
        const float *sense, *control;
        size_t length, start, window, from;
        std::array<double, lawCount> knob;
        double weight;  // 0: a staircase step, its error weighed by the sense's slope; else this weight at the staircase's slope at its control
    };
    std::vector<Run> runs;
    for (size_t r = 0; r < rows; ++r)
        runs.push_back({stairVolts.data() + (rows + r) * stairLength, stairVolts.data() + r * stairLength, static_cast<size_t>(steps * stepLength), 0,
                        stepLength, stepLength * 3 / 5, lawsAt([&](size_t q) { return q == lawKnob[2] && points[r] >= 0 ? points[r] : knobs[q].defaultValue; }), 0});
    const size_t stairWindows = rows * steps, burstWindows = burstLength / 48, musicWindows = fast.size() * ((piece - leadIn) / (rate / 50));
    runs.push_back({stairVolts.data() + rows * stairLength, stairVolts.data(), stairLength, static_cast<size_t>(steps * stepLength), 48, 0,
                    lawsAt([&](size_t q) { return knobs[q].defaultValue; }), std::sqrt(double(stairWindows) / burstWindows)});
    for (const size_t i : fast)
        runs.push_back({senseVolts + i * piece, controlVolts + i * piece, piece, leadIn, rate / 50, 0, lawsAt([&](size_t q) { return position(q, i); }),
                        std::sqrt(double(stairWindows) / musicWindows)});
    std::vector<double> target, sig;  // per window: Full's control and the weight of its dB error
    for (const auto& run : runs)
        for (size_t w = run.start; w + run.window <= run.length; w += run.window) {
            double sum = 0;
            for (size_t i = w + run.from; i < w + run.window; ++i)
                sum += run.control[i];
            target.push_back(sum / static_cast<double>(run.window - run.from));
        }
    // the sense's level per staircase step against the input's 1.5 dB: 1 feed-forward, less where a feedback loop takes some back
    for (size_t r = 0; r < rows; ++r) {
        std::vector<double> amp;
        for (size_t u = 0; u < steps; ++u) {
            const auto& run = runs[r];
            double mean = 0, power = 0;
            for (size_t i = u * run.window + run.from; i < (u + 1) * run.window; ++i)
                mean += run.sense[i] / static_cast<double>(run.window - run.from);
            for (size_t i = u * run.window + run.from; i < (u + 1) * run.window; ++i)
                power += std::pow(run.sense[i] - mean, 2) / static_cast<double>(run.window - run.from);
            amp.push_back(10 * std::log10(std::max(power, 1e-24)));
        }
        for (int u = 0; u < steps; ++u) {
            const int a = std::max(u - 1, 0), b = std::min(u + 1, steps - 1);
            sig.push_back(std::clamp((amp[static_cast<size_t>(b)] - amp[static_cast<size_t>(a)]) / (b - a) / 1.5, .05, 1.));
        }
    }
    std::vector<std::pair<double, double>> sigAt;  // the default row's slope by its control, for the burst and the music
    for (int u = 0; u < steps; ++u)
        sigAt.emplace_back(target[static_cast<size_t>(u)], sig[static_cast<size_t>(u)]);
    std::ranges::sort(sigAt);
    for (size_t r = rows; r < runs.size(); ++r)
        for (size_t count = (runs[r].length - runs[r].start) / runs[r].window; count > 0; --count) {
            const double c = target[sig.size()];
            const auto above = std::ranges::lower_bound(sigAt, std::pair{c, -1e300});
            const double slope = above == sigAt.begin() ? above->second : above == sigAt.end() ? sigAt.back().second
                : std::prev(above)->second + (c - std::prev(above)->first) / std::max(above->first - std::prev(above)->first, 1e-12) *
                    (above->second - std::prev(above)->second);
            sig.push_back(runs[r].weight * slope);
        }
    const auto [bottom, top] = std::ranges::minmax(std::span(target).first(stairWindows));
    const double stairSwing = std::max(top - bottom, 1e-3), lawFrom = bottom - .05 * stairSwing, lawStep = 1.1 * stairSwing / (grid - 1);
    const auto stairLaw = law(lawFrom, 1.1 * stairSwing);
    if (stairLaw.empty())
        return result.message = "the gain law did not render", result;
    const auto interpolate = [&](const std::vector<double>& values, double v) {
        const double place = std::clamp((v - lawFrom) / lawStep, 0., grid - 1.);
        const int g = std::min(static_cast<int>(place), grid - 2);
        return values[static_cast<size_t>(g)] + (place - g) * (values[static_cast<size_t>(g) + 1] - values[static_cast<size_t>(g)]);
    };
    std::vector<double> lawSlope(grid);
    for (int g = 0; g < grid; ++g) {
        const int a = std::max(g - 1, 0), b = std::min(g + 1, grid - 1);
        lawSlope[static_cast<size_t>(g)] = std::abs(stairLaw[static_cast<size_t>(b)] - stairLaw[static_cast<size_t>(a)]) / ((b - a) * lawStep);
    }
    std::vector<double> lsWeight(target.size());
    for (size_t w = 0; w < target.size(); ++w)
        lsWeight[w] = std::pow((interpolate(lawSlope, target[w]) + .05 * std::ranges::max(lawSlope) + 1e-6) * sig[w], 2);
    std::vector<size_t> firstWindow{0};
    for (const auto& run : runs)
        firstWindow.push_back(firstWindow.back() + (run.length - run.start) / run.window);
    std::vector<std::array<double, features>> windowLevels(target.size());
    const auto mapped = [&](const std::vector<std::array<double, features>>& levels) {
        Sums sum{};
        for (size_t w = 0; w < target.size(); ++w)
            add(sum, levels[w], lsWeight[w], target[w]);
        solve(sum, map, true);
        double squares = 0;
        for (size_t w = 0; w < target.size(); ++w) {
            double c = 0;
            for (size_t a = 0; a < features; ++a)
                c += levels[w][a] * map[a];
            if (!std::isfinite(c))  // a detector the parameters overflowed: no table index from it
                return HUGE_VAL;
            squares += std::pow(sig[w] * (interpolate(stairLaw, c) - interpolate(stairLaw, target[w])), 2) +
                       (w < stairWindows ? std::pow(.1 * (c - target[w]) / stairSwing, 2) : 0);
        }
        return squares;
    };
    const auto calibrated = [&](const Vec& p) {
        const auto text = unit(p);
        if (!std::make_unique<DynamicsLight>()->load(text))  // an overflowed parameter: the detector would play its defaults
            return HUGE_VAL;
        std::vector<std::unique_ptr<DynamicsLight>> detectors(static_cast<size_t>(threads));
        parallel(threads, runs.size(), &cancel, [&](size_t t, size_t r) {
            auto& detector = detectors[t];
            if (!detector) {
                detector = std::make_unique<DynamicsLight>();
                detector->load(text);
                detector->prepare(rate);
            }
            const auto& run = runs[r];
            for (size_t l = 0; l < lawCount; ++l)
                if (lawKnob[l] < knobs.size())
                    detector->setKnob(static_cast<int>(l), static_cast<float>(run.knob[l]));
            detector->reset();
            double level = 0;
            for (size_t s = 0; s < run.length; ++s) {
                if (s >= run.start && s + run.window - (s - run.start) % run.window <= run.length) {
                    auto& means = windowLevels[firstWindow[r] + (s - run.start) / run.window];
                    if ((s - run.start) % run.window == 0)
                        means = {};
                    if ((s - run.start) % run.window >= run.from) {
                        const auto phi = hinges(level);
                        for (size_t a = 0; a < features && phi[a] != 0; ++a)
                            means[a] += phi[a] / static_cast<double>(run.window - run.from);
                    }
                }
                level = detector->process(run.sense[s]);
            }
            return true;
        });
        return mapped(windowLevels);
    };
    const int gains = pooled(2) ? 9 : 1;
    // the pool barely reaches a gate's threshold, so the clip and peak it leaves held the NS-2's knee off Full's and its closed gate 60 dB open
    constexpr size_t head = 6;
    // the attack and release scales and the peak frequency's shift stay within a decade of their start: where the pieces leave the
    // detector undetermined they ran off to 1e13
    const auto bounded = [](size_t d) { return d == 1 || d == 2 || d == 4; };
    const auto within = [&](const Vec& theta, size_t d) { return bounded(d) ? std::numbers::ln10 * std::tanh(theta[d] / std::numbers::ln10) : theta[d]; };
    const auto expand = [&](const Vec& theta) {
        auto p = fitted;
        p.back() = theta[0];
        for (const size_t l : std::array<size_t, 3>{0, 1, 3})
            for (int v = 0; v < (pooled(l) ? 3 : 1); ++v)
                p[static_cast<size_t>(first[l] + v)] += within(theta, l == 3 ? 5 : 1 + l);
        p[p.size() - 3] += theta[3], p[p.size() - 2] += within(theta, 4);
        if (gains == 1)
            p[static_cast<size_t>(first[2])] = theta[head];
        else {
            gainTable.clear();
            for (size_t v = head; v < theta.size(); ++v)
                gainTable.push_back(std::exp(theta[v]));
        }
        return p;
    };
    Vec theta;
    double calStart = 1e300;
    for (int s = 0; s < 4; ++s)  // two diodes, and the fitted peak or a flat one: a gate's pool leaves the peak's gain undetermined
        for (int m = -4; m <= 4; ++m) {
            Vec t{s % 2 ? .05 : std::abs(fitted.back()), 0, 0, 0, 0, s < 2 ? 0 : -fitted[static_cast<size_t>(first[3])]};
            for (int v = 0; v < gains; ++v) {
                const double along = gains == 1 ? 0 : v / 4., i = std::min(std::floor(along), 1.);  // on the fitted three-point table
                const size_t g = static_cast<size_t>(first[2] + static_cast<int>(i));
                t.push_back(fitted[g] + (along - i) * (gains == 1 ? 0 : fitted[g + 1] - fitted[g]) + m * std::numbers::ln10 / 2);
            }
            if (const double f = calibrated(expand(t)); f < calStart || theta.empty())
                calStart = f, theta = t;
        }
    // the window means' derivatives exactly through the detector, then the map's refit on them by central differences: it is cheap
    theta = lbfgs([&](const Vec& t, Vec& g) {
        const auto p = expand(t);
        const double f = calibrated(p);
        std::vector<std::array<Tangent, features>> moves(target.size());
        parallel(threads, runs.size(), &cancel, [&](size_t, size_t r) {
            const auto& run = runs[r];
            tangents(p, run.knob, run.sense, run.length, [&](size_t s, double level, const Tangent& dLevel) {
                const size_t j = hingeAt(level);
                if (j == 0 || s < run.start || s + run.window - (s - run.start) % run.window > run.length || (s - run.start) % run.window < run.from)
                    return;
                for (size_t m = 0; m < dLevel.size(); ++m)
                    moves[firstWindow[r] + (s - run.start) / run.window][j][m] += dLevel[m] / static_cast<double>(run.window - run.from);
            });
            return true;
        });
        g.resize(t.size());
        for (size_t d = 0; d < t.size(); ++d) {
            auto plus = windowLevels, minus = windowLevels;
            for (size_t r = 0; r < runs.size(); ++r) {
                Tangent toward{};
                if (d < head)
                    toward[std::array<size_t, head>{6, 0, 1, 4, 5, 3}[d]] = d || t[0] >= 0 ? 1 : -1;
                else if (const auto [i, share] = between(static_cast<size_t>(gains), runs[r].knob[2]); gains == 1 || i + head == d || i + head + 1 == d)
                    toward[2] = gains == 1 ? 1 : i + head == d ? 1 - share : share;
                for (size_t w = firstWindow[r]; w < firstWindow[r + 1]; ++w)
                    for (size_t a = 0; a < features; ++a) {
                        const double move = 1e-4 * std::inner_product(toward.begin(), toward.end(), moves[w][a].begin(), 0.);
                        plus[w][a] += move, minus[w][a] -= move;
                    }
            }
            g[d] = (mapped(plus) - mapped(minus)) / 2e-4 * (bounded(d) ? 1 - std::pow(std::tanh(t[d] / std::numbers::ln10), 2) : 1);
        }
        return f;
    }, theta, plan.iterations, [](int, double, int) {});
    if (cancel)
        return result.outcome = Result::Outcome::cancelled, result;
    const auto calibratedP = expand(theta);
    const double calLoss = calibrated(calibratedP);
    if (!std::isfinite(calLoss))
        return result.message = "the calibration overflowed", result;
    log("dynamics calibration: rms dB " + std::to_string(std::sqrt(calStart / target.size())) + " at the start, " + std::to_string(std::sqrt(calLoss / target.size())) +
        " calibrated, times x" + std::to_string(std::exp(within(theta, 1))) + " / x" + std::to_string(std::exp(within(theta, 2))));
    result.profileJson = json(calibratedP, map);
    result.outcome = Result::Outcome::ok;
    report("done", 1);
    return result;
}

}  // namespace livewdf::litefit

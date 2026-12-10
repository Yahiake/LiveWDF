// Prepare Lite for a dynamics device: the sidechain shape of fit-tools/autolite_dyn.py, in process. The cut is the product's
// dynamics section (SectionDetect.cpp detectDynamics): its nonlinear parts go, its passives stay, and a rail on the held control
// net plays DynamicsLight. The sidechain reads the deepest net from the section's edge, through the kept parts, whose voltage
// the cut leaves as Full has it (a soft tone, rail at rest). A knob takes the law it moves most on Full's control (bursts at
// its ends) unless the cut's sense still follows it. The detector is fitted teacher-forced on Full's sense and control volts
// over the pool, the loss weighted by the gain element's measured law (Thompson and Heilemann 2026 train on the control volts).
#include "DynamicsLight.h"
#include "LitePool.h"
#include "format/Document.h"
#include "format/PartLibrary.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>
#include <optional>
#include <set>
#include <sstream>
#include <thread>

namespace livewdf::litefit {
namespace {
constexpr int rate = 48000, piece = 32768, leadIn = 8192, pieces = 256, features = 11, lawCount = 4;
constexpr double knots[] = {0., .02, .05, .1, .2, .4, .8, 1.6, 3.2, 6.4};
constexpr const char* laws[] = {"attack", "release", "gain", "peak_gain"};

using Doc = wdf::LiveWDFDocument;
using Pin = std::pair<std::string, int>;

Doc reload(const Doc& drawing) {
    Doc doc;
    std::string error;
    Doc::fromJson(drawing.toJson(), doc, error);
    return doc;
}

// OUT moved onto the pin at 1 V full scale: the render is that net's volts
Doc probe(Doc doc, const Pin& pin) {
    const auto at = editor::pinAt(*std::ranges::find(doc.components, pin.first, &wdf::SchematicComponent::id), pin.second);
    auto& out = *std::ranges::find(doc.components, std::string("out"), &wdf::SchematicComponent::type);
    const auto frame = editor::pinFrame(std::string("out"))[0];
    out.visual = {static_cast<float>(at.x - frame.x), static_cast<float>(at.y - frame.y), 0, false};
    out.values = {{"fullScaleVolts", 1.}};
    out.properties.clear();
    return reload(doc);
}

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
    double rest, steady, low, rise, fall;
    bool fresh;  // the loud burst found the control at rest: a long release still under way makes its rise mean nothing
};
}  // namespace

Result prepareDynamicsLite(const Doc& document, const wdf::ProfileSection& given, const std::vector<float>& signal, int threads, bool callTimers,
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
    std::vector<Doc> docs{probe(doc, controlPin)};
    std::vector<float> y(static_cast<size_t>(soft));
    if (!renderJobs({{&docs[0], {}, x.data(), y.data()}}, {}, soft, 1, callTimers, cancel))
        return result.message = "the circuit did not render", result;
    const double rest = median({y.begin() + soft / 2, y.end()});
    const Doc restCut = cutAt(rest);
    std::vector<Pin> candidates;
    std::vector<std::string> nets;
    for (const auto& net : order)
        if (const auto pin = pinOn(net, false); !pin.first.empty())
            candidates.push_back(pin), nets.push_back(net), docs.push_back(probe(doc, pin)), docs.push_back(probe(restCut, pin));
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
    const Doc senseFull = probe(doc, sense), controlFull = docs[0], senseCut = probe(restCut, sense);

    // the pool, and its pieces again at the control and the sense
    PoolRender rendered;
    if (!renderPool(doc, Section::device, signal, pieces, threads, callTimers, cancel, [&](double f) { report("rendering the pool", .3 * f); }, rendered,
                    result.message))
        return result.outcome = cancel ? Result::Outcome::cancelled : Result::Outcome::failed, result;
    auto& pool = rendered.pool;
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
    if (!renderJobs(jobs, ids, piece, threads, callTimers, cancel))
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
    const auto at = [&](size_t knob, double v) { return row([&](size_t q) { return q == knob ? v : knobs[q].defaultValue; }); };
    std::vector<float> traces((1 + 5 * knobs.size()) * length);
    jobs = {{&controlFull, at(knobs.size(), 0), burst.data(), traces.data()}};
    for (size_t q = 0; q < 5 * knobs.size(); ++q)
        jobs.push_back({q % 5 % 4 < 2 ? &controlFull : &senseCut, at(q / 5, q % 5 == 4 ? .5 : q % 2), burst.data(), traces.data() + (1 + q) * length});
    if (!renderJobs(jobs, ids, static_cast<int>(length), threads, callTimers, cancel))
        return result.message = "the knob probe did not render", result;
    std::vector<Trace> measured;
    for (size_t trace = 0; trace < 1 + 5 * knobs.size(); ++trace) {
        const float* c = traces.data() + trace * length;
        Trace t{median({c + marks[0] + 4800, c + marks[1]}), median({c + marks[4] - 4800, c + marks[4]}), median({c + marks[6] - 4800, c + marks[6]}), 0, 0, false};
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
        const std::array<double, lawCount + 1> s{a.fresh && b.fresh ? lg(a.rise, b.rise) : 0, lg(a.fall, b.fall), pooled * std::abs(a.steady - b.steady) / swing * 2,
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
    constexpr int grid = 12, lawSamples = rate / 2;
    const auto tone = tones({{.02, 1000.}}, lawSamples);
    std::vector<Doc> held;
    for (int g = 0; g < grid; ++g)
        held.push_back(cutAt(low - .05 * span + 1.1 * span * g / (grid - 1)));
    std::vector<float> lawOut(grid * lawSamples);
    jobs.clear();
    for (int g = 0; g < grid; ++g)
        jobs.push_back({&held[static_cast<size_t>(g)], {}, tone.data(), lawOut.data() + g * lawSamples});
    if (!renderJobs(jobs, {}, lawSamples, threads, callTimers, cancel))
        return result.message = "the gain law did not render", result;
    std::array<double, grid> lawDb{};
    for (int g = 0; g < grid; ++g)
        lawDb[static_cast<size_t>(g)] = 10 * std::log10(meanSquare(lawOut.data() + g * lawSamples + lawSamples * 3 / 4, lawSamples / 4) + 1e-20);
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

    // the fit: law tables (three points on a knob, else one) and the peak frequency by Nelder-Mead in logs, the diode drop, and per
    // candidate the control map by sign-constrained weighted least squares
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
    // a time knob off the pool scales the fitted time as it scales the measured one
    const auto table = [&](const std::vector<double>& p, size_t l) {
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
          << R"(, "q": 0.7}, "clip_volts": 1000, "diode_volts": )" << std::abs(p.back()) << R"(, "diode_sharpness": 20, "quiescent_volts": )" << map[0]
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
    const auto normal = [&](const std::vector<double>& p, const std::vector<size_t>& use) {
        std::array<double, features> unit{};
        unit[1] = 1;
        auto text = json(p, unit);
        text.replace(text.find("\"knots\""), text.find("\"slopes\"") - text.find("\"knots\""), R"("knots": [0], )");
        text.replace(text.find("\"slopes\""), text.find(']', text.find("\"slopes\"")) + 1 - text.find("\"slopes\""), R"("slopes": [1])");
        std::vector<std::array<double, features * features + features + 2>> sums(static_cast<size_t>(threads));
        std::vector<std::thread> running;
        for (int t = 0; t < threads; ++t)
            running.emplace_back([&, t] {
                auto& sum = sums[static_cast<size_t>(t)];
                sum.fill(0);
                auto detector = std::make_unique<DynamicsLight>();
                detector->load(text);
                detector->prepare(rate);
                for (size_t u = static_cast<size_t>(t); u < use.size(); u += static_cast<size_t>(threads)) {
                    const size_t i = use[u];
                    for (size_t l = 0; l < lawCount; ++l)
                        if (lawKnob[l] < knobs.size())
                            detector->setKnob(static_cast<int>(l), static_cast<float>(position(lawKnob[l], i)));
                    detector->reset();
                    double level = 0;
                    for (size_t s = i * piece; s < (i + 1) * piece; ++s) {
                        if (s >= i * piece + leadIn) {
                            std::array<double, features> phi{1};
                            for (int j = 0; j < features - 1; ++j)
                                phi[static_cast<size_t>(j) + 1] = std::clamp(level - knots[j], 0., j + 2 < features ? knots[j + 1] - knots[j] : 1e300);
                            const double w = weight[s], c = controlVolts[s];
                            for (size_t a = 0; a < features; ++a) {
                                for (size_t b = a; b < features; ++b)
                                    sum[a * features + b] += w * phi[a] * phi[b];
                                sum[features * features + a] += w * phi[a] * c;
                            }
                            sum[features * features + features] += w * c * c;
                            sum[features * features + features + 1] += w;
                        }
                        level = detector->process(senseVolts[s]);
                    }
                }
            });
        for (auto& thread : running)
            thread.join();
        for (size_t t = 1; t < sums.size(); ++t)
            for (size_t j = 0; j < sums[0].size(); ++j)
                sums[0][j] += sums[t][j];
        return sums[0];
    };
    const auto error = [&](const auto& sum, const std::array<double, features>& map) {
        double loss = sum[features * features + features];
        for (size_t a = 0; a < features; ++a) {
            loss -= 2 * map[a] * sum[features * features + a];
            for (size_t b = 0; b < features; ++b)
                loss += map[a] * map[b] * sum[std::min(a, b) * features + std::max(a, b)];
        }
        return loss / std::max(sum[features * features + features + 1], 1e-300);
    };
    const auto solve = [&](auto sum, std::array<double, features>& best) {
        // neighbouring slopes held together a little, so a knot the pool's levels never reach continues the last one they do
        double ridge = 0;
        for (size_t a = 0; a < features; ++a)
            ridge += 1e-4 / features * sum[a * features + a];
        for (size_t a = 2; a < features; ++a)
            sum[a * features + a] += ridge, sum[(a - 1) * features + a - 1] += ridge, sum[(a - 1) * features + a] -= ridge;
        double bestLoss = 1e300;
        for (const double sign : {1., -1.}) {
            std::array<double, features> map{};
            for (int sweep = 0; sweep < 300; ++sweep)
                for (size_t a = 0; a < features; ++a) {
                    double r = sum[features * features + a];
                    for (size_t b = 0; b < features; ++b)
                        r -= b == a ? 0 : sum[std::min(a, b) * features + std::max(a, b)] * map[b];
                    const double diagonal = sum[a * features + a];
                    map[a] = diagonal > 0 ? r / diagonal : 0;
                    if (a > 0)
                        map[a] = sign * std::max(0., sign * map[a]);
                }
            if (const double loss = error(sum, map); loss < bestLoss)
                bestLoss = loss, best = map;
        }
        return bestLoss;
    };
    std::vector<size_t> train, fast, heldOut;
    for (size_t i = 0; i < n; ++i)
        (i % 8 == 7 ? heldOut : train).push_back(i);
    for (size_t i = 0; i < train.size(); i += std::max<size_t>(1, train.size() / 48))
        fast.push_back(train[i]);
    std::array<double, features> map{};
    const auto loss = [&](const std::vector<double>& p) { return solve(normal(p, fast), map); };
    // settle the sidechain gain and the diode on a grid first, then Nelder-Mead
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
    const size_t dim = start.size();
    std::vector<std::vector<double>> simplex{start};
    std::vector<double> values{startLoss};
    for (size_t d = 0; d < dim; ++d) {
        simplex.push_back(start);
        simplex.back()[d] += d + 1 == dim ? .1 : .5;
        values.push_back(loss(simplex.back()));
    }
    for (int evaluation = 0; evaluation < 120 * static_cast<int>(dim) && !cancel; ++evaluation) {
        std::vector<size_t> rank(dim + 1);
        std::iota(rank.begin(), rank.end(), 0);
        std::ranges::sort(rank, [&](size_t a, size_t b) { return values[a] < values[b]; });
        if (values[rank[dim]] - values[rank[0]] < 1e-7 * values[rank[0]])
            break;
        std::vector<double> centre(dim, 0.);
        for (size_t v = 0; v < dim; ++v)
            for (size_t d = 0; d < dim; ++d)
                centre[d] += simplex[rank[v]][d] / static_cast<double>(dim);
        const auto toward = [&](double t) {
            auto p = centre;
            for (size_t d = 0; d < dim; ++d)
                p[d] += t * (simplex[rank[dim]][d] - centre[d]);
            return p;
        };
        const auto worst = rank[dim];
        auto reflected = toward(-1.);
        const double r = loss(reflected);
        if (r < values[rank[0]]) {
            auto expanded = toward(-2.);
            const double e = loss(expanded);
            simplex[worst] = e < r ? expanded : reflected, values[worst] = std::min(e, r);
        } else if (r < values[rank[dim - 1]]) {
            simplex[worst] = reflected, values[worst] = r;
        } else {
            auto contracted = toward(r < values[worst] ? -.5 : .5);
            const double c = loss(contracted);
            if (c < std::min(r, values[worst])) {
                simplex[worst] = contracted, values[worst] = c;
            } else {
                for (size_t v = 1; v <= dim; ++v) {
                    for (size_t d = 0; d < dim; ++d)
                        simplex[rank[v]][d] = simplex[rank[0]][d] + .5 * (simplex[rank[v]][d] - simplex[rank[0]][d]);
                    values[rank[v]] = loss(simplex[rank[v]]);
                }
            }
        }
        report("fitting the sidechain", .75 + .2 * evaluation / (120. * static_cast<double>(dim)));
    }
    if (cancel)
        return result.outcome = Result::Outcome::cancelled, result;
    const auto bestAt = std::ranges::min_element(values) - values.begin();
    const auto& fitted = simplex[static_cast<size_t>(bestAt)];
    const double trainLoss = solve(normal(fitted, train), map), heldLoss = error(normal(fitted, heldOut), map);
    log("dynamics fit: rms dB of gain (to first order) " + std::to_string(std::sqrt(startLoss)) + " at the start, " + std::to_string(std::sqrt(trainLoss)) +
        " fitted, " + std::to_string(std::sqrt(heldLoss)) + " on held-out pieces");
    result.profileJson = json(fitted, map);
    result.outcome = Result::Outcome::ok;
    report("done", 1);
    return result;
}

}  // namespace livewdf::litefit

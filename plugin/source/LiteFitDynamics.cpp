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
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <map>
#include <numbers>
#include <numeric>
#include <optional>
#include <ranges>
#include <set>
#include <span>
#include <sstream>

namespace livewdf::litefit {
namespace {
constexpr int rate = 48000, features = 13, lawCount = 4;
constexpr std::array ladder{0., .02, .05, .1, .2, .4, .8, 1.6, 3.2, 6.4, 12.8, 25.6};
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

}  // namespace

std::vector<double> gainLaw(const std::function<wdf::LiveWDFDocument(double)>& heldAt, double from, double width, int grid, int threads, bool callTimers,
                            const std::atomic<bool>& cancel, bool ac) {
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
    for (int g = 0; g < grid; ++g) {
        const float* y = lawOut.data() + g * lawSamples + lawSamples * 3 / 4;
        const double mean = ac ? std::accumulate(y, y + lawSamples / 4, 0.) / (lawSamples / 4) : 0;
        lawDb[static_cast<size_t>(g)] = 10 * std::log10(std::max(meanSquare(y, lawSamples / 4) - mean * mean, 0.) + 1e-20);
    }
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

    // the rest volts, then each candidate in Full and in the cut on a soft and on a loud tone: a candidate past a removed part still matches
    // Full on the soft one, where the sidechain idles at rest, and only the loud one tells it apart
    const int soft = rate;
    const auto x = tones({{.01, 150.}, {.01, 1000.}, {.01, 4000.}}, soft), loud = tones({{.3, 150.}, {.3, 1000.}, {.3, 4000.}}, soft);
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
    y.assign(2 * docs.size() * soft, 0.f);
    for (size_t d = 1; d < 2 * docs.size(); ++d)
        if (d % docs.size())
            jobs.push_back({&docs[d % docs.size()], {}, (d < docs.size() ? x : loud).data(), y.data() + d * soft});
    if (!renderJobs(jobs, {}, soft, threads, callTimers, cancel))
        return result.message = "the cut did not render", result;
    std::optional<Pin> quiet, both;
    std::string choice;
    for (size_t c = 0; c < candidates.size(); ++c) {
        std::array<double, 2> db{}, power{};
        for (size_t level = 0; level < 2; ++level) {
            const float* full = y.data() + (level * docs.size() + 1 + 2 * c) * soft + soft / 2;
            const float* cut = full + soft;
            double meanFull = 0, meanCut = 0, miss = 0;
            for (int i = 0; i < soft / 2; ++i)
                meanFull += full[i] / (soft / 2.), meanCut += cut[i] / (soft / 2.);
            for (int i = 0; i < soft / 2; ++i)
                power[level] += std::pow(full[i] - meanFull, 2), miss += std::pow(cut[i] - meanCut - full[i] + meanFull, 2);
            db[level] = 10 * std::log10(miss / (power[level] + 1e-30) + 1e-12);
        }
        const bool clean = std::ranges::none_of(parts, [&](const auto& p) {
            return removed(p) && std::ranges::any_of(p.pins, [&](const auto& pin) { return pin.second == nets[c]; });
        });
        choice += " " + candidates[c].first + "." + std::to_string(candidates[c].second) + " " + std::to_string(static_cast<int>(db[0])) + "/" +
                  std::to_string(static_cast<int>(db[1])) + " dB";
        if (db[0] < -20 && power[0] > 1e-12 * soft / 2 && clean)
            (db[1] < -20 ? both : quiet) = candidates[c];
    }
    const Pin sense = both.value_or(quiet.value_or(candidates.front()));
    log("dynamics: removed " + std::to_string(gone.size()) + " parts, control " + controlPin.first + "." + std::to_string(controlPin.second) +
        " at rest " + std::to_string(rest) + " V, sense " + sense.first + "." + std::to_string(sense.second) + " of" + choice);
    const Doc senseFull = probeAt(doc, sense), controlFull = docs[0];
    const auto clock = std::chrono::steady_clock::now();
    const auto seconds = [&] { return std::to_string(static_cast<int>(std::chrono::duration<double>(std::chrono::steady_clock::now() - clock).count())); };

    // every player knob and switch; the settings: all at their defaults, each alone at its other table points (a knob's 0, .5 and 1, a
    // switch's throws) and every knob at its end. A knob or switch moves each law by a factor of its own (Wright and Valimaki 2022 map the
    // controls onto a grey-box compressor's parameters; here the map is one table per control and law), so one at a time covers it.
    // A knob's table has the player's 17 points, each the log interpolation of the knob's values at the positions the fit renders: 0, .5, 1
    // and its default, so the defaults play exactly what was fitted there.
    struct Control {
        std::string name;
        std::vector<std::string> members;
        double defaultValue;
        int throws;  // 0: a knob
        std::vector<double> anchors;  // a knob's rendered positions, a switch's throws
        std::vector<std::vector<double>> rows;  // per table point, its weight on each anchor
        double place(double value) const { return throws ? value / std::max(throws - 1, 1) : value; }
    };
    std::vector<Control> controls;
    for (const auto& p : parts) {
        const bool knob = p.values.contains("pos") && (!p.properties.contains("internal") || p.properties.at("internal") != "true");
        if (!knob && p.type != "switch_res")
            continue;
        const auto name = p.properties.contains("label") && !p.properties.at("label").empty() ? p.properties.at("label") : p.id;
        auto control = std::ranges::find(controls, name, &Control::name);
        if (control == controls.end())
            control = controls.insert(controls.end(), {name, {}, knob ? p.values.at("pos") : wdf::switchResPosition(p), knob ? 0 : wdf::switchResThrowCount(p)});
        control->members.push_back(p.id);
    }
    for (auto& control : controls) {
        if (control.throws)
            for (int t = 0; t < control.throws; ++t)
                control.anchors.push_back(t), control.rows.emplace_back(static_cast<size_t>(control.throws)), control.rows.back()[static_cast<size_t>(t)] = 1;
        else {
            for (const double x : {0., .5, 1.})
                control.anchors.push_back(std::abs(x - control.defaultValue) <= .02 ? control.defaultValue : x);
            if (std::ranges::find(control.anchors, control.defaultValue) == control.anchors.end())
                control.anchors.push_back(control.defaultValue);
            std::ranges::sort(control.anchors);
            for (int r = 0; r < 17; ++r) {
                const double x = r / 16.;
                const size_t k = std::clamp<size_t>(static_cast<size_t>(std::ranges::upper_bound(control.anchors, x) - control.anchors.begin()), 1, control.anchors.size() - 1) - 1;
                const double t = std::clamp((x - control.anchors[k]) / (control.anchors[k + 1] - control.anchors[k]), 0., 1.);
                auto& row = control.rows.emplace_back(control.anchors.size());
                row[k] = 1 - t, row[k + 1] = t;
            }
            // the two table points around a default between them read the default's anchor alone, so the defaults play what stage one fitted
            // (the Lindell's Input .17 read 7 % of the Input=0 anchor, whose gain stage two sent to 1/64: a quarter of the defaults' gain gone)
            if (const double at = control.defaultValue * 16; at != std::floor(at))
                for (const auto r : {static_cast<size_t>(at), static_cast<size_t>(at) + 1}) {
                    std::ranges::fill(control.rows[r], 0.);
                    control.rows[r][static_cast<size_t>(std::ranges::find(control.anchors, control.defaultValue) - control.anchors.begin())] = 1;
                }
        }
    }
    std::vector<std::vector<double>> settings(1);
    for (const auto& control : controls)
        settings[0].push_back(control.defaultValue);
    for (size_t q = 0; q < controls.size(); ++q)
        for (const double value : controls[q].anchors)
            if (value != controls[q].defaultValue)
                settings.push_back(settings[0]), settings.back()[q] = value;
    auto ends = settings[0];
    for (size_t q = 0; q < controls.size(); ++q)
        ends[q] = controls[q].throws ? ends[q] : 1;
    if (std::ranges::find(settings, ends) == settings.end())
        settings.push_back(ends);
    std::vector<std::string> ids;
    for (const auto& control : controls)
        ids.insert(ids.end(), control.members.begin(), control.members.end());
    const auto row = [&](size_t s) {
        std::vector<double> values;
        for (size_t q = 0; q < controls.size(); ++q)
            values.insert(values.end(), controls[q].members.size(), settings[s][q]);
        return values;
    };

    // the probe each setting plays: silence for the rest volts, a -40/-10/-40 dBFS burst for attack and release (first, so no loud step before
    // it is still releasing), a staircase from -66 to +6 dBFS peak in 3 dB steps on 1 kHz, 150 Hz and 4 kHz in turn (the detector's filter
    // sets the threshold per frequency), then the pool's loudest and median pieces
    std::vector<float> probe(static_cast<size_t>(rate / 4));
    const auto tone = [&](double db, double hz, int length) {
        for (int i = 0; i < length; ++i)
            probe.push_back(static_cast<float>(std::pow(10., db / 20) * std::sin(2 * std::numbers::pi * hz * i / rate) * std::min({1., i / 96., (length - i) / 96.})));
    };
    const size_t loudAt = probe.size() + rate * 3 / 10, quietAt = loudAt + rate / 2, tail = quietAt + rate * 6 / 5;
    tone(-40, 1000., rate * 3 / 10), tone(-10, 1000., rate / 2), tone(-40, 1000., rate * 6 / 5);
    for (int step = 0; step < 25; ++step)
        tone(-66 + 3 * step, std::array{1000., 150., 4000.}[static_cast<size_t>(step % 3)], rate / 12);
    const size_t piece = static_cast<size_t>(pool.length), n = static_cast<size_t>(pool.pieces());
    std::vector<size_t> byLevel(n);
    std::iota(byLevel.begin(), byLevel.end(), size_t{0});
    std::ranges::sort(byLevel, {}, [&](size_t i) { return meanSquare(pool.input.data() + i * piece, static_cast<int>(piece)); });
    const size_t musicAt = probe.size();
    for (const size_t i : {byLevel.back(), byLevel[n / 2]})
        probe.insert(probe.end(), pool.input.begin() + static_cast<std::ptrdiff_t>(i * piece), pool.input.begin() + static_cast<std::ptrdiff_t>((i + 1) * piece));
    // a pool piece the fit never trains on, played after the probe when a run is checked in the circuit
    const auto heldOut = pool.input.begin() + static_cast<std::ptrdiff_t>(byLevel[n * 3 / 4] * piece);
    const size_t length = probe.size(), count = settings.size();
    std::vector<float> volts(2 * count * length);
    jobs.clear();
    for (size_t i = 0; i < 2 * count; ++i)
        jobs.push_back({i < count ? &controlFull : &senseFull, row(i % count), probe.data(), volts.data() + i * length});
    report("measuring the settings", .6);
    if (!renderJobs(jobs, ids, static_cast<int>(length), threads, callTimers, cancel))
        return result.message = "the settings did not render at the sidechain", result;
    const auto controlAt = [&](size_t s) { return volts.data() + s * length; };
    const auto senseAt = [&](size_t s) { return volts.data() + (count + s) * length; };
    log("dynamics: " + std::to_string(count) + " settings of " + std::to_string(controls.size()) + " controls rendered at " + seconds() + " s");

    // per setting: the rest volts in the silence; its attack and release once the gain law is known
    struct Trace {
        double rest, rise, fall;
    };
    std::vector<Trace> measured;
    for (size_t s = 0; s < count; ++s)
        measured.push_back({median({controlAt(s) + rate / 8, controlAt(s) + rate / 4}), 0, 0});

    // the gain element's law: a soft tone through the cut at volts across Full's control range
    std::vector<float> sorted;
    for (size_t s = 0; s < count; ++s)
        sorted.insert(sorted.end(), controlAt(s) + rate / 8, controlAt(s) + length);
    std::ranges::sort(sorted);
    const double low = sorted[sorted.size() / 200], high = sorted[sorted.size() - 1 - sorted.size() / 200], span = std::max(high - low, 1e-6);
    sorted = {};
    constexpr int grid = 64;
    // floored 60 dB under the top as autolite_dyn.py did: a closed gate's cliff to the noise floor outweighs the open level
    auto lawDb = gainLaw(cutAt, low - .05 * span, 1.1 * span, grid, threads, callTimers, cancel);
    if (lawDb.empty())
        return result.message = "the gain law did not render", result;
    for (const double top = std::ranges::max(lawDb); auto& v : lawDb)
        v = std::max(v, top - 60);
    std::string lawText;
    for (const double v : lawDb)
        lawText += " " + std::to_string(v).substr(0, 6);
    log("dynamics gain law from " + std::to_string(low - .05 * span) + " V to " + std::to_string(low + 1.05 * span) + " V, rest " +
        std::to_string(measured[0].rest) + " V, dB:" + lawText);
    // the sense pin's level on the same tone at the same volts: flat where the sidechain reads the input (feed-forward), following the gain
    // where it reads the gain element's output (feedback: Dyna Comp, 1176, LA-2A), so the fit can run the loop the Lite plays in
    auto senseDb = gainLaw([&](double v) { return probeAt(cutAt(v), sense); }, low - .05 * span, 1.1 * span, grid, threads, callTimers, cancel, true);
    if (senseDb.empty())
        return result.message = "the sense law did not render", result;
    for (const double top = std::ranges::max(senseDb); auto& v : senseDb)
        v = std::max(v, top - 60);
    // the loss in dB of gain to first order: each sample weighs the law's slope squared, plus 10 dB per swing at a tenth
    const double step = 1.1 * span / (grid - 1);
    const auto slopeOf = [&](const std::vector<double>& law, double v) {
        const int g = std::clamp(static_cast<int>((v - low + .05 * span) / step), 0, grid - 2);
        return (law[static_cast<size_t>(g) + 1] - law[static_cast<size_t>(g)]) / step;
    };
    const auto lawOf = [&](const std::vector<double>& law, double v) {
        if (std::isnan(v))  // a closed loop that ran off: its loss is not finite and the step is refused
            return v;
        const double place = std::clamp((v - low + .05 * span) / step, 0., grid - 1.);
        const int g = std::min(static_cast<int>(place), grid - 2);
        return law[static_cast<size_t>(g)] + (place - g) * (law[static_cast<size_t>(g) + 1] - law[static_cast<size_t>(g)]);
    };
    const auto slopeAt = [&](double v) { return slopeOf(lawDb, v); };
    const auto lawAt = [&](double v) { return lawOf(lawDb, v); };
    const bool feedback = std::ranges::max(senseDb) - std::ranges::min(senseDb) > .5;
    std::string senseText;
    for (const double v : senseDb)
        senseText += " " + std::to_string(v).substr(0, 6);
    log(std::string("dynamics sense law (") + (feedback ? "feedback" : "feed-forward") + "), dB:" + senseText);
    // a control trace's attack and release on the burst in dB of the gain law, 1 ms means as the score reads the output: the 63 % rise from the
    // step up, the 63 % fall from the step down, as the score reads them (the Lite has no hold, so a release from where Full leaves its level
    // played the Lindell's 431 ms as 255); a fall the window cuts off goes on as an exponential
    const auto timesOf = [&](const float* c) {
        constexpr size_t ms = rate / 1000;
        const size_t begin = loudAt - rate / 10;
        std::vector<double> g(tail - begin);
        double sum = 0;
        for (size_t i = begin - ms; i < tail; ++i) {
            sum += lawAt(c[i]);
            if (i >= begin)
                sum -= lawAt(c[i - ms]), g[i - begin] = sum / ms;
        }
        const auto at = [&](size_t i) { return g[i - begin]; };
        const double soft = median({g.begin(), g.begin() + rate / 10}), span = median({g.begin() + (quietAt - rate / 10 - begin), g.begin() + (quietAt - begin)}) - soft;
        if (std::abs(span) < .5)
            return std::pair{0., 0.};
        double rise = 0, fall = 0;
        for (size_t i = loudAt; i < quietAt && rise <= 0; ++i)
            rise = (at(i) - soft) / span > .63 ? static_cast<double>(std::max<size_t>(1, i - loudAt)) / rate : 0;
        for (size_t i = quietAt; i < tail && fall <= 0; ++i)
            fall = (at(i) - soft) / span < .37 ? static_cast<double>(std::max<size_t>(1, i - quietAt)) / rate : 0;
        if (fall <= 0)
            fall = static_cast<double>(tail - quietAt) / rate / std::log(1 / std::clamp((at(tail - 1) - soft) / span, .38, .99));
        return std::pair{std::max(rise, 1. / rate), fall};
    };
    for (size_t s = 0; s < count; ++s)
        std::tie(measured[s].rise, measured[s].fall) = timesOf(controlAt(s));
    // the pool's pieces weigh three times a tone's sample, so music (a third of the probe) counts as much as the tones: what the Lite plays is
    // music, and the NS-2's defaults fit the tones to 1.5 dB and closed early on the clips' decays
    const auto music = [&](size_t i) { return i % length >= musicAt ? 3. : 1.; };
    const double shares = static_cast<double>(musicAt - rate / 8) + 3. * static_cast<double>(length - musicAt);
    std::vector<float> weight(count * length);
    for (size_t i = 0; i < count * length; ++i)
        weight[i] = static_cast<float>(music(i) * (std::pow(slopeAt(volts[i]), 2) + .1 * std::pow(10 / span, 2)));

    // the controls that move Full's control: each gets a table in every law, and one of offset volts measured from the rest
    double swing = 1e-9;
    for (size_t s = 0; s < count; ++s)
        for (size_t i = rate / 8; i < length; i += 7)
            swing = std::max(swing, std::abs(controlAt(s)[i] - measured[0].rest));
    // the setting that moves only control q to value, the defaults' if that is q's default
    const auto rowOf = [&](size_t q, double value) {
        if (value == settings[0][q])
            return std::optional<size_t>(0);
        for (size_t s = 1; s < count; ++s)
            if (settings[s][q] == value && std::ranges::all_of(std::views::iota(size_t{0}, controls.size()), [&](size_t o) { return o == q || settings[s][o] == settings[0][o]; }))
                return std::optional<size_t>(s);
        return std::optional<size_t>();
    };
    // a control moves when it moves the gain by a quarter dB rms over the probe or a burst time by a fifth: in volts a release switch and the
    // 1176's knobs stayed under the bar while a knee of 145 dB/V turned their difference into 1.7 dB
    std::vector<size_t> moving;
    for (size_t q = 0; q < controls.size(); ++q)
        for (const double value : controls[q].anchors)
            if (const auto s = rowOf(q, value); s && *s) {
                double miss = 0;
                for (size_t i = rate / 8; i < length; ++i)
                    miss += std::pow(lawAt(controlAt(*s)[i]) - lawAt(controlAt(0)[i]), 2);
                const auto &t = measured[*s], &d = measured[0];
                const bool retimed = t.rise > 0 && d.rise > 0 && std::max(std::abs(std::log(t.rise / d.rise)), std::abs(std::log(t.fall / d.fall))) > .2;
                if (std::sqrt(miss / static_cast<double>(length - rate / 8)) > .25 || retimed) {
                    moving.push_back(q);
                    break;
                }
            }
    // the two table points a position falls between and the upper one's share, as DynamicsLight::Table::at
    const auto between = [](size_t points, double place) {
        const double scaled = std::clamp(static_cast<double>(static_cast<float>(place)), 0., 1.) * static_cast<double>(points - 1);
        const size_t i = points == 1 ? 0 : std::min(static_cast<size_t>(scaled), points - 2);
        return std::pair{i, scaled - static_cast<double>(i)};
    };
    // a position's weight on each anchor, through the table points the player interpolates between
    const auto weights = [&](const Control& control, double value) {
        const auto [i, f] = between(control.rows.size(), control.place(value));
        auto w = control.rows[i];
        for (size_t a = 0; a < w.size(); ++a)
            w[a] = (1 - f) * w[a] + (f > 0 ? f * control.rows[i + 1][a] : 0);
        return w;
    };
    // the offset volts at each anchor: the rest of the setting that puts the control there, against the default's
    std::vector<std::vector<double>> offsets(moving.size());
    for (size_t m = 0; m < moving.size(); ++m)
        for (const double value : controls[moving[m]].anchors) {
            const auto s = rowOf(moving[m], value);
            offsets[m].push_back(s ? measured[*s].rest - measured[0].rest : 0);
        }
    std::vector<double> offsetOf(count);
    for (size_t s = 0; s < count; ++s)
        for (size_t m = 0; m < moving.size(); ++m)
            offsetOf[s] += std::inner_product(offsets[m].begin(), offsets[m].end(), weights(controls[moving[m]], settings[s][moving[m]]).begin(), 0.);

    // the parameters: the log clip, log peak frequency and diode drop, then per law (attack, release, gain, peak gain, the map's scale) its
    // log at the defaults' table points and a log table per moving control; each setting's law is the sum of the logs at its positions
    constexpr size_t lawsFitted = lawCount + 1;
    std::array<size_t, lawsFitted> first{};
    std::vector<std::array<size_t, lawsFitted>> tableAt(moving.size());
    Vec start{std::log(2.), std::log(1000.), .1};
    double senseTop = 1e-9;
    for (size_t i = rate / 8; i < length; i += 7)
        senseTop = std::max(senseTop, static_cast<double>(std::abs(senseAt(0)[i] - senseAt(0)[rate / 8])));
    // the defaults' times from their burst; where the burst leaves the defaults at rest, the first setting's it moves (else 2 and 200 ms)
    const auto timed = std::ranges::find_if(measured, [](const Trace& t) { return t.rise > 0; });
    const Trace times = measured[0].rise > 0 ? measured[0] : timed != measured.end() ? *timed : Trace{0, 2e-3, .2};
    // the sidechain gain at the defaults is held after a grid: with the map's slopes free it only trades against them, and a fit that shrank
    // it packed every level into the first hinge (the NS-2's gate became one slope of 3578 V)
    const std::array<double, lawsFitted> lawStart{std::max(times.rise, 2e-5), std::max(times.fall, 1e-3), 2 / senseTop, 1, 1};
    for (size_t l = 0; l < lawsFitted; ++l) {
        first[l] = start.size();
        start.push_back(std::log(lawStart[l]));
        for (size_t m = 0; m < moving.size(); ++m) {
            tableAt[m][l] = start.size();
            for (const double value : controls[moving[m]].anchors) {
                // a time starts at the ratio the burst measured there; the defaults' anchor stays at 1, so they play what was fitted there
                const auto s = rowOf(moving[m], value);
                const auto& t = measured[s.value_or(0)];
                start.push_back(s == 0 ? 0 : l == 0 && t.rise > 0 ? std::log(t.rise / lawStart[0]) : l == 1 && t.fall > 0 ? std::log(t.fall / lawStart[1]) : 0);
            }
        }
    }
    // last the log of the diode's sharpness, the detector's law and its averaging time, set by the grid only: a gate's edge and a hard knee
    // want it sharper than 20 per volt, and a peak detector calibrated on tones over-compressed the RNLA's music by 2.3 dB. The law is
    // 0 a peak, 1 a square-law and 2 a true-RMS one: the mean square over the averaging time read in the log domain, as a log-domain RMS
    // converter does (THAT 4301), so the follower and the map run in log level and the map is the textbook threshold and ratio
    const size_t sharpAt = start.size(), squareAt = sharpAt + 1, rmsAt = squareAt + 1;
    start.insert(start.end(), {std::log(20.), 0., std::log(.008)});
    // the fit runs in two stages (ballistics and static curve apart, as compressor models are characterised): the defaults alone, the
    // detector's shape, the map and the base laws; then each control's table on the settings that move only it, the rest held. `free`
    // marks what L-BFGS moves, `active` the settings in the loss; attack and release are never loose, retime sets them from the burst
    std::vector<char> loose(start.size()), active(count), timeParameter(start.size());
    bool holdMap = false;
    for (size_t l = 0; l < 2; ++l) {
        timeParameter[first[l]] = 1;
        for (size_t m = 0; m < moving.size(); ++m)
            std::fill_n(timeParameter.begin() + static_cast<std::ptrdiff_t>(tableAt[m][l]), controls[moving[m]].anchors.size(), 1);
    }
    // per setting and law: the parameters it reads and their weights
    std::vector<std::array<std::vector<std::pair<size_t, double>>, lawsFitted>> reads(count);
    for (size_t s = 0; s < count; ++s)
        for (size_t l = 0; l < lawsFitted; ++l) {
            reads[s][l].emplace_back(first[l], 1);
            for (size_t m = 0; m < moving.size(); ++m) {
                const auto w = weights(controls[moving[m]], settings[s][moving[m]]);
                for (size_t a = 0; a < w.size(); ++a)
                    if (w[a] != 0)
                        reads[s][l].emplace_back(tableAt[m][l] + a, w[a]);
            }
        }
    const auto lawsAt = [&](const Vec& p, size_t s) {
        std::array<double, lawsFitted> value{};
        for (size_t l = 0; l < lawsFitted; ++l) {
            for (const auto& [j, w] : reads[s][l])
                value[l] += w * p[j];
            value[l] = std::exp(value[l]);
        }
        return value;
    };

    auto knots = ladder;
    using Sums = std::array<double, features * features + features + 2>;
    // the map's features at a level: its rest, then the hinges at the setting's scale
    const auto hinges = [&](double level, double scale) {
        std::array<double, features> phi{1};
        for (int j = 0; j < features - 1; ++j)
            phi[static_cast<size_t>(j) + 1] = scale * std::clamp(level - knots[j], 0., j + 2 < features ? knots[j + 1] - knots[j] : 1e300);
        return phi;
    };
    const auto hingeAt = [&](double level) { return static_cast<size_t>(std::ranges::upper_bound(knots, level) - knots.begin()); };
    std::array<double, features> map{};
    // the detector, carrying the level's derivatives in the log of each law (attack, release, gain, peak gain), the log clip, the log
    // peak frequency, the diode drop and the log map scale forward through the recursion: every parameter's derivative in one replay.
    // In the closed loop (a feedback sense, map held) the sense the detector reads is Full's moved by the sense law's dB between the
    // fitted control and Full's, one sample late as the player reads the circuit, so the fit plays the loop the Lite plays in (feedback
    // compressor models run their detector on the output: Giannoulis, Massberg and Reiss 2012; Kroening, Dempwolf and Zoelzer 2011)
    using Tangent = std::array<double, lawCount + 4>;
    bool closedLoop = false;
    std::vector<double> senseRest(count);
    for (size_t s = 0; s < count; ++s)
        senseRest[s] = median({senseAt(s) + rate / 8, senseAt(s) + rate / 4});
    const auto tangents = [&](const Vec& p, const std::array<double, lawsFitted>& current, size_t setting, const auto& visit) {
        const float *input = senseAt(setting), *full = controlAt(setting);
        const bool loop = closedLoop && feedback;
        const double clip = std::exp(p[0]), hz = std::exp(p[1]), diode = std::abs(p[2]);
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
        // the sense's derivatives through the loop and the filters' states'
        Tangent dLevel{}, dVolt{}, dh1{}, dh2{}, dz1{}, dz2{}, dHp{}, dU{};
        bool settled = false;
        // the map reads the level above the rectifier's output in silence, so the control rests where Full's does
        const bool square = p[squareAt] > .5 && p[squareAt] < 1.5, rms = p[squareAt] > 1.5;
        const double sharp = std::exp(p[sharpAt]), floor = rms ? 0 : std::log1p(std::exp(-sharp * diode)) / sharp, dFloor = rms ? 0 : -1 / (1 + std::exp(sharp * diode));
        const double rmsMix = -std::expm1(-1. / (rate * std::exp(p[rmsAt])));
        double meanSquare = 0;
        Tangent dMeanSquare{};
        const double rest = senseRest[setting];
        for (size_t s = 0; s < length; ++s) {
            Tangent above = dLevel;
            above[6] -= dFloor;
            visit(s, level - floor, above);
            double volt = input[s];
            if (loop) {
                const auto phi = hinges(level - floor, current[lawCount]);
                const double mapped = std::inner_product(phi.begin() + 1, phi.end(), map.begin() + 1, 0.), c = map[0] + offsetOf[setting] + mapped;
                const double db = lawOf(senseDb, c) - lawOf(senseDb, full[s]), held = std::clamp(db, -60., 60.);
                volt = rest + (volt - rest) * std::pow(10., held / 20);
                const double k = held == db ? (volt - rest) * std::numbers::ln10 / 20 * slopeOf(senseDb, c) : 0;
                const size_t j = hingeAt(level - floor);
                for (size_t m = 0; m < dVolt.size(); ++m)
                    dVolt[m] = j > 0 && j < features ? k * current[lawCount] * map[j] * above[m] : 0;
                dVolt[7] = k * mapped;
            }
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
            if (loop)
                for (size_t m = 0; m < dVolt.size(); ++m) {
                    dHp[m] = highPass[0] * dVolt[m] + dh1[m];
                    dh1[m] = highPass[1] * dVolt[m] - highPass[3] * dHp[m] + dh2[m], dh2[m] = highPass[2] * dVolt[m] - highPass[4] * dHp[m];
                    dU[m] = peak[0] * dHp[m] + dz1[m];
                    dz1[m] = peak[1] * dHp[m] - peak[3] * dU[m] + dz2[m], dz2[m] = peak[2] * dHp[m] - peak[4] * dU[m];
                }
            const double driven = current[2] * u, t = std::tanh(driven / clip), clipped = clip * t, bend = 1 - t * t;
            Tangent dClipped{0, 0, bend * driven, bend * current[2] * du[1], clipped - driven * bend, bend * current[2] * du[0], 0, 0};
            if (loop)
                for (size_t m = 0; m < dClipped.size(); ++m)
                    dClipped[m] += bend * current[2] * dU[m];
            meanSquare += rms ? rmsMix * (clipped * clipped - meanSquare) : 0;
            const double magnitude = rms ? .5 * std::log(meanSquare + 1e-30) : square ? clipped * clipped : std::sqrt(clipped * clipped + 1e-8);
            const double over = (magnitude - diode) * sharp, rect = (over > 30 ? over : std::log1p(std::exp(over))) / sharp;
            const double open = over > 30 ? 1 : 1 / (1 + std::exp(-over)), slope = square ? 2 * clipped : clipped / magnitude;
            Tangent dRect;
            for (size_t m = 0; m < dRect.size(); ++m) {
                dMeanSquare[m] += rms ? rmsMix * (2 * clipped * dClipped[m] - dMeanSquare[m]) : 0;
                dRect[m] = open * (rms ? .5 * dMeanSquare[m] / (meanSquare + 1e-30) : slope * dClipped[m]);
            }
            dRect[6] -= open;
            const bool rising = rect > level;
            const double mix = rising ? attack : release;
            for (size_t j = 0; j < dLevel.size(); ++j)
                dLevel[j] += mix * (dRect[j] - dLevel[j]);
            dLevel[rising ? 0 : 1] += dMix[rising ? 0 : 1] * (rect - level);
            level += mix * (rect - level);
        }
    };
    const auto add = [&](Sums& sum, const std::array<double, features>& phi, double w, double c) {
        for (size_t a = 0; a < features && phi[a] != 0; ++a) {
            for (size_t b = a; b < features && phi[b] != 0; ++b)
                sum[a * features + b] += w * phi[a] * phi[b];
            sum[features * features + a] += w * phi[a] * c;
        }
        sum[features * features + features] += w * c * c;
        sum[features * features + features + 1] += w;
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
    // the map by sign-constrained weighted least squares, its slopes all of one sign; its rest is Full's at the defaults, measured: where the
    // gain law is flat the loss cannot see it, and the cut's gain still moves with it
    const auto solve = [&](const auto& sum, std::array<double, features>& best) {
        double bestLoss = 1e300;
        for (const double sign : {1., -1.}) {
            std::array<double, features> map{measured[0].rest};
            for (int sweep = 0; sweep < 300; ++sweep)
                for (size_t a = 1; a < features; ++a) {
                    double r = sum[features * features + a];
                    for (size_t b = 0; b < features; ++b)
                        r -= b == a ? 0 : sum[std::min(a, b) * features + std::max(a, b)] * map[b];
                    const double diagonal = sum[a * features + a];
                    map[a] = diagonal <= 0 ? 0 : sign * std::max(0., sign * r / diagonal);
                }
            if (const double loss = error(sum, map); loss < bestLoss)
                bestLoss = loss, best = map;
        }
        return bestLoss;
    };
    // tables away from zero cost a little, so a control the probes leave undetermined keeps the defaults' law; the loss is the mean over
    // samples of the weighted squares, dB squared once the weights are the law's secant, so a factor of ten costs a thousandth of a dB squared
    constexpr double ridge = 2e-4;
    std::vector<Sums> perSetting(count);
    const auto from = static_cast<size_t>(rate / 8);
    const auto samples = [&] { return static_cast<double>(std::ranges::count(active, 1) * (length - from)); };
    // the loss: Full's control against the map of the level the detector plays from Full's sense, each setting's map at its scale and offset,
    // the map the least-squares optimum, so the loss moves with the parameters only through the levels; with `g`, its gradient
    const auto evaluate = [&](const Vec& p, Vec* g) {
        perSetting.assign(count, Sums{});
        parallel(threads, count, &cancel, [&](size_t, size_t s) {
            if (!active[s])
                return true;
            const auto law = lawsAt(p, s);
            const float *c = controlAt(s), *w = weight.data() + s * length;
            tangents(p, law, s, [&](size_t i, double level, const Tangent&) {
                if (i >= from)
                    add(perSetting[s], hinges(level, law[lawCount]), w[i], c[i] - offsetOf[s]);
            });
            return true;
        });
        Sums sum{};
        for (const auto& part : perSetting)
            for (size_t j = 0; j < sum.size(); ++j)
                sum[j] += part[j];
        double f = (holdMap ? error(sum, map) : solve(sum, map)) * sum[features * features + features + 1] / samples();
        for (size_t j = 3; j < p.size(); ++j)
            f += (std::ranges::find(first, j) != first.end()) ? 0 : ridge * p[j] * p[j];
        if (!g || !std::isfinite(f))
            return std::isfinite(f) ? f : HUGE_VAL;
        std::vector<Vec> shares(count, Vec(p.size()));
        parallel(threads, count, &cancel, [&](size_t, size_t s) {
            if (!active[s])
                return true;
            const auto law = lawsAt(p, s);
            const float *c = controlAt(s), *w = weight.data() + s * length;
            Tangent d{};
            double dScale = 0;
            tangents(p, law, s, [&](size_t i, double level, const Tangent& dLevel) {
                if (i < from)
                    return;
                const auto phi = hinges(level, law[lawCount]);
                const double mapped = std::inner_product(phi.begin() + 1, phi.end(), map.begin() + 1, 0.);
                const double e = 2 * w[i] * (map[0] + offsetOf[s] + mapped - c[i]);
                dScale += e * mapped;
                if (const size_t j = hingeAt(level); j > 0 && j < features)
                    for (size_t m = 0; m < d.size(); ++m)
                        d[m] += e * law[lawCount] * map[j] * dLevel[m];
            });
            auto& share = shares[s];
            for (size_t l = 0; l < lawsFitted; ++l)
                for (const auto& [j, wt] : reads[s][l])
                    share[j] += wt * (l < lawCount ? d[l] : dScale + d[lawCount + 3]);
            share[0] += d[4], share[1] += d[5], share[2] += (p[2] < 0 ? -1 : 1) * d[6];
            return true;
        });
        g->assign(p.size(), 0);
        for (const auto& share : shares)
            for (size_t j = 0; j < p.size(); ++j)
                (*g)[j] += share[j] / samples();
        for (size_t j = 0; j < p.size(); ++j)
            (*g)[j] = !loose[j] ? 0 : (*g)[j] + (j < 3 || std::ranges::find(first, j) != first.end() ? 0 : 2 * ridge * p[j]);
        // a loop that rings grows its derivatives without bound (the LA-2A's overflowed): refused like an overflow
        return std::ranges::all_of(*g, [](double v) { return std::isfinite(v); }) ? f : HUGE_VAL;
    };
    report("fitting the sidechain", .75);
    // stage one: the defaults alone; the sidechain gain and the diode on a grid first (a gate's threshold sits 40 dB under the loudest sense,
    // where only a gain that brings it to the diode makes an edge), then L-BFGS on the clip, the peak and the diode
    active[0] = 1;
    for (const size_t j : {size_t{0}, size_t{1}, size_t{2}, first[3]})
        loose[j] = 1;
    std::vector<std::pair<double, Vec>> starts;
    for (const double gain : {-1., 0., 1., 2., 3., 4., 5.})
        for (const double diode : {0., .1, .3, .6})
            for (const double sharp : {20., 80.})
                for (const double form : {0., 1., 2., 3., 4.}) {
                    auto p = start;
                    p[first[2]] += gain * std::log(4.), p[2] = diode, p[sharpAt] = std::log(sharp), p[squareAt] = std::min(form, 2.);
                    p[rmsAt] = std::log(.002 * std::pow(4., std::max(form - 2, 0.)));
                    starts.emplace_back(evaluate(p, nullptr), p);
                }
    std::ranges::sort(starts, {}, &std::pair<double, Vec>::first);
    const double startLoss = starts[0].first;
    // stage one runs from three gains: where the loudest sense drives the clip (the start the Lindell and the 1176 fit best from, which the
    // first-order loss never ranked first) and the grid's two best other gains, each with its best diode
    std::vector<Vec> runs;
    const auto sameGain = [&](const Vec& a, const Vec& b) { return std::abs(a[first[2]] - b[first[2]]) < 1e-9; };
    for (const auto& candidate : starts | std::views::values)
        if (runs.empty() ? sameGain(candidate, start) : runs.size() < 3 && std::ranges::none_of(runs, [&](const Vec& r) { return sameGain(r, candidate); }))
            runs.push_back(candidate);
    // iteratively reweighted: each later pass weighs a sample by the law's secant between Full's control and the fitted one, so its loss is
    // the dB of gain the fit misses, also where the fitted control falls off a knee that Full's stays above; per setting the rms of that dB
    std::vector<double> missDb(count);
    const auto reweight = [&](const Vec& p) {
        evaluate(p, nullptr);
        parallel(threads, count, &cancel, [&](size_t, size_t s) {
            if (!active[s])
                return true;
            const auto law = lawsAt(p, s);
            double squares = 0;
            tangents(p, law, s, [&](size_t i, double level, const Tangent&) {
                const auto phi = hinges(level, law[lawCount]);
                const double c = controlAt(s)[i], fit = std::inner_product(phi.begin(), phi.end(), map.begin(), offsetOf[s]);
                const double secant = std::abs(fit - c) > 1e-3 * span ? (lawAt(fit) - lawAt(c)) / (fit - c) : slopeAt(c);
                weight[s * length + i] = static_cast<float>(music(i) * (secant * secant + .1 * std::pow(10 / span, 2)));
                squares += i < from ? 0 : music(i) * std::pow(lawAt(fit) - lawAt(c), 2);
            });
            missDb[s] = std::sqrt(squares / shares);
            return true;
        });
    };
    // the times, as the old staircase calibration set them from bursts: the defaults' (stage one) or per anchor (stage two) its replayed attack
    // and release against Full's, by the log of their ratio, three times; a setting the burst does not move keeps its start
    std::vector<float> played(count * length);
    std::vector<std::pair<double, double>> replayed(count);
    const auto retime = [&](Vec& p, bool base, int rounds = 3) {
        for (int round = 0; round < rounds; ++round) {
            evaluate(p, nullptr);
            std::vector<std::array<std::optional<double>, 2>> ratio(count);
            parallel(threads, count, &cancel, [&](size_t, size_t s) {
                if (!active[s])
                    return true;
                const auto law = lawsAt(p, s);
                float* out = played.data() + s * length;
                tangents(p, law, s, [&](size_t i, double level, const Tangent&) {
                    const auto phi = hinges(level, law[lawCount]);
                    out[i] = static_cast<float>(std::inner_product(phi.begin(), phi.end(), map.begin(), offsetOf[s]));
                });
                replayed[s] = timesOf(out);
                if (const auto [rise, fall] = replayed[s]; rise > 0 && measured[s].rise > 0)
                    ratio[s] = {std::log(measured[s].rise / rise), std::log(measured[s].fall / fall)};
                return true;
            });
            for (size_t l = 0; l < 2; ++l) {
                const auto by = [&](size_t s) { return std::isfinite(ratio[s][l].value_or(0)) ? std::clamp(ratio[s][l].value_or(0), -1.5, 1.5) : 0; };
                if (base)
                    p[first[l]] += by(0);
                for (size_t m = 0; m < moving.size() && !base; ++m)
                    for (size_t a = 0; a < controls[moving[m]].anchors.size(); ++a)
                        if (const auto s = rowOf(moving[m], controls[moving[m]].anchors[a]); s && *s && active[*s])
                            p[tableAt[m][l] + a] += by(*s);
            }
            // within a factor 8 of the burst's own times, so a time the replay cannot reach does not run off
            for (size_t j = 0; j < p.size(); ++j)
                p[j] = timeParameter[j] ? std::clamp(p[j], start[j] - std::log(8.), start[j] + std::log(8.)) : p[j];
        }
    };
    const Setting plan = setting(Kind::dynamics);
    Vec fitted = start;
    constexpr int passes = 4;
    const auto stage = [&](bool base) {
        for (int pass = 0; pass < passes; ++pass) {
            if (pass)
                reweight(fitted);
            retime(fitted, base);
            fitted = lbfgs([&](const Vec& p, Vec& g) { return evaluate(p, &g); }, fitted, pass ? plan.iterations / 2 : plan.iterations,
                           [&](int it, double, int) { report("fitting the sidechain", .75 + .125 * (!base + (pass + double(it) / plan.iterations) / passes)); });
            if (cancel)
                return false;
            // an anchor's map scale stays within a factor 2 of the defaults': a steeper map raised a feedback compressor's loop gain until it
            // rang in the circuit (the Lindell's Attack=2 at 4.5 fitted 5 dB in training and played 11)
            for (size_t m = 0; m < moving.size() && !base; ++m)
                for (size_t a = 0; a < controls[moving[m]].anchors.size(); ++a)
                    fitted[tableAt[m][lawCount] + a] = std::clamp(fitted[tableAt[m][lawCount] + a], -std::numbers::ln2, std::numbers::ln2);
        }
        retime(fitted, base);
        return true;
    };
    // the Lite's JSON for parameters p, with the map and knots as they stand
    const auto profileOf = [&](const Vec& p) {
        std::ostringstream text;
        text.precision(10);
        text << R"({"format": "livewdf-dynamics-light", "version": 1, "device": ")" << document.name << R"(", "sample_rate": 48000, "removed": [)";
        for (size_t i = 0; i < gone.size(); ++i)
            text << (i ? ", " : "") << '"' << gone[i] << '"';
        text << R"(], "sense": {"part": ")" << sense.first << R"(", "pin": )" << sense.second << R"(}, "control": {"part": ")" << controlPin.first
             << R"(", "pin": )" << controlPin.second << R"(}, "highpass": {"hz": 30, "q": 0.707}, "peak": {"hz": )" << std::exp(p[1])
             << R"(, "q": 0.7}, "clip_volts": )" << std::exp(p[0]) << R"(, "diode_volts": )" << std::abs(p[2])
             << R"(, "diode_sharpness": )" << std::exp(p[sharpAt]) << (p[squareAt] > 1.5 ? R"(, "detector": "rms", "rms_seconds": )" + std::to_string(std::exp(p[rmsAt])) : p[squareAt] > .5 ? R"(, "detector": "square")" : "") << R"(, "quiescent_volts": )" << map[0] << R"(, "knots": [)";
        for (int j = 0; j < features - 1; ++j)
            text << (j ? ", " : "") << knots[j] + (p[squareAt] > 1.5 ? 0 : std::log1p(std::exp(-std::exp(p[sharpAt]) * std::abs(p[2]))) / std::exp(p[sharpAt]));
        text << R"(], "slopes": [)";
        for (int j = 1; j < features; ++j)
            text << (j > 1 ? ", " : "") << map[static_cast<size_t>(j)];
        text << "]";
        const auto tables = [&](const char* name, const auto& value, double base) {
            text << R"(, ")" << name << R"(": {"knob": "", "values": [)" << base << R"(], "by": [)";
            for (size_t m = 0; m < moving.size(); ++m) {
                text << (m ? ", " : "") << R"({"knob": ")" << controls[moving[m]].name << R"(", "values": [)";
                for (const auto& row : controls[moving[m]].rows)
                    text << (&row == controls[moving[m]].rows.data() ? "" : ", ") << value(m, row);
                text << "]}";
            }
            text << "]}";
        };
        for (size_t l = 0; l < lawsFitted; ++l)
            tables(l < lawCount ? laws[l] : "scale", [&](size_t m, const std::vector<double>& row) {
                return std::exp(std::inner_product(row.begin(), row.end(), p.begin() + static_cast<std::ptrdiff_t>(tableAt[m][l]), 0.));
            }, std::exp(p[first[l]]));
        tables("offset", [&](size_t m, const std::vector<double>& row) { return std::inner_product(row.begin(), row.end(), offsets[m].begin(), 0.); }, 0.);
        return text.str() + "}";
    };
    // each run is checked as it plays: its Lite loaded inline on the cut and played in the circuit at the defaults over the probe and a held-out
    // pool piece, against Full's output there (10 ms levels within 40 dB of the loudest, rms dB). The training miss ranked runs only loosely
    // (the LA-2A trained 3.6 and played 1.2; the NS-2 moved 0.7-2.2 dB between rounds on the run picked), and a surrogate loop misses what
    // the circuit does between the control and the sense (the LA-2A's cell lags its control)
    std::vector<float> checkIn(probe);
    checkIn.insert(checkIn.end(), heldOut, heldOut + static_cast<std::ptrdiff_t>(piece));
    const int checkLength = static_cast<int>(checkIn.size());
    std::vector<float> checkFull(checkIn.size()), checkLite(checkIn.size());
    if (!renderJobs({{&doc, row(0), checkIn.data(), checkFull.data()}}, ids, checkLength, 1, callTimers, cancel))
        return result.message = "the circuit did not render", result;
    const auto levels = [&](const std::vector<float>& y) {
        std::vector<double> db(y.size() / 480);
        for (size_t f = 0; f < db.size(); ++f)
            db[f] = 10 * std::log10(meanSquare(y.data() + f * 480, 480) + 1e-20);
        return db;
    };
    const auto fullLevels = levels(checkFull);
    const auto inCircuit = [&](const Vec& p) {
        Doc playing = doc;
        auto lite = section;
        lite.modelInline = profileOf(p), lite.fingerprint.clear();
        playing.profileSections = {lite};
        RenderJob job{&playing, row(0), checkIn.data(), checkLite.data()};
        job.dynamicsLite = true;
        if (!renderJobs({job}, ids, checkLength, 1, callTimers, cancel))
            return HUGE_VAL;
        const auto played = levels(checkLite);
        const double loudest = std::ranges::max(fullLevels);
        double squares = 0, frames = 0;
        for (size_t f = static_cast<size_t>(rate / 8 / 480); f < played.size(); ++f)
            if (fullLevels[f] > loudest - 40)
                squares += std::pow(played[f] - fullLevels[f], 2), ++frames;
        return std::sqrt(squares / std::max(frames, 1.));
    };
    const auto initial = weight;
    auto kept = std::tuple{HUGE_VAL, fitted, map, initial, knots};
    std::string checked;
    for (const auto& run : runs) {
        fitted = run;
        std::copy_n(initial.begin(), length, weight.begin());
        // the map's knots span the level the run's detector plays at the defaults, the ladder's top hinge just under its loudest, so a
        // compressor's curve has every hinge to bend on (with the ladder fixed the RNLA's level stayed under its fourth knot)
        double top = 1e-9;
        tangents(run, lawsAt(run, 0), 0, [&](size_t i, double level, const Tangent&) { top = i < from ? top : std::max(top, level); });
        for (size_t j = 0; j < knots.size(); ++j)
            knots[j] = ladder[j] * top / 4;
        if (!stage(true))
            return result.outcome = Result::Outcome::cancelled, result;
        reweight(fitted);
        const auto check = [&] {
            const double played = inCircuit(fitted);
            checked += " " + std::to_string(missDb[0]).substr(0, 5) + "/" + std::to_string(played).substr(0, 5);
            if (played < std::get<0>(kept))
                kept = {played, fitted, map, weight, knots};
        };
        check();
        // a feedback sense: again in the closed loop, the map held and the gain and the map's scale loose too, so the loop's gain and
        // timing are fitted as the Lite plays them (teacher-forced, the Dyna Comp's burst replayed a 277 ms attack and played 132)
        if (feedback) {
            closedLoop = holdMap = true;
            loose[first[2]] = loose[first[lawCount]] = 1;
            if (!stage(true))
                return result.outcome = Result::Outcome::cancelled, result;
            reweight(fitted);
            check();
            closedLoop = holdMap = false;
            loose[first[2]] = loose[first[lawCount]] = 0;
        }
    }
    log("dynamics runs, training / in-circuit dB at the defaults:" + checked);
    if (!std::isfinite(std::get<0>(kept)))
        return result.message = "no run played in the circuit", result;
    std::tie(std::ignore, fitted, map, weight, knots) = kept;
    // stage two: the map and the defaults held, each moving control's gain, peak gain and scale at its other anchors on the settings that
    // move only it
    holdMap = true;
    closedLoop = feedback;
    std::ranges::fill(loose, 0);
    active[0] = 0;
    for (size_t m = 0; m < moving.size(); ++m)
        for (size_t a = 0; a < controls[moving[m]].anchors.size(); ++a)
            if (const auto s = rowOf(moving[m], controls[moving[m]].anchors[a]); s && *s) {
                active[*s] = 1;
                for (size_t l = 2; l < lawsFitted; ++l)
                    loose[tableAt[m][l] + a] = 1;
            }
    // each anchor's sidechain gain (where it starts to compress) on a grid of octaves first, all at once: with the map held the settings'
    // losses are apart; L-BFGS from the defaults' gain traded a threshold the Dyna Comp's Sensitivity moves 12 dB for ratio, and fourfold
    // steps left the NS-2's Threshold=1 edge 6 dB late
    // every anchor ends at the best of the defaults' laws, the grid's gain and the fit by its true dB miss: the reweighted fit alone left the
    // NS-2's Decay=0 13.6 dB short of Full's open level
    // the map's hinges past the defaults' loudest level, which stage one leaves flat (no data there): solved on the settings that reach them
    // with the rest held, slopes of the map's sign (the 1176's Input=1 drives its detector there and stopped compressing); a few passes, as
    // in a closed loop the levels move with the map
    const auto solveAbove = [&](size_t unseen) {
      for (int pass = 0; pass < 3; ++pass) {
        evaluate(fitted, nullptr);
        Sums sum{};
        for (const auto& part : perSetting)
            for (size_t j = 0; j < sum.size(); ++j)
                sum[j] += part[j];
        const double sign = std::accumulate(map.begin() + 1, map.end(), 0.) < 0 ? -1 : 1;
        for (int sweep = 0; sweep < 100; ++sweep)
            for (size_t a = unseen; a < features; ++a) {
                double r = sum[features * features + a];
                for (size_t b = 0; b < features; ++b)
                    r -= b == a ? 0 : sum[std::min(a, b) * features + std::max(a, b)] * map[b];
                const double diagonal = sum[a * features + a];
                map[a] = diagonal <= 0 ? map[a - 1] : sign * std::max(0., sign * r / diagonal);
            }
      }
    };
    std::vector<std::pair<Vec, std::vector<double>>> tried;
    solveAbove(static_cast<size_t>(std::ranges::find_if(knots, [&](double k) { return k >= knots.back() / ladder.back() * 4; }) - knots.begin()) + 1);
    reweight(fitted);
    tried.emplace_back(fitted, missDb);
    std::vector<std::pair<double, double>> bestGain(count, {HUGE_VAL, 0.});
    for (double step = -6; step <= 6; ++step) {
        auto p = fitted;
        for (size_t m = 0; m < moving.size(); ++m)
            for (size_t a = 0; a < controls[moving[m]].anchors.size(); ++a)
                if (const auto s = rowOf(moving[m], controls[moving[m]].anchors[a]); s && *s)
                    p[tableAt[m][2] + a] += step * std::numbers::ln2;
        evaluate(p, nullptr);
        for (size_t s = 1; s < count; ++s)
            if (const double loss = error(perSetting[s], map); active[s] && loss < bestGain[s].first)
                bestGain[s] = {loss, step * std::numbers::ln2};
    }
    for (size_t m = 0; m < moving.size(); ++m)
        for (size_t a = 0; a < controls[moving[m]].anchors.size(); ++a)
            if (const auto s = rowOf(moving[m], controls[moving[m]].anchors[a]); s && *s)
                fitted[tableAt[m][2] + a] += bestGain[*s].second;
    reweight(fitted);
    tried.emplace_back(fitted, missDb);
    if (std::ranges::count(active, 1) && !stage(false))
        return result.outcome = Result::Outcome::cancelled, result;
    reweight(fitted);
    for (const auto& [p, miss] : tried)
        for (size_t m = 0; m < moving.size(); ++m)
            for (size_t a = 0; a < controls[moving[m]].anchors.size(); ++a)
                if (const auto s = rowOf(moving[m], controls[moving[m]].anchors[a]); s && *s && miss[*s] < missDb[*s]) {
                    missDb[*s] = miss[*s];
                    for (size_t l = 0; l < lawsFitted; ++l)
                        fitted[tableAt[m][l] + a] = p[tableAt[m][l] + a];
                }
    std::ranges::fill(active, 1);
    reweight(fitted);
    auto replay = fitted;
    retime(replay, true, 1);
    if (const char* path = std::getenv("LIVEWDF_DYN_TRACE")) {  // experiment: Full's and the fit's control in law dB, 1 ms means per setting
        std::vector<float> trace{static_cast<float>(count)};
        for (size_t s = 0; s < count; ++s)
            for (const float* c : {controlAt(s), played.data() + s * length})
                for (size_t i = 0; i + 48 <= length; i += 48) {
                    double sum = 0;
                    for (size_t k = i; k < i + 48; ++k)
                        sum += lawAt(c[k]);
                    trace.push_back(static_cast<float>(sum / 48));
                }
        if (FILE* f = std::fopen(path, "wb"))
            std::fwrite(trace.data(), sizeof(float), trace.size(), f), std::fclose(f);
    }
    closedLoop = false;
    const double fittedLoss = evaluate(fitted, nullptr);
    if (!std::isfinite(fittedLoss))
        return result.message = "the fit overflowed", result;
    std::string perRow;
    for (size_t s = 0; s < count; ++s) {
        std::string name = s ? "" : "default";
        for (size_t q = 0; q < controls.size(); ++q)
            if (settings[s][q] != settings[0][q])
                name += (name.empty() ? "" : "+") + controls[q].name + "=" + std::to_string(settings[s][q]).substr(0, 4);
        perRow += " " + name + " " + std::to_string(missDb[s]).substr(0, 5) + " (ms " + std::to_string(static_cast<int>(1e3 * measured[s].rise)) + "/" +
                  std::to_string(static_cast<int>(1e3 * measured[s].fall)) + " vs " + std::to_string(static_cast<int>(1e3 * replayed[s].first)) + "/" +
                  std::to_string(static_cast<int>(1e3 * replayed[s].second)) + ", gain " + std::to_string(lawsAt(fitted, s)[2]).substr(0, 7) +
                  " scale " + std::to_string(lawsAt(fitted, s)[lawCount]).substr(0, 5) + "),";
    }
    log("dynamics fit at " + seconds() + " s: rms dB of gain " + std::to_string(std::sqrt(startLoss)) + " at the start (to first order), per setting:" +
        perRow);

    result.profileJson = profileOf(fitted);
    // the player on the same sense plays what the fit predicts, a sample later
    double worst = 0;
    DynamicsLight player;
    player.load(result.profileJson);
    player.prepare(rate);
    for (size_t s = 0; s < count; ++s) {
        for (const size_t q : moving)
            player.setKnob(player.knobIndex(controls[q].name), static_cast<float>(controls[q].place(settings[s][q])));
        player.reset();
        const auto law = lawsAt(fitted, s);
        double played = 0;
        tangents(fitted, law, s, [&](size_t i, double level, const Tangent&) {
            const auto phi = hinges(level, law[lawCount]);
            if (i > 0)
                worst = std::max(worst, std::abs(std::inner_product(phi.begin(), phi.end(), map.begin(), offsetOf[s]) - played));
            played = player.process(senseAt(s)[i]);
        });
    }
    if (!(worst < 1e-3 * swing))
        return result.message = "the player does not play the fit (" + std::to_string(worst) + " V apart)", result;
    result.outcome = Result::Outcome::ok;
    report("done", 1);
    return result;
}

}  // namespace livewdf::litefit

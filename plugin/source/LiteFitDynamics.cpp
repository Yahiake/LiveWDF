// Prepare Lite for a dynamics device: the grey-box form (DynamicsLight.h, greybox), fitted to Full's own gain reduction.
// Measured on the cut (the product's dynamics section, SectionDetect.cpp, with its nonlinear parts gone and a rail on the
// gain element's control net, held at volts across Full's control range): the gain law, the open level (the volts the
// cell is widest at), whether the sense follows the control (a feedback detector), the cell's colour at held depths and
// the open path's response. Full and the open cut on the pool (and on a few pieces at each other switch throw) give the
// gain reduction in 1 ms frames: their level ratio. Fitted as Giannoulis, Massberg and Reiss split a compressor: the
// linear path (pre and post biquads, make-up per control), the cell's shaper on its held-depth tones, then the detector
// teacher-forced on Full's trajectory (its input the open path, or for a feedback detector the open path at Full's gain): its
// static curve on level steps, its ballistics on tone bursts, growing a stage only when held-out error drops, then on the
// programme rows and for a feedback detector in the closed loop, each kept only when held-out error drops.
// Every reduction runs in piece order, so the fit repeats bit for bit.
#include "DynamicsLight.h"
#include "LiteFitCore.h"
#include "LitePool.h"
#include "format/ControlGroups.h"
#include "format/Document.h"
#include "format/PartLibrary.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <numbers>
#include <numeric>
#include <optional>
#include <set>
#include <span>
#include <sstream>

namespace livewdf::litefit {
namespace {
namespace gb = greybox;
constexpr int rate = 48000, frame = 48, dims = gb::sidechainHz + 1;
constexpr double ln10 = std::numbers::ln10;
// The fit's step per parameter: L-BFGS moves every parameter in units of its own scale.
constexpr std::array<double, gb::count> scale{10, .3, 1, 6, 20, 3, 1, 1, 1, .3, 1, 1, 1, 1, 1, 6, 6, .3, .3, .03};

using Doc = wdf::LiveWDFDocument;
using Pin = std::pair<std::string, int>;

// Forward-mode derivatives in the detector's parameters (threshold to sidechain corner), for the fit's replay.
struct Dual {
    double v = 0;
    std::array<double, dims> d{};
    Dual() = default;
    Dual(double x) : v(x) {}
};
Dual operator+(Dual a, const Dual& b) { a.v += b.v; for (int i = 0; i < dims; ++i) a.d[i] += b.d[i]; return a; }
Dual operator-(Dual a, const Dual& b) { a.v -= b.v; for (int i = 0; i < dims; ++i) a.d[i] -= b.d[i]; return a; }
Dual operator*(Dual a, const Dual& b) { for (int i = 0; i < dims; ++i) a.d[i] = a.d[i] * b.v + a.v * b.d[i]; a.v *= b.v; return a; }
Dual operator/(Dual a, const Dual& b) { for (int i = 0; i < dims; ++i) a.d[i] = (a.d[i] * b.v - a.v * b.d[i]) / (b.v * b.v); a.v /= b.v; return a; }
Dual operator*(double k, Dual a) { a.v *= k; for (auto& x : a.d) x *= k; return a; }
Dual operator*(Dual a, double k) { return k * a; }
Dual& operator+=(Dual& a, const Dual& b) { return a = a + b; }
Dual chain(Dual a, double value, double slope) { a.v = value; for (auto& x : a.d) x *= slope; return a; }
Dual exp(const Dual& a) { const double e = std::exp(a.v); return chain(a, e, e); }
Dual log(const Dual& a) { return chain(a, std::log(a.v), 1 / a.v); }
Dual tanh(const Dual& a) { const double t = std::tanh(a.v); return chain(a, t, 1 - t * t); }
Dual abs(const Dual& a) { return chain(a, std::abs(a.v), a.v < 0 ? -1 : 1); }
Dual sqrt(const Dual& a) { const double r = std::sqrt(a.v); return chain(a, r, .5 / r); }
Dual sin(const Dual& a) { return chain(a, std::sin(a.v), std::cos(a.v)); }
Dual cos(const Dual& a) { return chain(a, std::cos(a.v), -std::sin(a.v)); }
bool operator>(const Dual& a, const Dual& b) { return a.v > b.v; }
bool operator<(const Dual& a, const Dual& b) { return a.v < b.v; }
double value(double x) { return x; }
double value(const Dual& x) { return x.v; }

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

// A frame's level and the harmonics of a 1 kHz tone, by the DFT over whole cycles
double harmonicDb(const float* y, int n, int harmonic) {
    std::complex<double> sum;
    for (int i = 0; i < n; ++i)
        sum += static_cast<double>(y[i]) * std::polar(1., -2 * std::numbers::pi * 1000. * harmonic * i / rate);
    return 20 * std::log10(std::abs(sum) * 2 / n + 1e-12);
}

// One piece the detector trains on: the input, Full's output and the open cut's, the controls' positions
struct Row {
    const float *x, *y, *open;
    std::vector<double> position;
    bool heldOut = false;
    size_t length = 0;
    std::vector<float> u, source;  // the open path's output, and a feedback detector's teacher-forced input
    std::vector<float> target, floor, weight;  // per frame: Full's gain in dB, the floor's, the frame's weight (0: unscored)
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
    const auto began = std::chrono::steady_clock::now();
    const auto log = [&](const std::string& line) {
        if (say)
            say(std::to_string(static_cast<int>(std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count())) + " s " + line);
    };
    const auto fail = [&](const std::string& why) { return result.outcome = cancel ? Result::Outcome::cancelled : Result::Outcome::failed, result.message = why, result; };
    Doc doc = document;
    doc.powerAmpProfile.clear();
    doc.profileSections.clear();
    auto section = given;
    for (const auto& found : document.detectedSections())
        if (found.type == "dynamics" && !found.parts.empty() && (section.parts.empty() || section.ports.empty()))
            section = found;
    const auto control = std::ranges::find(section.ports, std::string("control"), &wdf::ProfileSection::Port::role);
    if (section.parts.empty() || control == section.ports.end())
        return fail("the circuit has no sidechain the product can cut");

    // the cut: the section's nonlinear parts go, a rail holds the control net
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
    // a kept part's pin on the net, the gain element's first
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
    // the sense: from the section's sense ports through its kept parts, never across the control, a supply or the input
    std::set<std::string> supply{doc.groundNode, doc.inputNet()};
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
    Pin sense;
    for (const auto& net : order)
        if (sense.first.empty())
            sense = pinOn(net, false);
    if (controlPin.first.empty() || sense.first.empty())
        return fail("the sidechain's control or sense has no kept part");
    const auto cutAt = [&](const Doc& from, double volts) {
        Doc light;
        std::string error;
        from.makeDynamicsLightDocument(gone, controlPin.first, controlPin.second, volts, "LIGHT_CONTROL", light, error);
        return light;
    };

    // the controls: every knob (the pool's columns where it has them) and every switch
    std::vector<DynamicsLight::Control> controls;
    std::vector<std::vector<std::string>> members;
    std::vector<size_t> column;
    std::vector<std::string> ids;
    for (const auto& group : wdf::potControlGroups(doc)) {
        const auto& first = *std::ranges::find(parts, group.members.front().id, &wdf::SchematicComponent::id);
        const double position = first.values.contains("pos") ? first.values.at("pos") : .5;
        column.push_back(static_cast<size_t>(std::ranges::find(pool.knobs, group.name, &Knob::name) - pool.knobs.begin()));
        controls.push_back({group.name, 0, position, static_cast<float>(position), first.properties.contains("taper") ? first.properties.at("taper") : "Linear",
                            first.values.contains("taperMid") ? first.values.at("taperMid") : 0., column.back() < pool.knobs.size() && pool.knobs[column.back()].level});
        members.emplace_back();
        for (const auto& m : group.members)
            members.back().push_back(m.id), ids.push_back(m.id);
    }
    for (const auto& group : wdf::switchControlGroups(doc)) {
        const auto& first = *std::ranges::find(parts, group.members.front().id, &wdf::SchematicComponent::id);
        const int throws = wdf::switchResThrowCount(first);
        const double position = static_cast<double>(wdf::switchResPosition(first)) / (throws - 1);
        controls.push_back({group.name, throws, position, static_cast<float>(position), "Linear", 0., false});
        members.emplace_back();
        for (const auto& m : group.members)
            members.back().push_back(m.id);
        column.push_back(pool.knobs.size());
    }
    const size_t k = pool.knobs.size(), n = static_cast<size_t>(pool.pieces()), piece = static_cast<size_t>(pool.length);
    const auto knobRow = [&](size_t i) {  // the pool piece's knob values, one per member id
        std::vector<double> values;
        for (size_t q = 0; q < controls.size(); ++q)
            if (controls[q].throws == 0)
                values.insert(values.end(), members[q].size(), column[q] < k ? pool.positions[i * k + column[q]] : controls[q].defaultPosition);
        return values;
    };
    const auto thrown = [&](size_t q, int at) {
        Doc d = doc;
        for (auto& p : d.components)
            if (std::ranges::find(members[q], p.id) != members[q].end())
                p.properties["select"] = std::to_string(at);
        return d;
    };
    report("measuring the cell", 0);

    // the control at rest and across the pool's loudest pieces, then the gain law over that range
    const Doc controlFull = probeAt(doc, controlPin);
    std::vector<size_t> loud(n);
    std::iota(loud.begin(), loud.end(), size_t{0});
    std::ranges::stable_sort(loud, [&](size_t a, size_t b) { return meanSquare(pool.input.data() + a * piece, pool.length) > meanSquare(pool.input.data() + b * piece, pool.length); });
    loud.resize(std::min<size_t>(8, n));
    const auto soft = tones({{.01, 150.}, {.01, 1000.}, {.01, 4000.}}, rate / 2);
    std::vector<float> volts((loud.size() + 1) * piece);
    std::vector<double> defaults;
    for (size_t q = 0; q < controls.size(); ++q)
        if (controls[q].throws == 0)
            defaults.insert(defaults.end(), members[q].size(), controls[q].defaultPosition);
    std::vector<RenderJob> jobs{{&controlFull, defaults, soft.data(), volts.data(), nullptr, rate / 2}};
    for (size_t j = 0; j < loud.size(); ++j)
        jobs.push_back({&controlFull, knobRow(loud[j]), pool.input.data() + loud[j] * piece, volts.data() + (j + 1) * piece});
    if (!renderJobs(jobs, ids, pool.length, threads, callTimers, cancel))
        return fail("the control did not render");
    const double rest = volts[static_cast<size_t>(rate / 2 - 1)];
    const auto range = std::ranges::minmax(std::span(volts).subspan(piece + static_cast<size_t>(leadIn)));
    const double low = std::min<double>(range.min, rest), high = std::max<double>(range.max, rest);
    constexpr int grid = 16;
    const double span = std::max<double>(high - low, 1e-3), from = low - .05 * span, width = 1.1 * span;
    const auto law = gainLaw([&](double v) { return cutAt(doc, v); }, from, width, grid, threads, callTimers, cancel);
    if (law.empty())
        return fail("the gain law did not render");
    // the open reference is the cell at rest, as it plays a soft signal; a gate rests closed, so its reference is the law's peak
    const auto peak = std::ranges::max_element(law) - law.begin(), deep = std::ranges::min_element(law) - law.begin();
    const double restAt = std::clamp((rest - from) / width * (grid - 1), 0., grid - 1.), lawSpan = law[static_cast<size_t>(peak)] - law[static_cast<size_t>(deep)],
                 restDepth = law[static_cast<size_t>(peak)] - std::lerp(law[static_cast<size_t>(restAt)], law[std::min<size_t>(static_cast<size_t>(restAt) + 1, grid - 1)], restAt - std::floor(restAt));
    const bool restsOpen = restDepth < lawSpan / 2;
    const auto open = restsOpen ? static_cast<std::ptrdiff_t>(std::lround(restAt)) : peak;
    const double openVolts = restsOpen ? rest : from + width * static_cast<double>(peak) / (grid - 1);
    // the volts the cell plays `db` under its open level at, between the open and the deepest grid points
    const auto voltsAt = [&](double db) {
        const int step = deep > open ? 1 : -1;
        for (auto g = open; g != deep; g += step)
            if (law[static_cast<size_t>(g + step)] <= law[static_cast<size_t>(open)] - db) {
                const double a = law[static_cast<size_t>(g)], b = law[static_cast<size_t>(g + step)], t = (law[static_cast<size_t>(open)] - db - a) / (b - a);
                return from + width * (static_cast<double>(g) + step * t) / (grid - 1);
            }
        return from + width * static_cast<double>(deep) / (grid - 1);
    };
    const Doc openCut = cutAt(doc, openVolts);
    // feedback: the sense follows the cell; the cut at the open volts and the deepest, the sense on the soft tone
    std::array<Doc, 2> senseDocs{probeAt(openCut, sense), probeAt(cutAt(doc, voltsAt(std::min(lawSpan, 20.))), sense)};
    std::vector<float> sensed(2 * soft.size());
    if (!renderJobs({{&senseDocs[0], {}, soft.data(), sensed.data()}, {&senseDocs[1], {}, soft.data(), sensed.data() + soft.size()}}, {}, rate / 2, threads,
                    callTimers, cancel))
        return fail("the sense did not render");
    const auto acDb = [&](const float* y) {
        const int m = rate / 4;
        double mean = 0, power = 0;
        for (int i = 0; i < m; ++i)
            mean += y[rate / 4 + i] / static_cast<double>(m);
        for (int i = 0; i < m; ++i)
            power += std::pow(y[rate / 4 + i] - mean, 2) / m;
        return 10 * std::log10(power + 1e-30);
    };
    const bool feedback = std::abs(acDb(sensed.data()) - acDb(sensed.data() + soft.size())) > .5;
    log("dynamics: removed " + std::to_string(gone.size()) + " parts, control " + controlPin.first + "." + std::to_string(controlPin.second) + " rest " +
        std::to_string(rest) + " V (" + std::to_string(restDepth) + " dB under the law's peak), open " + std::to_string(openVolts) + " V, law " + std::to_string(lawSpan) + " dB deep, sense " + sense.first + "." +
        std::to_string(sense.second) + (feedback ? " follows the cell: feedback" : " does not follow the cell: feed-forward") + "; law dB from " +
        std::to_string(from) + " V by " + std::to_string(width / (grid - 1)) + " V:" + std::accumulate(law.begin(), law.end(), std::string(), [](std::string t, double v) {
            return t + " " + std::to_string(std::lround(v * 10) / 10.).substr(0, 5);
        }));

    // the open cut on the pool, and Full and the open cut on six pieces at each other switch throw; the open cut 20 dB down and
    // scaled back, so a cell that saturates when held open on loud pieces (the Dyna Comp's OTA) still gives its linear level
    std::vector<float> opened(n * piece), quiet(pool.input.size());
    std::ranges::transform(pool.input, quiet.begin(), [](float x) { return .1f * x; });
    jobs.clear();
    for (size_t i = 0; i < n; ++i)
        jobs.push_back({&openCut, knobRow(i), quiet.data() + i * piece, opened.data() + i * piece});
    std::vector<std::pair<size_t, int>> throwRows;
    std::vector<Doc> throwDocs;
    for (size_t q = 0; q < controls.size(); ++q)
        for (int t = 0; t < controls[q].throws; ++t)
            if (std::abs(t - controls[q].defaultPosition * (controls[q].throws - 1)) > .5)
                throwRows.emplace_back(q, t), throwDocs.push_back(thrown(q, t)), throwDocs.push_back(cutAt(throwDocs.back(), openVolts));
    constexpr size_t perThrow = 6;
    const auto spread = [&](size_t j) { return (2 * j + 1) * n / (2 * perThrow); };
    std::vector<float> thrownOut(2 * throwRows.size() * perThrow * piece);
    for (size_t r = 0; r < throwRows.size(); ++r)
        for (size_t j = 0; j < perThrow; ++j)
            for (size_t c = 0; c < 2; ++c)
                jobs.push_back({&throwDocs[2 * r + c], knobRow(spread(j)), (c ? quiet : pool.input).data() + spread(j) * piece,
                                thrownOut.data() + ((2 * r + c) * perThrow + j) * piece});
    // the detector's rows: six pool pieces back to back at the first one's knobs, Full and the open cut, so a slow attack or
    // release (the Dyna Comp's takes a second) settles as it does in playing; a pool piece starts from rest and ends before
    constexpr size_t longRows = 24, perLong = 6;
    const size_t longLength = perLong * piece;
    const auto spreadLong = [&](size_t j) { return (2 * j + 1) * n / (2 * longRows); };
    std::vector<float> longIn(longRows * longLength), longQuiet(longIn.size()), longOut(2 * longIn.size());
    for (size_t j = 0; j < longRows; ++j)
        for (size_t i = 0; i < longLength; ++i)
            longIn[j * longLength + i] = pool.input[(spreadLong(j) * piece + i) % pool.input.size()], longQuiet[j * longLength + i] = .1f * longIn[j * longLength + i];
    for (size_t j = 0; j < longRows; ++j)
        for (size_t c = 0; c < 2; ++c)
            jobs.push_back({c ? &openCut : &doc, knobRow(spreadLong(j)), (c ? longQuiet : longIn).data() + j * longLength, longOut.data() + (2 * j + c) * longLength, nullptr,
                            static_cast<int>(longLength)});
    // the measurement rows (level steps, then bursts at -30, -18 and -6 dBFS), Full and the open cut, at the default, each knob at 0
    // and 1 and each other switch throw; a level knob goes to .1, not 0, so the device still plays. Each setting holds one burst out.
    struct Measured {
        std::string name;
        std::vector<double> position;
        const Doc *full, *cut;
    };
    std::vector<double> defaultPosition;
    for (const auto& c : controls)
        defaultPosition.push_back(c.defaultPosition);
    std::vector<Measured> measured{{"default", defaultPosition, &doc, &openCut}};
    for (size_t q = 0; q < controls.size(); ++q)
        for (const double v : {0., 1.})
            if (controls[q].throws == 0) {
                measured.push_back({controls[q].name + "=" + std::to_string(static_cast<int>(v)), defaultPosition, &doc, &openCut});
                measured.back().position[q] = v == 0 && controls[q].level ? .1 : v;
            }
    for (size_t r = 0; r < throwRows.size(); ++r) {
        measured.push_back({controls[throwRows[r].first].name + "@" + std::to_string(throwRows[r].second), defaultPosition, &throwDocs[2 * r], &throwDocs[2 * r + 1]});
        measured.back().position[throwRows[r].first] = throwRows[r].second / (controls[throwRows[r].first].throws - 1.);
    }
    auto measureIn = levelSteps();
    std::array<size_t, 5> signalAt{0, measureIn.size()};
    for (size_t b = 0; b < 3; ++b) {
        const auto burst = toneBurst(-30. + 12 * static_cast<double>(b));
        measureIn.insert(measureIn.end(), burst.begin(), burst.end());
        signalAt[b + 2] = measureIn.size();
    }
    std::vector<float> measureQuiet(measureIn.size()), measureOut(2 * measured.size() * measureIn.size());
    std::ranges::transform(measureIn, measureQuiet.begin(), [](float x) { return .1f * x; });
    for (size_t m = 0; m < measured.size(); ++m) {
        std::vector<double> values;
        for (size_t q = 0; q < controls.size(); ++q)
            if (controls[q].throws == 0)
                values.insert(values.end(), members[q].size(), measured[m].position[q]);
        for (size_t signal = 0; signal < 4; ++signal)
            for (size_t c = 0; c < 2; ++c)
                jobs.push_back({c ? measured[m].cut : measured[m].full, values, (c ? measureQuiet : measureIn).data() + signalAt[signal],
                                measureOut.data() + (2 * m + c) * measureIn.size() + signalAt[signal], nullptr, static_cast<int>(signalAt[signal + 1] - signalAt[signal])});
    }
    report("rendering the open cell", .1);
    if (!renderJobs(jobs, ids, pool.length, threads, callTimers, cancel))
        return fail("the open cell did not render");
    if (!std::ranges::all_of(opened, [](float v) { return std::isfinite(v); }) || !std::ranges::all_of(thrownOut, [](float v) { return std::isfinite(v); }) ||
        !std::ranges::all_of(longOut, [](float v) { return std::isfinite(v); }) || !std::ranges::all_of(measureOut, [](float v) { return std::isfinite(v); }))
        return fail("the open cell is not finite");
    measureQuiet = {};
    for (size_t m = 0; m < measured.size(); ++m)
        for (size_t i = (2 * m + 1) * measureIn.size(); i < (2 * m + 2) * measureIn.size(); ++i)
            measureOut[i] *= 10;
    quiet = {};
    for (auto& v : opened)
        v *= 10;
    for (size_t r = 0; r < throwRows.size(); ++r)
        for (size_t i = (2 * r + 1) * perThrow * piece; i < (2 * r + 2) * perThrow * piece; ++i)
            thrownOut[i] *= 10;
    longQuiet = {};
    for (size_t j = 0; j < longRows; ++j)
        for (size_t i = (2 * j + 1) * longLength; i < (2 * j + 2) * longLength; ++i)
            longOut[i] *= 10;
    std::vector<Row> rows;
    for (size_t i = 0; i < n; ++i) {
        Row row{pool.input.data() + i * piece, pool.target.data() + i * piece, opened.data() + i * piece, {}, false, piece, {}, {}, {}, {}, {}};
        for (size_t q = 0; q < controls.size(); ++q)
            row.position.push_back(column[q] < k ? pool.positions[i * k + column[q]] : controls[q].defaultPosition);
        rows.push_back(std::move(row));
    }
    for (size_t r = 0; r < throwRows.size(); ++r)
        for (size_t j = 0; j < perThrow; ++j) {
            auto row = rows[spread(j)];
            row.y = thrownOut.data() + (2 * r * perThrow + j) * piece, row.open = thrownOut.data() + ((2 * r + 1) * perThrow + j) * piece;
            row.position[throwRows[r].first] = throwRows[r].second / (controls[throwRows[r].first].throws - 1.);
            row.heldOut = false;
            rows.push_back(std::move(row));
        }
    for (size_t j = 0; j < longRows; ++j) {
        auto row = rows[spreadLong(j)];
        row.x = longIn.data() + j * longLength, row.y = longOut.data() + 2 * j * longLength, row.open = longOut.data() + (2 * j + 1) * longLength;
        row.length = longLength, row.heldOut = j % 4 == 3;
        rows.push_back(std::move(row));
    }
    const size_t measuredFirst = rows.size();
    for (size_t m = 0; m < measured.size(); ++m)
        for (size_t signal = 0; signal < 4; ++signal) {
            const size_t at = 2 * m * measureIn.size() + signalAt[signal];
            rows.push_back({measureIn.data() + signalAt[signal], measureOut.data() + at, measureOut.data() + at + measureIn.size(), measured[m].position,
                            signal == 1 + m % 3, signalAt[signal + 1] - signalAt[signal], {}, {}, {}, {}, {}});
        }

    // the open path's response (noise) and the cell's colour (1 kHz at -30, -18 and -6 dBFS) at 0, 6, 12 and 20 dB of depth
    const int noiseLength = rate / 2, toneLength = rate / 5, probeLength = noiseLength + 3 * toneLength;
    std::vector<float> probe(static_cast<size_t>(probeLength));
    std::uint32_t seed = 1;
    for (int i = 0; i < noiseLength; ++i)
        probe[static_cast<size_t>(i)] = static_cast<float>(.0447 * ((seed = seed * 1664525u + 1013904223u) / 4294967296. * 2 - 1) * std::sqrt(3.));
    for (int s = 0; s < 3; ++s)
        for (int i = 0; i < toneLength; ++i)
            probe[static_cast<size_t>(noiseLength + s * toneLength + i)] =
                static_cast<float>(std::numbers::sqrt2 * std::pow(10., (-30 + 12 * s) / 20.) * std::sin(2 * std::numbers::pi * 1000 * i / rate));
    std::vector<double> depths{0};
    for (const double d : {6., 12., 20.})
        if (d < lawSpan - 1)
            depths.push_back(d);
    std::vector<Doc> depthDocs;
    for (const double d : depths)
        depthDocs.push_back(d == 0 ? openCut : cutAt(doc, voltsAt(d)));
    std::vector<float> probed(depths.size() * probe.size());
    jobs.clear();
    for (size_t d = 0; d < depths.size(); ++d)
        jobs.push_back({&depthDocs[d], defaults, probe.data(), probed.data() + d * probe.size(), nullptr, probeLength});
    if (!renderJobs(jobs, ids, probeLength, threads, callTimers, cancel))
        return fail("the cell's probe did not render");
    for (size_t d = 0; d < depths.size(); ++d)
        if (!std::ranges::all_of(std::span(probed).subspan(d * probe.size(), probe.size()), [](float v) { return std::isfinite(v); }))
            return fail("the cell's probe at " + std::to_string(depths[d]) + " dB is not finite");
    // band levels, third octaves 25 Hz to 16 kHz, of a response by Welch's method
    std::vector<double> bands;
    for (double hz = 25; hz < 17000; hz *= std::pow(2., 1. / 3))
        bands.push_back(hz);
    const auto bandDb = [&](const float* y) {
        constexpr int size = 4096;
        std::vector<double> in(bands.size()), out(bands.size());
        for (int at = 0; at + size <= noiseLength; at += size / 2)
            for (size_t b = 0; b < bands.size(); ++b)
                for (int bin = static_cast<int>(bands[b] / std::pow(2., 1. / 6) * size / rate) + 1; bin <= static_cast<int>(bands[b] * std::pow(2., 1. / 6) * size / rate); ++bin) {
                    std::complex<double> sx, sy;
                    for (int i = 0; i < size; ++i) {
                        const double w = .5 - .5 * std::cos(2 * std::numbers::pi * i / size);
                        const auto e = std::polar(w, -2 * std::numbers::pi * bin * i / size);
                        sx += static_cast<double>(probe[static_cast<size_t>(at + i)]) * e, sy += static_cast<double>(y[at + i]) * e;
                    }
                    in[b] += std::norm(sx), out[b] += std::norm(sy);
                }
        std::vector<double> db(bands.size());
        for (size_t b = 0; b < bands.size(); ++b)
            db[b] = 10 * std::log10((out[b] + 1e-30) / (in[b] + 1e-30));
        return db;
    };
    const auto fullResponse = bandDb(probed.data());
    const auto responseDb = [&](const std::array<double, 5>& pre, const std::array<double, 5>& post, double hz) {
        const auto z = std::polar(1., -2 * std::numbers::pi * hz / rate);
        double db = 0;
        for (const auto* shape : {&pre, &post}) {
            const auto c = gb::analog(*shape, rate);
            db += 20 * std::log10(std::abs((c[0] + c[1] * z + c[2] * z * z) / (1. + c[3] * z + c[4] * z * z)) + 1e-30);
        }
        return db;
    };
    std::array<double, 5> pre{1, 1, 1, 50, .7}, post{1, 1, 1, 10000, .7};
    {
        double mean = 0;
        for (const double db : fullResponse)
            mean += db / static_cast<double>(fullResponse.size());
        const double g = std::pow(10., mean / 20);
        pre = {g, g, g, 50, .7};
        const auto unpack = [&](const Vec& p) {  // weights, log Hz, log Q
            for (size_t i = 0; i < 5; ++i)
                pre[i] = i < 3 ? p[i] : std::exp(p[i]), post[i] = i < 3 ? p[5 + i] : std::exp(p[5 + i]);
        };
        const auto miss = [&](const Vec& p) {
            unpack(p);
            double sum = 0;
            for (size_t b = 0; b < bands.size(); ++b)
                sum += std::pow(responseDb(pre, post, bands[b]) - fullResponse[b], 2);
            return std::isfinite(sum) ? sum / static_cast<double>(bands.size()) : 1e30;
        };
        Vec start{g, g, g, std::log(50.), std::log(.7), 1, 1, 1, std::log(10000.), std::log(.7)};
        const auto fitted = lbfgs(forwardDifferences([&](const std::vector<Vec>& points) {
            Vec losses;
            for (const auto& p : points)
                losses.push_back(miss(p));
            return losses;
        }, 1e-6), start, 200, [](int, double, int) {});
        const double before = miss(start), after = miss(fitted);
        unpack(after < before ? fitted : start);
        log("dynamics: open response rms " + std::to_string(std::sqrt(before)) + " -> " + std::to_string(std::sqrt(std::min(before, after))) + " dB over " +
            std::to_string(bands.size()) + " bands");
    }
    // the polarity: the open path's sign against the cut's on the noise
    {
        DynamicsLight probeLite;
        std::ostringstream s;
        s.precision(17);
        s << R"({"format": "livewdf-dynamics-light", "whole": {"pre": [)";
        for (size_t i = 0; i < 5; ++i)
            s << (i ? ", " : "") << pre[i];
        s << R"(], "post": [)";
        for (size_t i = 0; i < 5; ++i)
            s << (i ? ", " : "") << post[i];
        s << "]}}";
        probeLite.load(s.str());
        probeLite.prepare(rate);
        std::vector<float> y(probe.begin(), probe.begin() + noiseLength);
        probeLite.processWhole(y.data(), noiseLength);
        double dot = 0;
        for (int i = noiseLength / 4; i < noiseLength; ++i)
            dot += y[static_cast<size_t>(i)] * static_cast<double>(probed[static_cast<size_t>(i)]);
        if (dot < 0)
            for (size_t i = 0; i < 3; ++i)
                post[i] = -post[i];
    }
    const auto filter = [](const lite::Coefficients<double>& c, const float* x, float* y, size_t count) {
        double z1 = 0, z2 = 0;
        for (size_t i = 0; i < count; ++i) {
            const double in = x[i], out = c[0] * in + z1;
            z1 = c[1] * in - c[3] * out + z2, z2 = c[2] * in - c[4] * out;
            y[i] = static_cast<float>(out);
        }
    };
    const auto preC = gb::analog(pre, rate), postC = gb::analog(post, rate);
    for (auto& row : rows) {
        row.u.resize(row.length);
        filter(preC, row.x, row.u.data(), row.length);
    }

    // the parameters: a base and per control a curve (pinned to 0 at the default), all in units of their scale
    struct Term {
        int parameter;
        size_t control, first, points;
    };
    struct Layout {
        std::array<int, gb::count> base;
        std::vector<Term> terms;
        std::array<double, gb::count> fixed = gb::identity;
        bool square = false, feedback = false;
    };
    // per row and control, the curve points' weights at its position less theirs at the default
    const auto weights = [&](const Row& row, size_t q) {
        const auto& c = controls[q];
        const size_t points = c.throws > 0 ? static_cast<size_t>(c.throws) : 6;
        std::vector<double> w(points);
        for (const auto [position, sign] : {std::pair{row.position[q], 1.}, {c.defaultPosition, -1.}}) {
            const double scaled = DynamicsLight::axis(c, position) * static_cast<double>(points - 1);
            if (c.throws > 0) {
                w[static_cast<size_t>(std::lround(scaled))] += sign;
                continue;
            }
            const size_t i = std::min(static_cast<size_t>(scaled), points - 2);
            w[i] += sign * (1 - (scaled - static_cast<double>(i))), w[i + 1] += sign * (scaled - static_cast<double>(i));
        }
        return w;
    };
    std::vector<std::vector<std::vector<double>>> rowWeights;
    for (const auto& row : rows) {
        rowWeights.emplace_back();
        for (size_t q = 0; q < controls.size(); ++q)
            rowWeights.back().push_back(weights(row, q));
    }
    const auto curved = [&](Layout& layout, Vec& theta, int p, double start) {
        layout.base[static_cast<size_t>(p)] = static_cast<int>(theta.size());
        theta.push_back(start / scale[static_cast<size_t>(p)]);
        for (size_t q = 0; q < controls.size(); ++q) {
            const size_t points = controls[q].throws > 0 ? static_cast<size_t>(controls[q].throws) : 6;
            layout.terms.push_back({p, q, theta.size(), points});
            theta.insert(theta.end(), points, 0.);
        }
    };
    const auto valuesAt = [&](const Layout& layout, const Vec& theta, size_t r) {
        auto v = layout.fixed;
        for (int p = 0; p < gb::count; ++p)
            if (layout.base[static_cast<size_t>(p)] >= 0)
                v[static_cast<size_t>(p)] = theta[static_cast<size_t>(layout.base[static_cast<size_t>(p)])] * scale[static_cast<size_t>(p)];
        for (const auto& t : layout.terms)
            for (size_t j = 0; j < t.points; ++j)
                v[static_cast<size_t>(t.parameter)] += theta[t.first + j] * rowWeights[r][t.control][j] * scale[static_cast<size_t>(t.parameter)];
        return v;
    };
    // the curves stay smooth and near zero where the data leaves them free
    const auto ridge = [&](const Layout& layout, const Vec& theta, Vec* g) {
        double sum = 0;
        for (const auto& t : layout.terms)
            for (size_t j = 0; j < t.points; ++j) {
                const double second = controls[t.control].throws == 0 && j > 0 && j + 1 < t.points ? theta[t.first + j - 1] - 2 * theta[t.first + j] + theta[t.first + j + 1] : 0;
                sum += 1e-4 * theta[t.first + j] * theta[t.first + j] + 1e-3 * second * second;
                if (g) {
                    (*g)[t.first + j] += 2e-4 * theta[t.first + j];
                    if (second != 0)
                        (*g)[t.first + j - 1] += 2e-3 * second, (*g)[t.first + j] -= 4e-3 * second, (*g)[t.first + j + 1] += 2e-3 * second;
                }
                // a knob's curve goes one way: a turn between two steps costs the square of their product
                if (second == 0)
                    continue;
                const double a = theta[t.first + j] - theta[t.first + j - 1], b = theta[t.first + j + 1] - theta[t.first + j], turn = std::min(a * b, 0.);
                sum += turn * turn;
                if (g)
                    (*g)[t.first + j - 1] -= 2 * turn * b, (*g)[t.first + j] += 2 * turn * (b - a), (*g)[t.first + j + 1] += 2 * turn * a;
            }
        return sum;
    };

    // the make-up: each piece's open level against the open path's, by least squares on the make-up's curves
    Layout makeup;
    makeup.base.fill(-1);
    Vec makeupTheta;
    curved(makeup, makeupTheta, gb::makeup, 0);
    {
        std::vector<double> offset(rows.size());
        std::vector<size_t> heard;  // pieces the open cut plays above -90 dBFS
        std::vector<float> path;
        for (size_t r = 0; r < rows.size(); ++r) {
            const int scored = static_cast<int>(rows[r].length) - leadIn;
            path.resize(rows[r].length);
            filter(postC, rows[r].u.data(), path.data(), rows[r].length);
            const double openPower = meanSquare(rows[r].open + leadIn, scored);
            offset[r] = 10 * std::log10((openPower + 1e-20) / (meanSquare(path.data() + leadIn, scored) + 1e-20));
            if (openPower > 1e-9)
                heard.push_back(r);
        }
        const auto miss = [&](const Vec& t, Vec* g) {
            double sum = ridge(makeup, t, g);
            for (const size_t r : heard) {
                const double e = valuesAt(makeup, t, r)[gb::makeup] - offset[r], share = 2 * e * scale[gb::makeup] / static_cast<double>(heard.size());
                sum += e * e / static_cast<double>(heard.size());
                if (!g)
                    continue;
                (*g)[static_cast<size_t>(makeup.base[gb::makeup])] += share;
                for (const auto& term : makeup.terms)
                    for (size_t j = 0; j < term.points; ++j)
                        (*g)[term.first + j] += share * rowWeights[r][term.control][j];
            }
            return sum;
        };
        makeupTheta = lbfgs([&](const Vec& t, Vec& g) { g.assign(t.size(), 0); return miss(t, &g); }, makeupTheta, 100, [](int, double, int) {});
        log("dynamics: make-up rms " + std::to_string(std::sqrt(miss(makeupTheta, nullptr))) + " dB over the pieces' open levels");
    }
    report("fitting the cell", .5);

    // the cell's shaper: Full's second and third harmonics against the fundamental, and the fundamental's squash against the
    // softest tone's, at each held depth and tone level
    std::array<double, 4> shaper{};
    bool shaped = false;
    {
        constexpr int window = rate / 10;
        std::vector<std::array<double, 3>> fullColour;
        for (size_t d = 0; d < depths.size(); ++d)
            for (int s = 0; s < 3; ++s) {
                const float* y = probed.data() + d * probe.size() + noiseLength + (s + 1) * toneLength - window;
                const double h1 = harmonicDb(y, window, 1);
                fullColour.push_back({std::max(harmonicDb(y, window, 2) - h1, -90.), std::max(harmonicDb(y, window, 3) - h1, -90.),
                                      h1 - (s ? harmonicDb(y - s * toneLength, window, 1) : h1) - 12 * s});
            }
        std::vector<float> path(static_cast<size_t>(toneLength));
        const auto colour = [&](const std::array<double, 4>& sh, bool on, std::vector<std::array<double, 3>>* out) {
            double sum = 0, softest = 0;
            for (size_t d = 0; d < depths.size(); ++d)
                for (int s = 0; s < 3; ++s) {
                    filter(preC, probe.data() + noiseLength + s * toneLength, path.data(), static_cast<size_t>(toneLength));
                    for (auto& v : path)
                        v = static_cast<float>(gb::cell<double>(v, depths[d], sh[0], sh[1], sh[2], sh[3], on));
                    filter(postC, path.data(), path.data(), static_cast<size_t>(toneLength));
                    const float* y = path.data() + toneLength - window;
                    const double h1 = harmonicDb(y, window, 1);
                    softest = s ? softest : h1;
                    const std::array<double, 3> h{std::max(harmonicDb(y, window, 2) - h1, -90.), std::max(harmonicDb(y, window, 3) - h1, -90.), h1 - softest - 12 * s};
                    const auto& f = fullColour[d * 3 + static_cast<size_t>(s)];
                    // the squash is the level, so it weighs four times a harmonic
                    sum += (std::pow(h[0] - f[0], 2) + std::pow(h[1] - f[1], 2) + 4 * std::pow(h[2] - f[2], 2)) / static_cast<double>(6 * fullColour.size());
                    if (out)
                        out->push_back(h);
                }
            return sum;
        };
        const double plain = colour(shaper, false, nullptr);
        Vec best{0, 0, 0, 0};
        double bestLoss = 1e300;
        for (double drive = -42; drive <= 24; drive += 6)
            for (const double bias : {0., .3})
                for (const double driveDepth : {0., 1.})  // 1: the ceiling falls with the gain, as an OTA's input saturates
                    if (const double f = colour({drive, driveDepth, bias, 0}, true, nullptr); f < bestLoss)
                        bestLoss = f, best = {drive, driveDepth, bias, 0};
        best = lbfgs(forwardDifferences([&](const std::vector<Vec>& points) {
            Vec losses;
            for (const auto& p : points)
                losses.push_back(colour({p[0], p[1], p[2], p[3]}, true, nullptr));
            return losses;
        }, 1e-5), best, 40, [](int, double, int) {});
        const double fitted = colour({best[0], best[1], best[2], best[3]}, true, nullptr);
        shaped = fitted < plain - 1;
        if (shaped)
            shaper = {best[0], best[1], best[2], best[3]};
        std::vector<std::array<double, 3>> lite;
        colour(shaper, shaped, &lite);
        std::ostringstream table;
        table.precision(3);
        for (size_t d = 0; d < depths.size(); ++d) {
            table << "\n  depth " << depths[d] << " dB: response vs open rms ";
            const auto at = bandDb(probed.data() + d * probe.size());
            double rms = 0;
            for (size_t b = 0; b < bands.size(); ++b)
                rms += std::pow(at[b] - fullResponse[b] + depths[d], 2) / static_cast<double>(bands.size());
            table << std::sqrt(rms) << " dB; H2/H3 dB re H1, squash dB, Full | Lite at -30/-18/-6 dBFS:";
            for (size_t s = 0; s < 3; ++s)
                table << " " << fullColour[d * 3 + s][0] << "/" << fullColour[d * 3 + s][1] << "/" << fullColour[d * 3 + s][2] << " | " << lite[d * 3 + s][0] << "/"
                      << lite[d * 3 + s][1] << "/" << lite[d * 3 + s][2];
        }
        log("dynamics: colour rms " + std::to_string(std::sqrt(plain)) + " dB plain, " + std::to_string(std::sqrt(fitted)) + " shaped: " +
            (shaped ? "shaper on" : "shaper off") + table.str());
    }

    // Full's gain per 1 ms frame: the output's level against the open cut's (both without DC); under the floor (-70 dBFS) a frame scores
    // only how far the Lite stays above it, so a closed gate counts its leakage and silence nothing else. Each piece weighs the same, and
    // within it the attack, sustain and release frames each a third.
    constexpr double floorPower = frame * 1e-7, dcPole = 1 - 2 * std::numbers::pi * 10 / rate;
    const size_t firstFrame = leadIn / frame;
    for (auto& row : rows) {
        const size_t frames = row.length / frame;
        row.target.assign(frames, 0), row.floor.assign(frames, INFINITY), row.weight.assign(frames, 0);
        double y1 = 0, yh = 0, o1 = 0, oh = 0, py = 0, po = 0;
        std::vector<int> phase(frames, -1);
        std::array<double, 3> count{};
        for (size_t s = 0; s < row.length; ++s) {
            yh = row.y[s] - y1 + dcPole * yh, y1 = row.y[s], oh = row.open[s] - o1 + dcPole * oh, o1 = row.open[s];
            py += yh * yh, po += oh * oh;
            if ((s + 1) % frame)
                continue;
            const size_t f = s / frame;
            if (f >= firstFrame && po > frame * 1e-10) {
                row.target[f] = static_cast<float>(10 * std::log10(std::max(py, floorPower) / po));
                if (py < floorPower)
                    row.floor[f] = row.target[f];
                const double step = f > firstFrame ? row.target[f] - row.target[f - 1] : 0;
                phase[f] = step < -.1 ? 0 : step > .1 ? 2 : 1;
                ++count[static_cast<size_t>(phase[f])];
            }
            py = po = 0;
        }
        const double present = static_cast<double>(std::ranges::count_if(count, [](double c) { return c > 0; }));
        for (size_t f = 0; f < frames; ++f)
            if (phase[f] >= 0)
                row.weight[f] = static_cast<float>(1 / (present * count[static_cast<size_t>(phase[f])]));
        {  // a feedback detector's input teacher-forced: the open path at Full's gain (its squash included), frame centre to frame centre
            row.source.resize(row.length);
            for (size_t s = 0; s < row.length; ++s) {
                const double at = std::clamp((static_cast<double>(s) + .5) / frame - .5, 0., static_cast<double>(frames - 1));
                const size_t f = std::min(static_cast<size_t>(at), frames - 2);
                row.source[s] = static_cast<float>(row.u[s] * std::pow(10., std::min<double>(std::lerp(row.target[f], row.target[f + 1], at - static_cast<double>(f)), 20.) / 20));
            }
        }
    }

    // a piece's squared dB miss over its scored frames: T double to evaluate, Dual for the detector's derivatives too; closed plays
    // a feedback detector on the Lite's own cell, as the player runs
    const auto replay = [&]<class T>(const Row& row, const std::array<T, gb::count>& v, const Layout& layout, bool closed, std::vector<float>* trace = nullptr) {
        using std::exp, std::log;
        gb::Detector<T> det;
        det.sidechain = lite::rbj<T>(lite::Shape::lowCut, exp(v[gb::sidechainHz]), T(0.), T(.707), rate);
        det.threshold = v[gb::threshold], det.slope = v[gb::slope], det.expansion = v[gb::expansion], det.range = v[gb::range], det.rest = v[gb::rest];
        det.knee = value(v[gb::knee]) < .01 ? T(.01) : v[gb::knee];
        det.attack = gb::mix(v[gb::attack], rate), det.release = gb::mix(v[gb::release], rate), det.average = gb::mix(v[gb::average], rate);
        det.slowShare = v[gb::slowShare], det.slowAttack = gb::mix(v[gb::slowAttack], rate), det.slowRelease = gb::mix(v[gb::slowRelease], rate);
        det.lagAttack = gb::mix(v[gb::lagAttack], rate), det.lagRelease = gb::mix(v[gb::lagRelease], rate);
        det.square = layout.square;
        T loss{}, sum{}, last{};
        double o1 = 0, oh = 0, po = 0;
        for (size_t s = 0; s < row.length; ++s) {
            const T depth = det.depth(!layout.feedback ? T(row.u[s]) : closed ? last : T(row.source[s]));
            last = gb::cell<T>(T(row.u[s]), depth, T(shaper[0]), T(shaper[1]), T(shaper[2]), T(shaper[3]), shaped);
            oh = row.open[s] - o1 + dcPole * oh, o1 = row.open[s];
            // the cell's gain on this sample, its shaper's squash included, applied to the open path
            const T cellGain = shaped && std::abs(row.u[s]) > 1e-9f ? last * (1. / row.u[s]) : exp(depth * (-ln10 / 20));
            sum += cellGain * cellGain * (oh * oh), po += oh * oh;
            if ((s + 1) % frame)
                continue;
            const size_t f = s / frame;
            if ((row.weight[f] > 0 || trace) && po > 0) {
                T gain = (10 / ln10) * log(sum * (1 / po));
                if (std::isfinite(row.floor[f]) && value(gain) - row.floor[f] < 30)
                    gain = T(row.floor[f]) + log(1. + exp(gain - T(row.floor[f])));
                loss += row.weight[f] * ((gain - T(row.target[f])) * (gain - T(row.target[f])));
                if (trace)
                    (*trace)[f] = static_cast<float>(value(gain));
            }
            sum = T{}, po = 0;
        }
        return loss;
    };
    // staged as Eichas and Thompson fit a compressor: the static curve on the level steps, the ballistics on the bursts, then the
    // programme rows (the long rows and every switch piece); held out every fourth long row and a burst per setting
    const Setting plan = setting(Kind::dynamics);
    std::vector<size_t> steps, measuring, all, held;
    for (size_t r = n; r < rows.size(); ++r) {
        (rows[r].heldOut ? held : all).push_back(r);
        if (r >= measuredFirst && !rows[r].heldOut)
            measuring.push_back(r);
        if (r >= measuredFirst && (r - measuredFirst) % 4 == 0)
            steps.push_back(r);
    }
    const auto error = [&](const Layout& layout, const Vec& theta, const std::vector<size_t>& use, bool closed) {
        std::vector<double> losses(use.size());
        parallel(threads, use.size(), &cancel, [&](size_t, size_t u) {
            losses[u] = replay(rows[use[u]], valuesAt(layout, theta, use[u]), layout, closed);
            return true;
        });
        double sum = 0;
        for (const double l : losses)
            sum += l / static_cast<double>(use.size());
        return std::isfinite(sum) ? std::sqrt(sum) : 1e30;
    };
    const auto train = [&](const Layout& layout, Vec theta, const std::vector<size_t>& fast, int iterations, bool closed) {
        return lbfgs([&](const Vec& t, Vec& g) {
            std::vector<Dual> losses(fast.size());
            parallel(threads, fast.size(), &cancel, [&](size_t, size_t u) {
                const auto plain = valuesAt(layout, t, fast[u]);
                std::array<Dual, gb::count> v;
                for (size_t p = 0; p < v.size(); ++p) {
                    v[p] = plain[p];
                    if (p < dims)
                        v[p].d[p] = 1;
                }
                losses[u] = replay(rows[fast[u]], v, layout, closed);
                return true;
            });
            g.assign(t.size(), 0);
            double sum = ridge(layout, t, &g);
            for (size_t u = 0; u < fast.size(); ++u) {
                const double share = 1. / static_cast<double>(fast.size());
                sum += losses[u].v * share;
                for (int p = 0; p < dims; ++p)
                    if (const int at = layout.base[static_cast<size_t>(p)]; at >= 0)
                        g[static_cast<size_t>(at)] += losses[u].d[static_cast<size_t>(p)] * scale[static_cast<size_t>(p)] * share;
                for (const auto& term : layout.terms)
                    for (size_t j = 0; j < term.points; ++j)
                        g[term.first + j] += losses[u].d[static_cast<size_t>(term.parameter)] * rowWeights[fast[u]][term.control][j] * scale[static_cast<size_t>(term.parameter)] * share;
            }
            for (auto& x : g)
                x = std::isfinite(x) ? x : 0;
            return std::isfinite(sum) ? sum : 1e30;
        }, std::move(theta), iterations, [&](int, double, int) {});
    };

    // the smallest form first: peak detector, attack and release, threshold, slope and knee, the sidechain's high-pass, the depth at
    // rest; the start from a grid of thresholds and slopes on the steps
    report("fitting the detector", .6);
    Layout layout;
    layout.base.fill(-1);
    layout.feedback = feedback;
    Vec theta;
    for (const auto [p, start] : {std::pair{gb::threshold, -30.}, {gb::slope, .8}, {gb::knee, 6.}, {gb::attack, std::log(.005)}, {gb::release, std::log(.2)},
                                  {gb::sidechainHz, std::log(20.)}, {gb::rest, 0.}})
        curved(layout, theta, p, start);
    const auto set = [&](Vec& t, const Layout& l, gb::Param p, double v) { t[static_cast<size_t>(l.base[p])] = v / scale[p]; };
    const auto bestOf = [&](const Layout& l, const Vec& t, const std::vector<double>& thresholds, const std::vector<double>& slopes) {
        Vec best = t;
        double bestError = 1e300;
        for (const double threshold : thresholds)
            for (const double slope : slopes) {
                Vec u = t;
                set(u, l, gb::threshold, threshold), set(u, l, gb::slope, slope);
                if (const double e = error(l, u, steps, l.feedback); e < bestError)
                    bestError = e, best = u;
            }
        return best;
    };
    // a feedback detector reaches a high ratio only past a slope of 1
    theta = bestOf(layout, theta, {-66, -60, -54, -48, -42, -36, -30, -24, -18, -12, -6, 0}, {.5, .8, 1., 3., 10.});
    theta = train(layout, theta, steps, plan.iterations, layout.feedback);
    log("dynamics: static curve " + std::to_string(error(layout, theta, steps, layout.feedback)) + " dB rms of gain on the steps");
    theta = train(layout, theta, measuring, plan.iterations, layout.feedback);
    double heldError = error(layout, theta, held, layout.feedback);
    log("dynamics: base form held-out " + std::to_string(heldError) + " dB rms of gain");
    // then each stage, kept when it lowers the held-out error (closed loop where the detector is feedback)
    struct Stage {
        const char* name;
        std::vector<std::pair<gb::Param, double>> starts;
        bool curves, square, flip;
    };
    const std::vector<Stage> stages{{"square law", {}, false, true, false},
                                    {"averager", {{gb::average, std::log(.01)}}, false, false, false},
                                    {"two-stage release", {{gb::slowShare, .3}, {gb::slowAttack, std::log(.5)}, {gb::slowRelease, std::log(2.)}}, false, false, false},
                                    {"second pole", {{gb::lagAttack, std::log(.01)}, {gb::lagRelease, std::log(.1)}}, false, false, false},
                                    {"the other topology", {}, false, false, true},
                                    {"expander", {{gb::expansion, 2.}, {gb::range, 60.}}, true, false, false}};
    std::string grown;
    for (const auto& stage : stages) {
        if (cancel)
            break;
        Layout next = layout;
        Vec t = theta;
        next.square = layout.square || stage.square;
        next.feedback = layout.feedback != stage.flip;
        for (const auto& [p, start] : stage.starts) {
            if (stage.curves)
                curved(next, t, p, start);
            else
                next.base[p] = static_cast<int>(t.size()), t.push_back(start / scale[p]);
        }
        if (stage.name == std::string("expander"))  // a gate's threshold sits far under a compressor's
            t = bestOf(next, t, {-90, -80, -70, -60, -50, -40, -30, -20}, {0., .5});
        t = train(next, t, measuring, plan.iterations / 2, next.feedback);
        const double e = error(next, t, held, next.feedback);
        log("dynamics: + " + std::string(stage.name) + " held-out " + std::to_string(e) + " dB" + (e < .98 * heldError ? " (kept)" : ""));
        if (e < .98 * heldError)
            layout = next, theta = t, heldError = e, grown += std::string(grown.empty() ? "" : ", ") + stage.name;
    }
    // the programme rows, then for a feedback detector the closed loop as the Lite runs, each kept only when held-out error drops
    for (const bool closed : {false, true}) {
        if (cancel || (closed && !layout.feedback))
            break;
        const Vec t = train(layout, theta, all, plan.iterations / 2, closed);
        const double e = error(layout, t, held, layout.feedback);
        log(std::string("dynamics: ") + (closed ? "closed-loop" : "programme") + " refinement held-out " + std::to_string(e) + " dB" + (e < heldError ? " (kept)" : ""));
        if (e < heldError)
            theta = t, heldError = e;
    }
    if (cancel)
        return result.outcome = Result::Outcome::cancelled, result;

    // the Lite: each parameter's base and its curves less their value at the control's default
    std::ostringstream s;
    s.precision(10);
    s << R"({"format": "livewdf-dynamics-light", "version": 2, "device": ")" << document.name << R"(", "sample_rate": 48000, "whole": {"feedback": )"
      << (layout.feedback ? "true" : "false") << R"(, "square": )" << (layout.square ? "true" : "false") << R"(, "shaped": )" << (shaped ? "true" : "false")
      << R"(, "controls": [)";
    for (size_t q = 0; q < controls.size(); ++q)
        s << (q ? ", " : "") << R"({"name": ")" << controls[q].name << R"(", "throws": )" << controls[q].throws << R"(, "default": )" << controls[q].defaultPosition
          << R"(, "taper": ")" << controls[q].taper << R"(", "taper_mid": )" << controls[q].taperMid << R"(, "level": )" << (controls[q].level ? "true" : "false") << "}";
    for (const auto [name, shape] : {std::pair{"pre", &pre}, {"post", &post}}) {
        s << R"(], ")" << name << R"(": [)";
        for (size_t i = 0; i < 5; ++i)
            s << (i ? ", " : "") << (*shape)[i];
    }
    s << R"(], "parameters": {)";
    bool firstParameter = true;
    for (int p = 0; p < gb::count; ++p) {
        const auto& fitted = p == gb::makeup ? makeup : layout;
        const auto& t = p == gb::makeup ? makeupTheta : theta;
        const bool shaperParameter = p >= gb::drive;
        if (fitted.base[static_cast<size_t>(p)] < 0 && !(shaperParameter && shaped))
            continue;
        const double base = shaperParameter ? shaper[static_cast<size_t>(p - gb::drive)] : t[static_cast<size_t>(fitted.base[static_cast<size_t>(p)])] * scale[static_cast<size_t>(p)];
        s << (firstParameter ? "" : ", ") << '"' << gb::names[p] << R"(": {"base": )" << base << R"(, "curves": {)";
        firstParameter = false;
        bool firstCurve = true;
        for (const auto& term : fitted.terms) {
            if (term.parameter != p)
                continue;
            std::vector<double> values;
            for (size_t j = 0; j < term.points; ++j)
                values.push_back(t[term.first + j] * scale[static_cast<size_t>(p)]);
            const auto& c = controls[term.control];
            const double atDefault = DynamicsLight::curveAt(values, c.throws, DynamicsLight::axis(c, c.defaultPosition));
            if (std::ranges::all_of(values, [&](double v) { return std::abs(v - atDefault) < 1e-6; }))
                continue;
            s << (firstCurve ? "" : ", ") << '"' << controls[term.control].name << R"(": [)";
            firstCurve = false;
            for (size_t j = 0; j < values.size(); ++j)
                s << (j ? ", " : "") << values[j] - atDefault;
            s << "]";
        }
        s << "}}";
    }
    s << "}}}";
    result.profileJson = s.str();

    // the Lite as it plays, against Full's output on the held-out pieces in 10 ms frames over the floor: the scorers' measure
    DynamicsLight lite;
    if (!lite.load(result.profileJson))
        return fail("the fitted Lite does not load");
    lite.prepare(rate);
    double miss = 0;
    size_t counted = 0;
    std::vector<float> played;
    for (const size_t r : held) {
        for (size_t q = 0; q < controls.size(); ++q)
            lite.setKnob(controls[q].throws ? lite.switchKnobIndex(controls[q].name, controls[q].throws) : lite.knobIndex(controls[q].name),
                         static_cast<float>(rows[r].position[q]));
        lite.reset();
        played.assign(rows[r].x, rows[r].x + rows[r].length);
        lite.processWhole(played.data(), static_cast<int>(rows[r].length));
        for (size_t at = leadIn; at + 480 <= rows[r].length; at += 480)
            if (const double full = meanSquare(rows[r].y + at, 480); full > 1e-7) {
                miss += std::pow(10 * std::log10((meanSquare(played.data() + at, 480) + 1e-20) / full), 2);
                ++counted;
            }
    }
    log("dynamics: grown " + (grown.empty() ? std::string("nothing") : grown) + "; held-out " + std::to_string(heldError) + " dB rms of gain, played " +
        std::to_string(std::sqrt(miss / static_cast<double>(std::max<size_t>(counted, 1)))) + " dB rms of output level in 10 ms frames");
    // per setting: the Lite's gain against Full's on the steps and each burst, and each burst's attack and release in ms (frames until
    // the gain has moved 63 % of the way to where the burst ends it, and after the burst back to where the row ends), Full/Lite
    const auto times = [&](const std::vector<float>& g) {
        const auto mean = [&](size_t end) { return std::accumulate(g.begin() + static_cast<std::ptrdiff_t>(end) - 100, g.begin() + static_cast<std::ptrdiff_t>(end), 0.) / 100; };
        const size_t on = burstOn / frame, off = burstOff / frame;
        const double before = mean(on), during = mean(off), after = mean(g.size());
        const auto reach = [&](size_t from, double a, double b) {
            for (size_t f = from; std::abs(b - a) > 1 && f < g.size(); ++f)
                if (std::abs(g[f] - a) >= .63 * std::abs(b - a))
                    return std::to_string(std::lround(static_cast<double>(f + 1 - from) * frame * 1000 / rate));
            return std::string("-");
        };
        return std::pair{reach(on, before, during), reach(off, during, after)};
    };
    for (size_t m = 0; m < measured.size(); ++m) {
        std::string line = "dynamics: setting " + measured[m].name;
        for (size_t signal = 0; signal < 4; ++signal) {
            const size_t r = measuredFirst + 4 * m + signal;
            std::vector<float> trace(rows[r].target.size());
            const double miss = std::sqrt(replay(rows[r], valuesAt(layout, theta, r), layout, layout.feedback, &trace));
            line += (signal ? " | burst " + std::to_string(-30 + 12 * static_cast<int>(signal - 1)) : " | steps") + (rows[r].heldOut ? "* " : " ") + std::to_string(miss).substr(0, 4) + " dB";
            if (signal) {
                const auto full = times(rows[r].target), lite = times(trace);
                line += " attack " + full.first + "/" + lite.first + " release " + full.second + "/" + lite.second;
            }
        }
        log(line);
    }
    result.outcome = Result::Outcome::ok;
    report("done", 1);
    return result;
}

}  // namespace livewdf::litefit

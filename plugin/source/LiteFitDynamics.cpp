// Prepare Lite for a dynamics device, part by part (DynamicsLight.h, greybox): each part of the circuit is fitted on Full's own nets
// that bound it, never through the audio output. Measured on the cut (the product's dynamics section, SectionDetect.cpp, with its
// nonlinear parts gone and a rail on the control net): the gain element's attenuation and the sense's level over its control, the
// path in front of it (input to sense), the path behind it with the output stage's clip, and what each knob does to either level.
// Then Full itself, at the defaults, each knob the control follows alone at both ends and each switch throw: the sense's and the
// control's volts on level steps, a burst and pool pieces. From one to the other runs the detector, fitted by least squares, first on
// the control and then on the gain it gives. A photocell's conductance is the circuit's own closed form, and the gain element's pin
// may trail the control net by a second capacitor, read off its own tap.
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
constexpr int rate = 48000, stride = 7;  // stride: a residual every seventh sample, off a 1 kHz tone's period

using Doc = wdf::LiveWDFDocument;
using Pin = std::pair<std::string, int>;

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

// the harmonics of a 1 kHz tone, by the DFT over whole cycles
template <class T> double harmonicDb(const T* y, int n, int harmonic) {
    std::complex<double> sum;
    for (int i = 0; i < n; ++i)
        sum += static_cast<double>(y[i]) * std::polar(1., -2 * std::numbers::pi * 1000. * harmonic * i / rate);
    return 20 * std::log10(std::abs(sum) * 2 / n + 1e-12);
}

// Full at one setting: the sense's and the control net's volts, the gain element's table there, and the gain it had (every stride)
struct Row {
    std::string name;
    std::vector<double> position;
    std::vector<float> sense, control;
    double rest = 0;
    size_t cell = 0;
    std::vector<float> seen, gain;
};

// the law through a knob's measured offsets: its end resistance and load on log grids, the scale by least squares
gb::KnobLaw knobLaw(const std::vector<std::pair<double, double>>& fractionOffset, double atDefault, double* miss = nullptr) {
    gb::KnobLaw best;
    double least = INFINITY;
    for (double load = 0; load < (fractionOffset.size() > 2 ? 20. : .01); load = load * 1.3 + .02)
        for (double end = 1e-5; end < 30; end *= 1.1)
            for (const double at : {end, -1 - end}) {
                double xy = 0, xx = 1e-12, sum = 0;
                const auto weight = [](double offset) { return offset < -40 ? .01 : 1.; };  // how silent the bottom is matters little
                for (const auto& [f, offset] : fractionOffset) {
                    const double x = gb::KnobLaw{1, at, load}.at(f, atDefault);
                    xy += weight(offset) * x * offset, xx += weight(offset) * x * x;
                }
                for (const auto& [f, offset] : fractionOffset)
                    sum += weight(offset) * std::pow(gb::KnobLaw{xy / xx, at, load}.at(f, atDefault) - offset, 2);
                if (sum < least)
                    least = sum, best = {xy / xx, at, load};
            }
    if (miss)
        *miss = std::sqrt(least / static_cast<double>(std::max<size_t>(fractionOffset.size(), 1)));
    return best;
}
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

    // where the control net reaches the gain element: its own pin, through kept passive parts; and the photocells the net lights
    const auto gainPin = [](const auto& p, const std::string& pin) {
        return (p.type == "photores" && pin.starts_with("sense")) || ((p.type == "jfet" || p.type == "mosfet") && pin == "gate") ||
               (p.type == "vca" && pin == "control") || (p.type == "that2180" && pin.starts_with("ec")) || (p.type == "ca3080" && pin == "bias") ||
               ((p.type == "triode" || p.type == "pentode") && pin == "grid");
    };
    Pin elementPin;
    std::vector<std::string> reached{controlNet};
    for (size_t at = 0; at < reached.size() && elementPin.first.empty(); ++at)
        for (const auto& p : parts) {
            if (removed(p) || std::ranges::none_of(p.pins, [&](const auto& pin) { return pin.second == reached[at]; }))
                continue;
            const auto& names = editor::partPins(p);
            for (size_t i = 0; i < names.size(); ++i)
                if (p.pins.contains(names[i]) && p.pins.at(names[i]) == reached[at] && gainPin(p, names[i]) && elementPin.first.empty())
                    elementPin = {p.id, static_cast<int>(i)};
            if (p.type == "res" || p.type == "pot" || p.type == "varres")
                for (const auto& [_, net] : p.pins)
                    if (!supply.contains(net) && std::ranges::find(reached, net) == reached.end())
                        reached.push_back(net);
        }
    const bool trails = !elementPin.first.empty() && netOf(elementPin.first, editor::partPins(*std::ranges::find(parts, elementPin.first, &wdf::SchematicComponent::id))[static_cast<size_t>(elementPin.second)]) != controlNet;
    std::vector<gb::Photocell> photocells;
    for (const auto& p : parts)
        if (p.type == "photores" && !removed(p) && std::ranges::any_of(p.pins, [&](const auto& pin) { return gainPin(p, pin.first) && pin.second == controlNet; })) {
            const auto value = [&](const char* key, double fallback) { return p.values.contains(key) ? p.values.at(key) : fallback; };
            auto& cell = photocells.emplace_back();
            cell.part.brightOhms = value("brightOhms", cell.part.brightOhms), cell.part.referenceVolts = value("referenceVolts", cell.part.referenceVolts);
            cell.part.gamma = value("gamma", cell.part.gamma), cell.part.attackSeconds = value("attackSeconds", cell.part.attackSeconds);
            cell.part.releaseSeconds = value("releaseSeconds", cell.part.releaseSeconds), cell.dark = 1 / value("darkOhms", 1e7);
            cell.prepare(rate);
        }
    // the gain element's axis at settled control volts
    const auto axis = [&](double volts) {
        double sum = photocells.empty() ? volts : 0;
        for (const auto& cell : photocells)
            sum += cell.part.targetConductance(volts, 1 / cell.dark);
        return sum;
    };

    // the controls: every knob, then every switch; each with the parts it moves
    std::vector<DynamicsLight::Control> controls;
    std::vector<std::vector<std::string>> members;
    std::vector<std::string> ids;
    std::vector<double> drawn;
    for (const auto& group : wdf::potControlGroups(doc)) {
        const auto& first = *std::ranges::find(parts, group.members.front().id, &wdf::SchematicComponent::id);
        const double position = first.values.contains("pos") ? first.values.at("pos") : .5;
        controls.push_back({group.name, 0, position, static_cast<float>(position), first.properties.contains("taper") ? first.properties.at("taper") : "Linear",
                            first.values.contains("taperMid") ? first.values.at("taperMid") : 0.});
        members.emplace_back();
        for (const auto& m : group.members)
            members.back().push_back(m.id), ids.push_back(m.id);
    }
    const size_t knobs = controls.size();
    for (const auto& group : wdf::switchControlGroups(doc)) {
        const auto& first = *std::ranges::find(parts, group.members.front().id, &wdf::SchematicComponent::id);
        const int throws = wdf::switchResThrowCount(first);
        const double position = static_cast<double>(wdf::switchResPosition(first)) / (throws - 1);
        controls.push_back({group.name, throws, position, static_cast<float>(position), "Linear", 0.});
        members.emplace_back();
        for (const auto& m : group.members)
            members.back().push_back(m.id);
    }
    for (const auto& c : controls)
        drawn.push_back(c.defaultPosition);
    const auto turned = [&](size_t q, double to) {
        auto position = drawn;
        position[q] = to;
        return position;
    };
    const auto values = [&](const std::vector<double>& position) {  // one per knob member, as the render jobs take them
        std::vector<double> row;
        for (size_t q = 0; q < knobs; ++q)
            row.insert(row.end(), members[q].size(), position[q]);
        return row;
    };
    const auto thrown = [&](const std::vector<double>& position) {
        Doc d = doc;
        for (size_t q = knobs; q < controls.size(); ++q)
            for (auto& p : d.components)
                if (std::ranges::find(members[q], p.id) != members[q].end())
                    p.properties["select"] = std::to_string(std::lround(position[q] * (controls[q].throws - 1)));
        return d;
    };
    // renders `x` at each position, the document `of` makes of the circuit thrown there; one output per position, empty on failure
    const auto rendered = [&](const std::vector<std::vector<double>>& at, const std::vector<float>& x, const std::function<Doc(const Doc&)>& of) {
        std::vector<std::vector<float>> out(at.size(), std::vector<float>(x.size()));
        std::vector<std::vector<double>> throwsSeen;
        std::vector<size_t> which;
        for (const auto& position : at) {
            const std::vector<double> t(position.begin() + static_cast<std::ptrdiff_t>(knobs), position.end());
            which.push_back(static_cast<size_t>(std::ranges::find(throwsSeen, t) - throwsSeen.begin()));
            if (which.back() == throwsSeen.size())
                throwsSeen.push_back(t);
        }
        std::vector<Doc> docs(throwsSeen.size());
        for (size_t i = 0; i < at.size(); ++i)
            if (docs[which[i]].components.empty())
                docs[which[i]] = of(thrown(at[i]));
        std::vector<RenderJob> jobs;
        for (size_t i = 0; i < at.size(); ++i)
            jobs.push_back({&docs[which[i]], values(at[i]), x.data(), out[i].data(), nullptr, static_cast<int>(x.size())});
        if (!renderJobs(jobs, ids, static_cast<int>(x.size()), threads, callTimers, cancel) ||
            !std::ranges::all_of(out, [](const auto& y) { return std::ranges::all_of(y, [](float v) { return std::isfinite(v); }); }))
            out.clear();
        return out;
    };
    const auto atControl = [&](const Doc& d) { return probeAt(d, controlPin); };
    const auto atSense = [&](const Doc& d) { return probeAt(d, sense); };
    report("measuring the control", 0);

    // how hot Full has to be played for 20 dB of reduction at the defaults, then the knobs whose turn the control follows there
    double drive = 1;
    {
        auto x = tones({{.003, 1000.}}, rate / 4);
        for (const double top : {1., 4., 16.})
            for (const float v : tones({{top, 1000.}}, rate / 4))
                x.push_back(v);
        const auto y = rendered({drawn}, x, [](const Doc& d) { return d; });
        if (y.empty())
            return fail("Full did not render");
        const auto gain = [&](int part, double amplitude) { return 10 * std::log10(meanSquare(y[0].data() + part * rate / 4 + rate / 8, rate / 8) + 1e-20) - 20 * std::log10(amplitude); };
        for (int part = 1; part < 4 && gain(part, drive) > gain(0, .003) - 20; ++part)
            drive = std::pow(4., part);
        drive = std::min(drive, 16.);
    }
    std::vector<std::vector<double>> positions{drawn};
    std::vector<size_t> moved;  // the knob of each pair of rows after the first
    {
        const auto x = tones({{drive * .7, 1000.}}, rate / 4);
        std::vector<std::vector<double>> at{drawn};
        for (size_t q = 0; q < knobs; ++q)
            for (const double to : {0., .5, 1.})
                at.push_back(turned(q, to));
        auto tail = x;
        tail.resize(x.size() * 2);
        const auto y = rendered(at, tail, atControl);
        if (y.empty())
            return fail("the control did not render");
        const auto apart = [&](size_t a, double b0, const std::vector<float>* b) {
            double worst = 0;
            for (size_t i = 0; i < tail.size(); ++i)
                worst = std::max(worst, std::abs(static_cast<double>(y[a][i]) - (b ? static_cast<double>((*b)[i]) : b0)));
            return worst;
        };
        const double swing = apart(0, y[0][0], nullptr);
        // a knob that turns the sense or the output with the control held is a level, not the detector's
        const auto quiet = tones({{.003, 1000.}}, rate / 5);
        const auto held = [&](const Doc& d) { return cutAt(d, y[0][0]); };
        const auto out = rendered(at, quiet, held), sensed = rendered(at, quiet, [&](const Doc& d) { return probeAt(held(d), sense); });
        if (out.empty() || sensed.empty())
            return fail("the open cut did not render");
        const auto turns = [&](const auto& heard, size_t i) {
            return std::abs(harmonicDb(heard[i].data() + rate / 10, rate / 10, 1) - harmonicDb(heard[0].data() + rate / 10, rate / 10, 1)) > 1;
        };
        const auto level = [&](size_t i) { return turns(out, i) || turns(sensed, i); };
        for (size_t q = 0; q < knobs; ++q)
            if (!level(1 + 3 * q) && !level(3 + 3 * q) && std::max({apart(1 + 3 * q, 0, &y[0]), apart(2 + 3 * q, 0, &y[0]), apart(3 + 3 * q, 0, &y[0])}) > .05 * swing) {
                positions.push_back(at[apart(1 + 3 * q, y[1 + 3 * q][0], nullptr) > .02 * swing ? 1 + 3 * q : 2 + 3 * q]);  // a silenced control says nothing
                positions.push_back(at[3 + 3 * q]);
                moved.push_back(q);
            }
    }
    const size_t knobRows = positions.size();
    for (size_t q = knobs; q < controls.size(); ++q)
        for (int t = 0; t < controls[q].throws; ++t)
            if (const double to = static_cast<double>(t) / (controls[q].throws - 1); std::abs(to - drawn[q]) > 1e-6)
                positions.push_back(turned(q, to));

    // Full's sense and control on the steps, a burst and pool pieces
    report("measuring the detector", .1);
    std::vector<float> signal(pool.input.begin(), pool.input.begin() + std::min<std::ptrdiff_t>(6 * pool.length, std::ssize(pool.input)));
    for (const auto& x : {levelSteps(), toneBurst(-6)})
        signal.insert(signal.end(), x.begin(), x.end());
    for (auto& v : signal)
        v *= static_cast<float>(drive);
    std::vector<Row> rows;
    gb::Values base{};
    double direction = 1, low = INFINITY, high = -INFINITY, swing = 0;
    {
        auto senses = rendered(positions, signal, atSense), volts = rendered(positions, signal, atControl);
        if (senses.empty() || volts.empty())
            return fail("the sense or the control did not render");
        for (size_t r = 0; r < positions.size(); ++r) {
            Row row{r == 0 ? "default" : "", positions[r], std::move(senses[r]), std::move(volts[r]), 0, 0, {}, {}};
            for (size_t q = 0; q < controls.size(); ++q)
                if (positions[r][q] != drawn[q])
                    row.name = controls[q].name + "=" + std::to_string(positions[r][q]).substr(0, 4);
            row.rest = row.control[0];
            // the sense's own bias sits behind its coupling capacitor
            for (size_t i = row.sense.size(); i-- > 0;)
                row.sense[i] -= row.sense[0];
            for (const float v : row.control) {
                low = std::min<double>(low, v), high = std::max<double>(high, v);
                if (r == 0 && std::abs(v - row.rest) > swing)
                    swing = std::abs(v - row.rest), direction = v > row.rest ? 1 : -1;
            }
            rows.push_back(std::move(row));
        }
        if (trails) {  // the gain element's pin: a share of a slow copy of the control, by linear regression over the copy's time
            const auto pin = rendered({drawn}, signal, [&](const Doc& d) { return probeAt(d, elementPin); });
            if (pin.empty())
                return fail("the gain element's pin did not render");
            double least = INFINITY;
            for (double seconds = .001; seconds < 10; seconds *= 1.05) {
                const double mix = -std::expm1(-1 / (rate * seconds));
                double slow = rows[0].control[0], xy = 0, xx = 1e-20, yy = 0, sx = 0, sy = 0;
                const auto count = static_cast<double>(signal.size());
                for (size_t i = 0; i < signal.size(); ++i) {
                    slow += mix * (rows[0].control[i] - slow);
                    const double x = slow - rows[0].control[i], y = pin[0][i] - rows[0].control[i];
                    xy += x * y, xx += x * x, yy += y * y, sx += x, sy += y;
                }
                const double share = (xy - sx * sy / count) / (xx - sx * sx / count), left = yy - sy * sy / count - share * (xy - sx * sy / count);
                if (left < least)
                    least = left, base[gb::memory] = std::log(seconds), base[gb::share] = share;
            }
            log("dynamics: the gain element's pin reads " + std::to_string(base[gb::share]) + " of a copy " + std::to_string(std::exp(base[gb::memory])) + " s slow, " +
                std::to_string(1e3 * std::sqrt(least / static_cast<double>(signal.size()))) + " mV rms off");
        }
    }
    base[gb::rest] = rows[0].rest;
    if (!photocells.empty())
        low = 0, high = std::ranges::max(photocells, {}, [](const auto& c) { return c.part.referenceVolts; }).part.referenceVolts;
    const double span = high - low;

    // the gain element: attenuation at the output and the sense's level over the output's, against both at rest; a throw keeps the
    // drawn table unless the loudest point of its own differs
    report("measuring the gain element", .4);
    const size_t points = photocells.empty() ? 129 : 17;
    std::vector<gb::Cell> cells;
    std::vector<double> open, openSense;  // per table: the soft tone's level at rest, dB
    std::string cellSwitch;
    const auto table = [&](const Doc& d, const std::vector<double>& at, double rest) {  // {output, sense} dB at each axis point, then at rest
        std::vector<Doc> held;
        std::vector<double> volts;
        for (const double a : at) {
            double from = low, to = high;  // the volts that settle at this axis value
            for (int i = 0; i < 60 && !photocells.empty(); ++i)
                (axis((from + to) / 2) < a ? from : to) = (from + to) / 2;
            volts.push_back(photocells.empty() ? a : (from + to) / 2);
        }
        volts.push_back(rest);
        for (const double v : volts)
            held.push_back(cutAt(d, v)), held.push_back(probeAt(held.back(), sense));
        const auto x = tones({{.003, 1000.}}, rate / 5);
        std::vector<float> y(held.size() * x.size());
        std::vector<RenderJob> jobs;
        for (size_t i = 0; i < held.size(); ++i)
            jobs.push_back({&held[i], {}, x.data(), y.data() + i * x.size()});
        std::vector<std::array<double, 2>> db(volts.size());
        if (!renderJobs(jobs, {}, static_cast<int>(x.size()), threads, callTimers, cancel))
            return decltype(db){};
        for (size_t i = 0; i < held.size(); ++i)
            db[i / 2][i % 2] = harmonicDb(y.data() + i * x.size() + rate / 10, rate / 10, 1);
        return db;
    };
    const double first = axis(low), step = (axis(high) - first) / static_cast<double>(points - 1);
    std::vector<double> all(points);
    for (size_t i = 0; i < points; ++i)
        all[i] = first + step * static_cast<double>(i);
    for (size_t r = 0; r < rows.size(); r = r ? r + 1 : knobRows) {
        const Doc d = thrown(rows[r].position);
        if (r) {
            const auto few = table(d, {all[points - 1]}, rows[0].rest);
            if (few.empty())
                return fail("the gain element did not render");
            if (std::abs(few[0][0] - few[1][0] + 20 * std::log10(cells[0].attenuation.back())) < .05 &&
                std::abs(few[0][1] - few[0][0] - few[1][1] + few[1][0] - 20 * std::log10(cells[0].sense.back())) < .05)
                continue;
        }
        // every point of a photocell's, of the others every fourth and the rest only where the gain is steep
        const size_t every = photocells.empty() ? 4 : 1;
        std::vector<std::optional<std::array<double, 2>>> known(points);  // attenuation and the sense's share
        const auto measure = [&](const std::vector<size_t>& which) {
            std::vector<double> where;
            for (const size_t i : which)
                where.push_back(all[i]);
            const auto db = table(d, where, rows[0].rest);
            for (size_t i = 0; i < which.size() && !db.empty(); ++i)
                known[which[i]] = {std::pow(10., (db.back()[0] - db[i][0]) / 20), std::pow(10., (db[i][1] - db[i][0] - db.back()[1] + db.back()[0]) / 20)};
            return !db.empty();
        };
        std::vector<size_t> coarse, fine;
        for (size_t i = 0; i < points; i += every)
            coarse.push_back(i);
        if (!measure(coarse))
            return fail("the gain element did not render");
        for (const size_t i : coarse)
            if (every > 1 && i + every < points && std::abs(20 * std::log10((*known[i + every])[0] / (*known[i])[0])) > 1)
                for (size_t j = 1; j < every; ++j)
                    fine.push_back(i + j);
        if (!fine.empty() && !measure(fine))
            return fail("the gain element did not render");
        gb::Cell cell{first, step, {}, {}};
        for (size_t i = 0; i < points; ++i) {
            const size_t from = i / every * every, to = std::min(from + every, points - 1);
            const double t = to > from ? static_cast<double>(i - from) / static_cast<double>(to - from) : 0;
            const auto at = known[i] ? *known[i] : std::array{std::lerp((*known[from])[0], (*known[to])[0], t), std::lerp((*known[from])[1], (*known[to])[1], t)};
            cell.attenuation.push_back(at[0]), cell.sense.push_back(at[1]);
        }
        cells.push_back(std::move(cell));
        rows[r].cell = cells.size() - 1;
        if (r)
            for (size_t q = knobs; q < controls.size(); ++q)
                if (rows[r].position[q] != drawn[q])
                    cellSwitch = controls[q].name;
    }
    log("dynamics: removed " + std::to_string(gone.size()) + " parts; sense " + sense.first + "." + std::to_string(sense.second) + ", control " + controlPin.first + "." +
        std::to_string(controlPin.second) + " rests at " + std::to_string(rows[0].rest) + " V, swings " + std::to_string(direction * swing) + " V, played " +
        std::to_string(std::lround(20 * std::log10(drive))) + " dB hot; " + std::to_string(photocells.size()) + " photocells, attenuation " +
        std::to_string(20 * std::log10(cells[0].attenuation.front())) + " to " + std::to_string(20 * std::log10(cells[0].attenuation.back())) + " dB, " +
        std::to_string(cells.size()) + " tables");

    // what the gain element made of a control: the control in units of its swing (a photocell's light), and the gain in dB
    const auto measured = [&](const Row& row, size_t samples, auto&& next, Vec* seen, Vec* gain) {
        auto lit = photocells;
        const auto& cell = cells[row.cell];
        for (size_t i = 0; i < samples; ++i) {
            const double volts = next(i);
            double at = volts;
            if (!lit.empty() && gain) {
                at = 0;
                for (auto& photo : lit)
                    at += photo(volts);
            }
            if (i % stride)
                continue;
            if (seen)
                seen->push_back(20 * (lit.empty() ? volts / span : lit[0].part.illumination(volts)));
            if (gain)
                gain->push_back(-20 * std::log10(cell.at(at).first));
        }
    };
    for (auto& row : rows) {
        double slow = row.control[0];
        const double mix = -std::expm1(-1 / (rate * std::exp(base[gb::memory])));
        Vec seen, gain;
        measured(row, signal.size(), [&](size_t i) { return slow += mix * (row.control[i] - slow), row.control[i] + base[gb::share] * (slow - row.control[i]); }, &seen, &gain);
        row.seen.assign(seen.begin(), seen.end()), row.gain.assign(gain.begin(), gain.end());
    }
    const auto miss = [&](const gb::Values& p, const Row& row, bool inGain, Vec& out, size_t samples) {
        gb::Detector detector;
        auto v = p;
        v[gb::rest] = row.rest;
        detector.set(v, direction, rate);
        Vec played;
        played.reserve(row.seen.size());
        measured(row, samples, [&](size_t i) { return detector(row.sense[i]); }, inGain ? nullptr : &played, inGain ? &played : nullptr);
        const auto& target = inGain ? row.gain : row.seen;
        for (size_t i = 0; i < played.size(); ++i)
            out.push_back(played[i] - target[i]);
    };
    const auto rms = [&](const gb::Values& p, const Row& row, bool inGain = true, size_t shorter = 1) {
        Vec r;
        miss(p, row, inGain, r, signal.size() / shorter);
        const double e = std::sqrt(std::inner_product(r.begin(), r.end(), r.begin(), 0.) / static_cast<double>(r.size()));
        return std::isfinite(e) ? e : 1e30;
    };
    // the bounds a part's value can take
    gb::Values lowest{}, highest{};
    const auto bound = [&](gb::Param p, double from, double to) { lowest[p] = from, highest[p] = to; };
    bound(gb::driveDb, -80, 100), bound(gb::lowCutHz, std::log(.2), std::log(500.)), bound(gb::shelfLow, -30, 30), bound(gb::shelfHigh, -30, 30);
    bound(gb::shelfHz, std::log(50.), std::log(18000.)), bound(gb::shelfQ, std::log(.1), std::log(5.)), bound(gb::ceiling, std::log(.02), std::log(1e4)), bound(gb::bias, -2, 2);
    bound(gb::blockHz, std::log(.2), std::log(500.)), bound(gb::highCutHz, std::log(1000.), std::log(23000.)), bound(gb::drop, -5, 20), bound(gb::softness, std::log(.01), std::log(1.));
    bound(gb::attack, std::log(1e-7), std::log(5.)), bound(gb::release, std::log(1e-4), std::log(20.)), bound(gb::coupling, 0, 5);
    // `free` of p's values on `use` rows, each row's own offsets kept
    std::vector<gb::Values> offsets(rows.size());
    const auto fitted = [&](gb::Values p, const std::vector<gb::Param>& free, const std::vector<size_t>& use, bool inGain, int iterations) {
        Vec x, from, to;
        for (const auto f : free)
            x.push_back(p[f]), from.push_back(lowest[f]), to.push_back(highest[f]);
        const auto with = [&](const Vec& at, size_t r) {
            auto v = p;
            for (size_t i = 0; i < free.size(); ++i)
                v[free[i]] = at[i];
            for (size_t i = 0; i < gb::count; ++i)
                v[i] += offsets[r][i];
            return v;
        };
        x = leastSquares([&](const Vec& at, Vec& out) {
            for (const size_t r : use)
                miss(with(at, r), rows[r], inGain, out, signal.size());
        }, x, from, to, iterations, threads, cancel);
        for (size_t i = 0; i < free.size(); ++i)
            p[free[i]] = x[i];
        return p;
    };
    // the best `keep` of `starts` by the control's miss over the row's first half
    const auto bestOf = [&](const std::vector<gb::Values>& starts, size_t r, size_t keep) {
        std::vector<std::pair<double, size_t>> loss(starts.size());
        parallel(threads, starts.size(), &cancel, [&](size_t, size_t i) { return loss[i] = {rms(starts[i], rows[r], false, 2), i}, true; });
        std::ranges::sort(loss);
        std::vector<gb::Values> best;
        for (size_t i = 0; i < std::min(keep, loss.size()); ++i)
            best.push_back(starts[loss[i].second]);
        return best;
    };

    report("fitting the detector", .6);
    const std::vector<gb::Param> timing{gb::driveDb, gb::drop, gb::attack, gb::release};
    std::vector<gb::Param> shape{gb::driveDb, gb::lowCutHz, gb::shelfLow, gb::shelfHigh, gb::shelfHz, gb::shelfQ, gb::ceiling, gb::bias, gb::blockHz, gb::highCutHz,
                                 gb::drop, gb::softness, gb::attack, gb::release};
    if (trails)
        shape.push_back(gb::coupling), base[gb::coupling] = 1;
    double loud = 1e-9;
    for (const float v : rows[0].sense)
        loud = std::max<double>(loud, std::abs(v));
    const double reach = photocells.empty() ? swing : std::max(swing, high);
    base[gb::lowCutHz] = std::log(5.), base[gb::blockHz] = std::log(5.), base[gb::shelfLow] = base[gb::shelfHigh] = 1, base[gb::shelfHz] = std::log(4000.);
    base[gb::shelfQ] = std::log(.7), base[gb::highCutHz] = std::log(15000.), base[gb::softness] = std::log(.045);
    {
        // The amplifier's response is read, not searched: tones of many pitches and 1 kHz at many levels, where a pitch counts as the
        // 1 kHz sense that raises the control as far. Left to the least squares on programme, it has a valley per shape.
        constexpr int tone = rate * 3 / 25;
        constexpr std::array<double, 14> pitches{40, 60, 100, 160, 250, 400, 630, 1000, 1600, 2500, 4000, 6300, 10000, 14000};
        std::vector<float> sweep;
        for (const double hz : pitches)
            for (const float v : tones({{.2 * drive, hz}}, tone))
                sweep.push_back(v);
        for (double db = -42; db <= 2; db += 4)
            for (const float v : tones({{std::pow(10., db / 20) * drive, 1000.}}, tone))
                sweep.push_back(v);
        const auto heard = rendered({drawn}, sweep, atSense), moves = rendered({drawn}, sweep, atControl);
        if (heard.empty() || moves.empty())
            return fail("the sweep did not render");
        std::vector<std::pair<double, double>> read;  // the sense's level, dB, and the control's top
        for (size_t from = 0; from < sweep.size(); from += tone) {
            double mean = 0, power = 0, top = 0;
            for (size_t i = from + tone / 2; i < from + tone; ++i)
                mean += static_cast<double>(heard[0][i]) / (tone / 2);
            for (size_t i = from + tone / 2; i < from + tone; ++i)
                power += std::pow(static_cast<double>(heard[0][i]) - mean, 2), top = std::max(top, direction * (static_cast<double>(moves[0][i]) - rows[0].rest));
            read.emplace_back(10 * std::log10(power + 1e-20), top);
        }
        std::vector<std::pair<double, double>> response;  // hz, dB over 1 kHz
        for (size_t i = 0; i < pitches.size(); ++i)
            for (size_t k = pitches.size() + 1; k < read.size(); ++k)
                if (read[i].second > .02 * swing && read[k].second >= read[i].second && read[k - 1].second < read[i].second) {
                    const double t = (read[i].second - read[k - 1].second) / (read[k].second - read[k - 1].second);
                    response.emplace_back(pitches[i], std::lerp(read[k - 1].first, read[k].first, t) - read[i].first);
                    break;
                }
        const auto levelAt = [](const gb::Values& p, double hz) {
            const auto c = gb::analog({p[gb::shelfLow], 1., p[gb::shelfHigh], std::exp(p[gb::shelfHz]), std::exp(p[gb::shelfQ])}, rate);
            const auto z = std::polar(1., -2 * std::numbers::pi * hz / rate);
            return 20 * std::log10(std::abs((c[0] + c[1] * z + c[2] * z * z) / (1. + c[3] * z + c[4] * z * z)));
        };
        auto shaped = base;
        if (response.size() > 6) {
            const std::vector<gb::Param> four{gb::shelfLow, gb::shelfHigh, gb::shelfHz, gb::shelfQ};
            Vec from, low4, high4;
            for (const auto p : four)
                from.push_back(base[p]), low4.push_back(lowest[p]), high4.push_back(highest[p]);
            from[2] = std::log(500.), from[3] = std::log(.3), from.push_back(0), low4.push_back(-60), high4.push_back(60);
            double loss = 0;
            const auto w = leastSquares([&](const Vec& x, Vec& r) {
                auto p = base;
                for (size_t i = 0; i < four.size(); ++i)
                    p[four[i]] = x[i];
                for (const auto& [hz, db] : response)
                    r.push_back(levelAt(p, hz) + x[4] - db);
            }, from, low4, high4, 80, threads, cancel, &loss);
            for (size_t i = 0; i < four.size(); ++i)
                shaped[four[i]] = w[i];
            std::string list;
            for (const auto& [hz, db] : response)
                list += " " + std::to_string(db).substr(0, 5) + "@" + std::to_string(static_cast<int>(hz));
            log("dynamics: the detector amplifier's response, dB" + list + "; its poles " + std::to_string(std::sqrt(loss / static_cast<double>(response.size()))) + " off");
        }
        std::vector<gb::Values> starts;
        for (const auto& from : {base, shaped})
            for (double gain = -12; gain <= 24; gain += 6)
                for (const double drop : {.4, 1.5})
                    for (const double attack : {1e-6, 3e-3})
                        for (const double release : {1e-3, .05, .3, 1.})
                            for (const double top : {.5, 4.})
                                for (const double bias : {-.6, .6}) {
                                    auto p = from;
                                    p[gb::driveDb] = 20 * std::log10((reach + drop) / loud) + gain - levelAt(p, 1000), p[gb::drop] = drop, p[gb::attack] = std::log(attack);
                                    p[gb::release] = std::log(release), p[gb::ceiling] = std::log(top * (reach + drop)), p[gb::bias] = bias;
                                    starts.push_back(p);
                                }
        starts = bestOf(starts, 0, 3);
        for (auto& p : starts)
            p = fitted(fitted(p, timing, {0}, false, 5), shape, {0}, false, 10);
        base = bestOf(starts, 0, 1)[0];
        base = fitted(base, shape, {0}, true, 20);
    }
    log("dynamics: detector at the defaults " + std::to_string(rms(base, rows[0])) + " dB rms of gain; drive " + std::to_string(base[gb::driveDb]) + " dB, drop " +
        std::to_string(base[gb::drop]) + " V, attack " + std::to_string(std::exp(base[gb::attack])) + " s, release " + std::to_string(std::exp(base[gb::release])) + " s, coupling " +
        std::to_string(base[gb::coupling]));

    // each knob's laws: the one value (then two, then three) whose own refit at both ends brings the gain back
    std::vector<DynamicsLight::Curve> curves;
    const auto nameOf = [](size_t p) { return std::string(gb::names[p]); };
    const auto refit = [&](gb::Values from, const std::vector<gb::Param>& free, size_t r) {
        std::vector<gb::Values> starts;
        for (const double by : {0., -1., 1., -2., 2., -4., 4.}) {
            starts.push_back(from);
            const auto p = free.back();
            starts.back()[p] = std::clamp(from[p] + by * (p == gb::driveDb ? 6 : p == gb::drop ? .3 : 1.), lowest[p], highest[p]);
        }
        const auto keep = std::exchange(offsets[r], gb::Values{});
        auto p = fitted(bestOf(starts, r, 1)[0], free, {r}, false, 8);
        p = fitted(p, free, {r}, true, 12);
        offsets[r] = keep;
        return p;
    };
    {
        for (size_t m = 0; m < moved.size() && !cancel; ++m) {
            const size_t at = 1 + 2 * m, q = moved[m];
            const auto& c = controls[q];
            std::array<gb::Values, 2> now{base, base};
            std::vector<gb::Param> free;
            double error = std::max(rms(base, rows[at]), rms(base, rows[at + 1]));
            const double before = error;
            while (free.size() < 3 && error > 1.5 * rms(base, rows[0]) + .1) {
                std::optional<std::pair<gb::Param, std::array<gb::Values, 2>>> best;
                double least = error;
                for (const auto p : timing) {
                    if (std::ranges::find(free, p) != free.end())
                        continue;
                    auto with = free;
                    with.push_back(p);
                    const std::array<gb::Values, 2> tried{refit(now[0], with, at), refit(now[1], with, at + 1)};
                    if (const double e = std::max(rms(tried[0], rows[at]), rms(tried[1], rows[at + 1])); e < least)
                        least = e, best = {p, tried};
                    if (least < 1.5 * rms(base, rows[0]) + .1)
                        break;
                }
                if (!best || least > .7 * error || error - least < .05)
                    break;
                error = least, now = best->second, free.push_back(best->first);
            }
            for (const auto p : free) {
                std::vector<std::pair<double, double>> offset;
                for (const size_t e : {size_t{0}, size_t{1}})
                    offset.emplace_back(c.fraction(rows[at + e].position[q]), now[e][p] - base[p]);
                curves.push_back({p, q, {}, knobLaw(offset, c.fraction(c.defaultPosition))});
                for (const size_t e : {size_t{0}, size_t{1}})
                    offsets[at + e][p] = curves.back().law.at(offset[e].first, c.fraction(c.defaultPosition));
            }
            std::string names;
            for (const auto p : free)
                names += " " + nameOf(p) + " " + std::to_string(now[0][p] - base[p]) + "/" + std::to_string(now[1][p] - base[p]);
            log("dynamics: " + c.name + " moves" + (names.empty() ? " nothing" : names) + ": " + std::to_string(before) + " -> " + std::to_string(error) + " dB rms of gain");
        }
    }
    // the shape once more over the drawn throw's rows together, each at its laws
    if (knobRows > 1) {
        std::vector<size_t> together(knobRows);
        std::iota(together.begin(), together.end(), size_t{0});
        base = fitted(base, shape, together, true, 8);
    }
    // each switch throw: its own four values
    std::vector<std::vector<double>> throwOffsets(gb::count);
    for (size_t r = knobRows; r < rows.size() && !cancel; ++r) {
        std::vector<gb::Values> starts;
        for (double gain = -18; gain <= 18; gain += 6)
            for (const double drop : {-1., 0., 1.})
                for (const double release : {-2., 0., 1.}) {
                    starts.push_back(base);
                    starts.back()[gb::driveDb] += gain, starts.back()[gb::drop] += drop, starts.back()[gb::release] += release;
                }
        auto p = fitted(bestOf(starts, r, 1)[0], timing, {r}, false, 12);
        p = fitted(p, timing, {r}, true, 15);
        for (const auto f : timing)
            offsets[r][f] = p[f] - base[f];
    }
    for (size_t q = knobs; q < controls.size(); ++q)
        for (const auto f : timing) {
            DynamicsLight::Curve curve{f, q, std::vector<double>(static_cast<size_t>(controls[q].throws)), {}};
            for (size_t r = knobRows; r < rows.size(); ++r)
                if (rows[r].position[q] != drawn[q])
                    curve.values[static_cast<size_t>(std::lround(rows[r].position[q] * (controls[q].throws - 1)))] = offsets[r][f];
            curves.push_back(std::move(curve));
        }
    if (cancel)
        return result.outcome = Result::Outcome::cancelled, result;

    // the rest volts each control leaves, and each knob's level at the open cut's sense and output: six points over the travel
    report("fitting the audio path", .85);
    const double restVolts = rows[0].rest;
    const auto openCut = [&](const Doc& d) { return cutAt(d, restVolts); };
    std::vector<std::vector<double>> at{drawn};
    std::vector<size_t> owner{0};
    constexpr std::array<double, 6> travel{0, .1, .25, .5, .75, 1};
    for (size_t q = 0; q < controls.size(); ++q)
        for (size_t i = 0; i < (controls[q].throws ? static_cast<size_t>(controls[q].throws) : travel.size()); ++i)
            at.push_back(turned(q, controls[q].throws ? static_cast<double>(i) / (controls[q].throws - 1) : travel[i])), owner.push_back(q);
    const auto soft = tones({{.003, 1000.}}, rate / 5);
    auto levels = at;  // a knob of the detector's turns no level
    std::erase_if(levels, [&](const auto& position) { return std::ranges::any_of(moved, [&](size_t q) { return position[q] != drawn[q]; }); });
    const auto openOut = rendered(levels, soft, openCut), openSensed = rendered(levels, soft, [&](const Doc& d) { return probeAt(openCut(d), sense); });
    const auto rests = rendered(at, std::vector<float>(256), atControl);
    if (openOut.empty() || openSensed.empty() || rests.empty())
        return fail("the open cut did not render");
    const auto level = [&](const std::vector<float>& y) { return harmonicDb(y.data() + rate / 10, rate / 10, 1); };
    Vec makeupDb(at.size());
    for (size_t i = 1; i < at.size();) {
        const size_t q = owner[i];
        const auto& c = controls[q];
        std::array<std::vector<std::pair<double, double>>, 3> offset;  // before the element, behind it, the rest volts
        for (; i < at.size() && owner[i] == q; ++i) {
            const auto l = static_cast<size_t>(std::ranges::find(levels, at[i]) - levels.begin());
            const double f = c.fraction(at[i][q]), before = l < levels.size() ? level(openSensed[l]) - level(openSensed[0]) : 0;
            makeupDb[i] = l < levels.size() ? std::max(level(openOut[l]) - level(openOut[0]) - before, -60.) : 0;
            offset[0].emplace_back(f, before), offset[1].emplace_back(f, makeupDb[i]), offset[2].emplace_back(f, rests[i][0] - rests[0][0]);
        }
        for (size_t part = 0; part < 3; ++part) {
            const auto parameter = std::array{gb::preDb, gb::makeupDb, gb::rest}[part];
            if (std::ranges::all_of(offset[part], [&](const auto& o) { return std::abs(o.second) < (part == 2 ? 1e-4 : .01); }))
                continue;
            DynamicsLight::Curve curve{parameter, q, {}, {}};
            double off = 0;
            if (c.throws)
                for (const auto& [_, o] : offset[part])
                    curve.values.push_back(o);
            else
                curve.law = knobLaw(offset[part], c.fraction(c.defaultPosition), &off);
            std::string measuredAt;
            for (const auto& [f, o] : offset[part])
                measuredAt += " " + std::to_string(o) + "@" + std::to_string(f).substr(0, 5);
            log("dynamics: " + c.name + " moves " + nameOf(parameter) + measuredAt + ", its law " + std::to_string(off) + " off");
            curves.push_back(std::move(curve));
        }
    }

    // the paths in front of and behind the open element: biquads on the levels of a tone per third octave, 3 Hz to
    // 16 kHz; behind it two, one for the coupling capacitors and transformer, whose rumble is all there is between notes
    std::array<double, 5> pre{}, rumble{}, post{};
    {
        std::vector<double> bands;
        for (double hz = 3; hz < 17000; hz *= std::pow(2., 1. / 3))
            if (bands.empty() || std::round(hz) > bands.back())
                bands.push_back(std::round(hz));
        const int settling = rate;
        std::vector<float> chord(static_cast<size_t>(settling + rate));  // whole cycles of every tone in its last second
        for (size_t i = 0; i < chord.size(); ++i)
            for (size_t b = 0; b < bands.size(); ++b)
                chord[i] += static_cast<float>(.001 * std::sin(2 * std::numbers::pi * (bands[b] * static_cast<double>(i) / rate + .37 * static_cast<double>(b * b))));
        // half the difference of the chord and its negative, so neither a bias nor its settling is in it
        const auto linear = [&](const std::function<Doc(const Doc&)>& of) {
            auto y = rendered({drawn}, chord, of);
            auto negative = chord;
            for (auto& v : negative)
                v = -v;
            const auto other = rendered({drawn}, negative, of);
            for (size_t i = 0; !y.empty() && !other.empty() && i < chord.size(); ++i)
                y[0][i] = (y[0][i] - other[0][i]) / 2;
            return y;
        };
        const auto out = linear(openCut), sensed = linear([&](const Doc& d) { return probeAt(openCut(d), sense); });
        if (out.empty() || sensed.empty())
            return fail("the open path did not render");
        const auto path = [&](const std::vector<float>& x, const std::vector<float>& y, std::vector<std::array<double, 5>*> sections) {
            Vec db;
            std::complex<double> middle;
            for (const double hz : bands) {
                std::complex<double> in, back;
                for (size_t i = static_cast<size_t>(settling); i < x.size(); ++i) {
                    const auto e = std::polar(1., -2 * std::numbers::pi * hz * static_cast<double>(i) / rate);
                    in += static_cast<double>(x[i]) * e, back += static_cast<double>(y[i]) * e;
                }
                db.push_back(20 * std::log10(std::abs(back / in)));
                if (hz > 700 && hz < 1500)
                    middle += back / in;
            }
            const double g = std::pow(10., db[db.size() / 2] / 20);
            double least = INFINITY;
            Vec best;
            const auto levelOf = [&](const Vec& w, double hz) {
                const auto z = std::polar(1., -2 * std::numbers::pi * hz / rate);
                double sum = 20 * std::log10(g);
                for (size_t i = 0; i < w.size(); i += 5) {
                    const auto c = gb::analog({w[i], w[i + 1], w[i + 2], std::exp(w[i + 3]), std::exp(w[i + 4])}, rate);
                    sum += 20 * std::log10(std::abs((c[0] + c[1] * z + c[2] * z * z) / (1. + c[3] * z + c[4] * z * z)) + 1e-30);
                }
                return sum;
            };
            for (const double hz : {8., 40., 1000., 8000.}) {
                Vec start, from, to;
                for (size_t i = 0; i < sections.size(); ++i)
                    for (const auto& [initial, bottom, top] : {std::tuple{1., -30., 30.}, {1., -30., 30.}, {1., -30., 30.}, {std::log(i ? 12000. : hz), std::log(2.), std::log(21000.)}, {std::log(.7), std::log(.1), std::log(5.)}})
                        start.push_back(initial), from.push_back(bottom), to.push_back(top);
                double loss = 0;
                const auto p = leastSquares([&](const Vec& w, Vec& r) {
                    for (size_t b = 0; b < bands.size(); ++b)
                        r.push_back(levelOf(w, bands[b]) - db[b]);
                }, start, from, to, 80, threads, cancel, &loss);
                if (loss < least)
                    least = loss, best = p;
            }
            std::string list;
            for (const double v : db)
                list += " " + std::to_string(v).substr(0, 5);
            log("dynamics: path, dB per third octave from 3 Hz:" + list);
            const double sign = middle.real() < 0 ? -g : g;
            for (size_t i = 0; i < sections.size(); ++i) {
                const double scale = i ? 1 : sign;
                *sections[i] = {scale * best[5 * i], scale * best[5 * i + 1], scale * best[5 * i + 2], std::exp(best[5 * i + 3]), std::exp(best[5 * i + 4])};
            }
            return std::sqrt(least / static_cast<double>(bands.size()));
        };
        const double before = path(chord, sensed[0], {&pre}), after = path(sensed[0], out[0], {&rumble, &post});
        log("dynamics: the path to the sense " + std::to_string(before) + " dB rms off, from there to the output " + std::to_string(after));
    }

    // the output stage's clip, before or after the make-up knobs: the open cut's tones, at the drawn knobs and at each make-up knob's top
    bool clipFirst = false;
    int clipOrder = 0;
    {
        std::vector<float> x;
        constexpr std::array<double, 6> steps{-42, -24, -18, -12, -6, 0};
        for (const double db : steps)
            for (const float v : tones({{std::pow(10., db / 20), 1000.}}, rate / 5))
                x.push_back(v);
        std::vector<std::vector<double>> tops{drawn};
        Vec boost{0};
        for (size_t i = 1; i < at.size(); ++i)
            if (makeupDb[i] > .5 && !controls[owner[i]].throws && at[i][owner[i]] == 1)
                tops.push_back(at[i]), boost.push_back(makeupDb[i]);
        const auto y = rendered(tops, x, openCut);
        if (y.empty())
            return fail("the output stage did not render");
        const double soft1 = level(openSensed[0]) - 20 * std::log10(.003);  // the sense's dB per unit in
        const auto colour = [&](const float* from) {
            const double h1 = harmonicDb(from, rate / 10, 1);
            return std::array{h1, std::max(harmonicDb(from, rate / 10, 2) - h1, -60.), std::max(harmonicDb(from, rate / 10, 3) - h1, -60.)};
        };
        std::vector<std::array<double, 3>> full;
        for (const auto& take : y)
            for (size_t l = 0; l < steps.size(); ++l)
                full.push_back(colour(take.data() + l * static_cast<size_t>(rate / 5) + rate / 10));
        const auto off = [&](const Vec& p, bool before, int knee, Vec& r) {
            const auto clip = knee ? gb::OutputClip{std::exp(p[0]), std::exp(p[1]), knee} : gb::OutputClip{};
            std::array<double, 48> wave;
            for (size_t t = 0; t < tops.size(); ++t) {
                double softest = 0;
                for (size_t l = 0; l < steps.size(); ++l) {
                    const double a = std::pow(10., (soft1 + steps[l]) / 20), m = std::pow(10., boost[t] / 20);
                    for (size_t i = 0; i < wave.size(); ++i) {
                        const double s = a * std::sin(2 * std::numbers::pi * static_cast<double>(i) / 48);
                        wave[i] = before ? m * clip(s) : clip(m * s);
                    }
                    const double h1 = harmonicDb(wave.data(), 48, 1);
                    softest = l ? softest : h1;
                    const auto& f = full[t * steps.size() + l];
                    r.push_back(2 * (h1 - softest - f[0] + full[t * steps.size()][0]));
                    r.push_back(.3 * (std::max(harmonicDb(wave.data(), 48, 2) - h1, -60.) - f[1]));
                    r.push_back(.3 * (std::max(harmonicDb(wave.data(), 48, 3) - h1, -60.) - f[2]));
                }
            }
        };
        Vec plain;
        off({}, false, 0, plain);
        const double open1 = std::inner_product(plain.begin(), plain.end(), plain.begin(), 0.);
        double least = .8 * open1;
        for (const auto& [before, knee] : {std::pair{false, 1}, {false, 2}, {false, 3}, {true, 1}, {true, 2}, {true, 3}})
            for (double over = -12; over <= 36; over += 6)
                for (const double lopsided : {-.4, .4}) {
                    double loss = 0;
                    const auto p = leastSquares([&](const Vec& v, Vec& r) { off(v, before, knee, r); }, {(soft1 + over) / 20 * std::numbers::ln10 + lopsided, (soft1 + over) / 20 * std::numbers::ln10 - lopsided}, {-20, -20}, {20, 20}, 30, 1, cancel, &loss);
                    if (loss < least)
                        least = loss, clipOrder = knee, clipFirst = before, base[gb::clipUp] = p[0], base[gb::clipDown] = p[1];
                }
        if (clipOrder) {
            Vec left;
            off({base[gb::clipUp], base[gb::clipDown]}, clipFirst, clipOrder, left);
            std::string misses;
            for (size_t i = 0; i < full.size(); ++i)
                for (size_t k = 0; k < 3; ++k)
                    misses += " " + std::to_string(k ? full[i][k] : full[i][0] - full[i / steps.size() * steps.size()][0]).substr(0, 6) + (k ? ":" : "=") + std::to_string(left[3 * i + k] / (k ? .3 : 2)).substr(0, 5);
            log("dynamics: output stage, each level's gain, second and third harmonic and their misses:" + misses);
        }
        log("dynamics: output stage " + std::to_string(std::sqrt(open1 / static_cast<double>(plain.size()))) + " dB off unclipped, " +
            std::to_string(std::sqrt(least / static_cast<double>(plain.size()))) + (clipOrder ? clipFirst ? " clipping before the make-up" : " clipping behind the make-up" : ", left linear"));
    }

    // the Lite
    std::ostringstream s;
    s.precision(10);
    const auto list = [&](const auto& v) {
        for (size_t i = 0; i < v.size(); ++i)
            s << (i ? ", " : "") << v[i];
        s << "]";
    };
    s << R"({"format": "livewdf-dynamics-light", "version": 2, "device": ")" << document.name << R"(", "sample_rate": 48000, "whole": {"direction": )" << direction
      << R"(, "clip_before_makeup": )" << (clipFirst ? "true" : "false") << R"(, "clip_order": )" << clipOrder << R"(, "controls": [)";
    for (size_t q = 0; q < controls.size(); ++q)
        s << (q ? ", " : "") << R"({"name": ")" << controls[q].name << R"(", "throws": )" << controls[q].throws << R"(, "default": )" << controls[q].defaultPosition
          << R"(, "taper": ")" << controls[q].taper << R"(", "taper_mid": )" << controls[q].taperMid << "}";
    s << R"(], "pre": [)", list(pre), s << R"(, "low": [)", list(rumble), s << R"(, "post": [)", list(post), s << R"(, "photocells": [)";
    for (size_t i = 0; i < photocells.size(); ++i)
        s << (i ? ", " : "") << R"({"dark_ohms": )" << 1 / photocells[i].dark << R"(, "bright_ohms": )" << photocells[i].part.brightOhms << R"(, "reference_v": )"
          << photocells[i].part.referenceVolts << R"(, "gamma": )" << photocells[i].part.gamma << R"(, "attack_s": )" << photocells[i].part.attackSeconds << R"(, "release_s": )"
          << photocells[i].part.releaseSeconds << "}";
    s << R"(], "cell_switch": ")" << cellSwitch << R"(", "cells": [)";
    const auto writeCell = [&](const gb::Cell& cell) {
        s << R"({"from": )" << cell.from << R"(, "step": )" << cell.step << R"(, "attenuation": [)", list(cell.attenuation), s << R"(, "sense": [)", list(cell.sense), s << "}";
    };
    if (cellSwitch.empty())
        writeCell(cells[0]);
    else {
        const auto q = static_cast<size_t>(std::ranges::find(controls, cellSwitch, &DynamicsLight::Control::name) - controls.begin());
        for (int t = 0; t < controls[q].throws; ++t) {
            const double to = static_cast<double>(t) / (controls[q].throws - 1);
            const auto row = std::ranges::find_if(rows, [&](const Row& r) { return r.position[q] == to; });
            s << (t ? ", " : ""), writeCell(cells[row->cell]);
        }
    }
    s << R"(], "parameters": {)";
    bool comma = false;
    for (size_t p = 0; p < gb::count; ++p) {
        if (p == gb::clipUp && !clipOrder)
            break;
        s << (std::exchange(comma, true) ? ", " : "") << '"' << gb::names[p] << R"(": {"base": )" << base[p];
        for (const bool law : {true, false}) {
            s << (law ? R"(, "laws": {)" : R"(, "curves": {)");
            bool more = false;
            for (const auto& c : curves)
                if (c.parameter == p && c.values.empty() == law) {
                    s << (std::exchange(more, true) ? ", " : "") << '"' << controls[c.control].name << R"(": [)";
                    law ? list(std::array{c.law.scale, c.law.end, c.law.load}) : list(c.values);
                }
            s << "}";
        }
        s << "}";
    }
    s << "}}}";
    result.profileJson = s.str();

    // the Lite as it plays, held out: every pool piece at its own knobs against Full's output, in 10 ms frames over the floor
    DynamicsLight lite;
    if (!lite.load(result.profileJson))
        return fail("the fitted Lite does not load");
    lite.prepare(rate);
    double sum = 0;
    size_t counted = 0;
    const size_t piece = static_cast<size_t>(pool.length);
    for (size_t i = 0; i < static_cast<size_t>(pool.pieces()); ++i) {
        for (size_t j = 0; j < pool.knobs.size(); ++j)
            if (const int index = lite.knobIndex(pool.knobs[j].name); index >= 0)
                lite.setKnob(index, pool.positions[i * pool.knobs.size() + j]);
        lite.reset();
        std::vector<float> played(pool.input.begin() + static_cast<std::ptrdiff_t>(i * piece), pool.input.begin() + static_cast<std::ptrdiff_t>((i + 1) * piece));
        lite.processWhole(played.data(), pool.length);
        for (size_t from = leadIn; from + 480 <= piece; from += 480)
            if (const double full = meanSquare(pool.target.data() + i * piece + from, 480); full > 1e-7) {
                sum += std::pow(10 * std::log10((meanSquare(played.data() + from, 480) + 1e-20) / full), 2);
                ++counted;
            }
    }
    log("dynamics: held out, " + std::to_string(pool.pieces()) + " pool pieces at random knobs: " + std::to_string(std::sqrt(sum / static_cast<double>(std::max<size_t>(counted, 1)))) +
        " dB rms of output level in 10 ms frames");
    for (size_t r = 0; r < rows.size(); ++r) {
        auto p = base;
        for (size_t i = 0; i < gb::count; ++i)
            p[i] += offsets[r][i];
        log("dynamics: setting " + rows[r].name + " " + std::to_string(rms(p, rows[r])) + " dB rms of gain, sense to gain element");
    }
    result.outcome = Result::Outcome::ok;
    report("done", 1);
    return result;
}

}  // namespace livewdf::litefit

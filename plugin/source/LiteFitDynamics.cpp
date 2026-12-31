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
#include "format/Json.h"
#include "format/PartLibrary.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <map>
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

// a 1 kHz sine held at one level in dBFS after another
std::vector<float> heldTone(std::initializer_list<std::pair<int, double>> samplesDb, double hz = 1000) {
    std::vector<float> x;
    for (const auto [samples, db] : samplesDb)
        for (int i = 0; i < samples; ++i)
            x.push_back(static_cast<float>(std::pow(10., db / 20) * std::sin(2 * std::numbers::pi * hz * static_cast<double>(x.size()) / 48000)));
    return x;
}

// a tone's level under a Hann window, which the thump of a knob or a rail that moved before it does not reach
std::complex<double> toneAt(const float* y, int n, double hz = 1000) {
    std::complex<double> sum;
    for (int i = 0; i < n; ++i)
        sum += static_cast<double>(y[i]) * (1 - std::cos(2 * std::numbers::pi * i / n)) * std::polar(1., -2 * std::numbers::pi * hz * i / rate);
    return sum * std::complex(0., 2. / n);
}
double decibels(std::complex<double> level) { return 20 * std::log10(std::abs(level) + 1e-12); }
double toneDb(const float* y, int n) { return decibels(toneAt(y, n)); }

// Full at one setting: the sense's and the control net's volts, the gain element's table there, and the gain it had (every stride)
struct Row {
    std::string name;
    std::vector<double> position;
    std::vector<float> sense, control;
    double rest = 0, span = 1;  // span: a throw's scale of the control on its way to the element
    size_t cell = 0;
    std::vector<float> seen, gain;
};

// the law through a knob's measured offsets: its end resistance and load on log grids, the scale by least squares; a ratio's is a divider's,
// scale 1, in a loop
gb::KnobLaw knobLaw(const std::vector<std::pair<double, double>>& fractionOffset, double atDefault, double* miss = nullptr, bool ratio = false) {
    gb::KnobLaw best;
    double least = INFINITY;
    for (double load = 0; ratio ? load > -1e3 : load < (fractionOffset.size() > 2 ? 20. : .01); load = load * 1.3 + (ratio ? -.02 : .02))
        for (double end = 1e-5; end < 30; end *= 1.1)
            for (const double at : {end, -1 - end}) {
                double xy = 0, xx = 1e-12, sum = 0;
                const auto weight = [](double offset) { return offset < -40 ? .01 : 1.; };  // how silent the bottom is matters little
                for (const auto& [f, offset] : fractionOffset) {
                    const double x = gb::KnobLaw{1, at, load}.at(f, atDefault);
                    xy += weight(offset) * x * offset, xx += weight(offset) * x * x;
                }
                const double scale = ratio ? 1 : xy / xx;
                for (const auto& [f, offset] : fractionOffset)
                    sum += weight(offset) * std::pow(gb::KnobLaw{scale, at, load}.at(f, atDefault) - offset, 2);
                if (sum < least)
                    least = sum, best = {scale, at, load};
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

namespace {
/// A second sidechain's detector as its own fit found it, with what the first one's needs to feed it.
struct Second {
    DynamicsLight::Sidechain side;
    std::vector<DynamicsLight::Control> controls;
    std::complex<double> sensed;               // its sense's level at the open cut
    std::vector<DynamicsLight::Curve> throws;  // and what each switch does to that, dB
    double far = 0;                            // volts it takes the element's control off rest
};

/// The controls of a gate that shares the control net and is off as drawn (the 82E10's Range at 0, the Compex's Expander Off): one shuts the
/// element at rest and leaves a loud tone alone, the others do nothing while it is off. Their laws would shut the Lite at every level.
struct Beside {
    std::set<std::string> gate, others;
    Doc alone;  // the gate on and the compressor at the control that quiets it
};
Beside gateOffAsDrawn(const Doc& document, const wdf::ProfileSection& section, int threads, bool callTimers, const std::atomic<bool>& cancel) {
    const auto control = std::ranges::find(section.ports, std::string("control"), &wdf::ProfileSection::Port::role);
    if (control == section.ports.end())
        return {};
    std::vector<Doc> docs{document};
    docs[0].powerAmpProfile.clear(), docs[0].profileSections.clear();
    std::vector<std::string> names{""};
    const auto turn = [&](const auto& group, const auto& set) {
        docs.push_back(docs[0]), names.push_back(group.name);
        for (auto& p : docs.back().components)
            if (std::ranges::find(group.members, p.id, &wdf::LiveControlMember::id) != group.members.end())
                set(p);
    };
    for (const auto& group : wdf::potControlGroups(docs[0]))
        for (const double end : {0., 1.})
            turn(group, [&](auto& p) { p.values["pos"] = end; });
    for (const auto& group : wdf::switchControlGroups(docs[0]))
        for (int t = 0; t < wdf::switchResThrowCount(*std::ranges::find(docs[0].components, group.members.front().id, &wdf::SchematicComponent::id)); ++t)
            turn(group, [&](auto& p) { p.properties["select"] = std::to_string(t); });
    constexpr int part = rate / 4;
    std::vector<float> x(part);
    for (const float v : tones({{4., 1000.}}, part))
        x.push_back(v);
    x.resize(4 * part);
    std::vector<Doc> probes = docs;
    for (const auto& doc : docs)
        probes.push_back(probeAt(doc, control->part + ":" + control->pin));
    std::vector<std::vector<float>> y(probes.size(), std::vector<float>(x.size()));
    std::vector<RenderJob> jobs;
    for (size_t i = 0; i < probes.size(); ++i)
        jobs.push_back({&probes[i], {}, x.data(), y[i].data()});
    if (!renderJobs(jobs, {}, static_cast<int>(x.size()), threads, callTimers, cancel))
        return {};
    const auto level = [&](size_t i) { return 10 * std::log10(meanSquare(y[i].data() + part * 3 / 2, part / 2) + 1e-20); };
    const auto volts = [&](size_t i, int from) { return std::accumulate(y[docs.size() + i].begin() + from, y[docs.size() + i].begin() + from + part / 8, 0.) / (part / 8); };
    const double rest = volts(0, 0), loud = volts(0, part * 7 / 4);
    Beside found;
    auto& [gate, others, alone] = found;
    size_t on = 0, quiet = 0;
    for (size_t i = 1; i < docs.size(); ++i) {
        double most = std::abs(level(i) - level(0)) / 5;  // as a share of the control's swing; 1 dB of output counts as a fifth
        for (size_t n = 0; n < x.size(); ++n)
            most = std::max(most, std::abs(static_cast<double>(y[docs.size() + i][n]) - y[docs.size()][n]) / std::abs(loud - rest));
        if ((volts(i, 0) - rest) / (loud - rest) > .25 && std::abs(volts(i, part * 7 / 4) - loud) < .1 * std::abs(loud - rest)) {
            gate.insert(names[i]);
            if (!on || (volts(i, 0) - volts(on, 0)) / (loud - rest) > 0)
                on = i;
        } else if (most > .2)
            others.insert(names[i]);
        if (std::abs(volts(i, part * 7 / 4) - volts(i, 0)) < .02 * std::abs(loud - rest) && (!quiet || std::abs(volts(i, 0) - rest) < std::abs(volts(quiet, 0) - rest)))
            quiet = i;
    }
    if (!gate.empty())
        for (const auto& name : names)
            if (!name.empty() && !others.contains(name))
                gate.insert(name);
    if (on && quiet) {
        alone = docs[on];
        for (auto& p : alone.components)
            if (const auto& to = *std::ranges::find(docs[quiet].components, p.id, &wdf::SchematicComponent::id); to.values != std::ranges::find(docs[0].components, p.id, &wdf::SchematicComponent::id)->values ||
                                                                                                                to.properties != std::ranges::find(docs[0].components, p.id, &wdf::SchematicComponent::id)->properties)
                p = to;
        // of its own two-way switches' throws the ones that take it from shut to open over the fewest levels
        std::vector<float> grows;
        for (int db = -96; db <= 0; db += 3)
            for (const float v : tones({{std::pow(10., db / 20.), 1000.}}, rate / 10))
                grows.push_back(v);
        for (const auto& group : wdf::switchControlGroups(alone)) {
            if (!gate.contains(group.name))
                continue;
            Doc flipped = alone;
            for (auto& p : flipped.components)
                if (std::ranges::find(group.members, p.id, &wdf::LiveControlMember::id) != group.members.end() && wdf::switchResThrowCount(p) == 2)
                    p.properties["select"] = std::to_string(1 - wdf::switchResPosition(p));
            const std::array<Doc, 2> tries{probeAt(alone, control->part + ":" + control->pin), probeAt(flipped, control->part + ":" + control->pin)};
            std::array<std::vector<float>, 2> moves{std::vector<float>(grows.size()), std::vector<float>(grows.size())};
            if (!renderJobs({{&tries[0], {}, grows.data(), moves[0].data()}, {&tries[1], {}, grows.data(), moves[1].data()}}, {}, static_cast<int>(grows.size()), threads, callTimers, cancel))
                return found;
            const auto between = [&](const std::vector<float>& v) {
                const auto ends = std::ranges::minmax(v);
                return std::ranges::count_if(v, [&](float at) { return std::abs(2 * at - ends.min - ends.max) < .8f * (ends.max - ends.min); });
            };
            if (const auto [least, most] = std::ranges::minmax(moves[1]); std::abs(most - least) > .25 * std::abs(loud - rest) && between(moves[1]) < .5 * between(moves[0]))
                alone = std::move(flipped);
        }
    }
    return found;
}

// `asSecond`: only the detector is wanted, into it; `second`: one that is already fitted; `held`: controls that stay as drawn
Result fitDynamics(const Doc& document, const wdf::ProfileSection& given, const Pool& pool, int threads, bool callTimers,
                   const std::atomic<bool>& cancel, const std::function<void(const std::string&, double)>& report,
                   const std::function<void(const std::string&)>& say, const Second* second, Second* asSecond, const std::set<std::string>& held = {}) {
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

    // the cut: a rail holds the control net, the section's nonlinear parts that drive it go; the others stay for what they load
    const auto& parts = doc.components;
    const auto member = [&](const auto& p) { return std::ranges::find(section.parts, p.id) != section.parts.end(); };
    const auto sidechain = [&](const auto& p) {
        static const std::set<std::string> linear{"res", "cap", "ind", "pot", "varres", "ctrlres", "switch_res"};
        return member(p) && !linear.contains(p.type);
    };
    const auto netOf = [&](const std::string& id, const std::string& pin) { return std::ranges::find(parts, id, &wdf::SchematicComponent::id)->pins.at(pin); };
    auto controlNet = netOf(control->part, control->pin);
    // a FET's linearising resistor puts the audio on its gate too, so the cut is at the sidechain's end of the resistor that feeds the gate
    const auto farEnd = [&](const auto& p) {
        const auto end = std::ranges::find_if(p.pins, [&](const auto& pin) { return pin.second != controlNet; });
        return p.pins.size() == 2 && (p.type == "res" || p.type == "cap") && end != p.pins.end() && std::ranges::any_of(p.pins, [&](const auto& pin) { return pin.second == controlNet; }) ? end->second : std::string();
    };
    if (std::ranges::any_of(parts, [&](const auto& p) { return p.type == "jfet" && p.pins.at("gate") == controlNet; }) &&
        std::ranges::any_of(parts, [&](const auto& p) { return !member(p) && !farEnd(p).empty() && farEnd(p) != doc.groundNode; }))
        for (const auto& p : parts)
            if (const auto net = member(p) && p.type == "res" ? farEnd(p) : std::string(); !net.empty() && std::ranges::any_of(parts, [&](const auto& driver) {
                    return member(driver) && (driver.type == "vcvs" || driver.type == "opamp") && driver.pins.contains("out") && driver.pins.at("out") == net; })) {
                controlNet = net;
                break;
            }
    std::vector<std::string> gone;
    for (const auto& p : parts)
        if (sidechain(p) && std::ranges::any_of(p.pins, [&](const auto& pin) { return pin.second == controlNet; }))
            gone.push_back(p.id);
    const auto removed = [&](const auto& p) { return std::ranges::find(gone, p.id) != gone.end(); };
    // a kept part's pin on the net, the gain element's first
    const auto pinOn = [&](const std::string& net, bool gainFirst) {
        static const std::set<std::string> gain{"photores", "vca", "that2180", "dbx200", "ca3080", "jfet", "mosfet", "triode", "pentode"};
        std::optional<std::tuple<bool, std::string, int>> best;
        for (const auto& p : parts) {
            const auto& names = editor::partPins(p);
            for (size_t i = 0; i < names.size(); ++i)
                if (!sidechain(p) && !removed(p) && p.pins.contains(names[i]) && p.pins.at(names[i]) == net && p.type != "gnd" && p.type != "net_label" && p.type != "in" &&
                    p.type != "out" && p.type != "scope")
                    if (const std::tuple candidate{gainFirst && !gain.contains(p.type), p.id, static_cast<int>(i)}; !best || candidate < *best)
                        best = candidate;
        }
        return best ? Pin{std::get<1>(*best), std::get<2>(*best)} : Pin{};
    };
    const Pin controlPin = pinOn(controlNet, true);
    // where the sense may be: from the section's sense ports through its kept parts, then through any, never across the control, a supply, the input or the output
    std::set<std::string> supply{doc.groundNode, doc.inputNet()};
    for (const auto& p : parts)
        if (p.type == "rail" || p.type == "out")
            for (const auto& [_, net] : p.pins)
                supply.insert(net);
    std::vector<std::string> order;
    for (const auto& port : section.ports)
        if (port.role == "sense" && std::ranges::find(order, netOf(port.part, port.pin)) == order.end())
            order.push_back(netOf(port.part, port.pin));
    for (const bool beyond : {false, true})
        for (size_t at = 0; at < order.size() && order.size() < 40; ++at)
            for (const auto& p : parts)
                if ((beyond || member(p)) && !sidechain(p) && std::ranges::any_of(p.pins, [&](const auto& pin) { return pin.second == order[at]; }))
                    for (const auto& [_, net] : p.pins)
                        if (net != controlNet && !supply.contains(net) && std::ranges::find(order, net) == order.end())
                            order.push_back(net);
    // what the cut leaves hanging on nothing would make the circuit singular, so it goes too
    auto tied = supply;
    tied.insert(controlNet);
    for (size_t before = 0; before != tied.size();) {
        before = tied.size();
        for (const auto& p : parts)
            if (!removed(p) && std::ranges::any_of(p.pins, [&](const auto& pin) { return tied.contains(pin.second); }))
                for (const auto& [_, net] : p.pins)
                    tied.insert(net);
    }
    for (const auto& p : parts)
        if (member(p) && !removed(p) && std::ranges::none_of(p.pins, [&](const auto& pin) { return tied.contains(pin.second); }))
            gone.push_back(p.id);
    Pin sense;
    if (controlPin.first.empty())
        return fail("the sidechain's control has no kept part");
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
            if (sidechain(p) || std::ranges::none_of(p.pins, [&](const auto& pin) { return pin.second == reached[at]; }))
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
    bool valve = false;  // a tube's grid on the control, or resistors, switches, buffers and an input transformer away
    std::vector<std::string> near;
    if (const auto element = std::ranges::find(parts, elementPin.first, &wdf::SchematicComponent::id); element == parts.end() || element->type == "triode" || element->type == "pentode")
        near.push_back(controlNet);
    for (size_t at = 0; at < near.size(); ++at)
        for (const auto& p : parts) {
            if (sidechain(p) || std::ranges::none_of(p.pins, [&](const auto& pin) { return pin.second == near[at]; }))
                continue;
            valve |= (p.type == "triode" || p.type == "pentode") && p.pins.at("grid") == near[at];
            if (p.type == "res" || p.type == "pot" || p.type == "varres" || p.type == "vcvs" || p.type == "switch_res" || p.type.starts_with("transformer"))
                for (const auto& [_, net] : p.pins)
                    if (!supply.contains(net) && std::ranges::find(near, net) == near.end())
                        near.push_back(net);
        }
    bool trails = !elementPin.first.empty() && netOf(elementPin.first, editor::partPins(*std::ranges::find(parts, elementPin.first, &wdf::SchematicComponent::id))[static_cast<size_t>(elementPin.second)]) != controlNet;
    std::vector<gb::Photocell> photocells;
    for (const auto& p : parts)
        if (p.type == "photores" && !sidechain(p) && std::ranges::any_of(p.pins, [&](const auto& pin) { return gainPin(p, pin.first) && pin.second == controlNet; })) {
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
        if (held.contains(group.name))
            continue;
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
        if (held.contains(group.name))
            continue;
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
    // `x` through each of the documents as drawn, silence where one does not render
    const auto throughEach = [&](const std::vector<Doc>& docs, const std::vector<float>& x) {
        std::vector<std::vector<float>> out(docs.size(), std::vector<float>(x.size()));
        std::vector<RenderJob> jobs;
        for (size_t i = 0; i < docs.size(); ++i)
            jobs.push_back({&docs[i], {}, x.data(), out[i].data()});
        if (!renderJobs(jobs, {}, static_cast<int>(x.size()), threads, callTimers, cancel))  // one that does not render fails them all
            for (size_t i = 0; i < docs.size(); ++i)
                if (!renderJobs({jobs[i]}, {}, static_cast<int>(x.size()), 1, callTimers, cancel))
                    std::ranges::fill(out[i], 0.f);
        return out;
    };
    // a soft tone's level at each position through the document `of` makes; one render steps through the positions of a throw
    constexpr int dwell = rate / 5;
    const auto soft = tones({{.003, 1000.}}, dwell);
    const auto repeated = [&](size_t times) {
        std::vector<float> x;
        for (size_t i = 0; i < times; ++i)
            x.insert(x.end(), soft.begin(), soft.end());
        return x;
    };
    constexpr size_t together = 8;
    const auto levelsAt = [&](const std::vector<std::vector<double>>& at, const std::function<Doc(const Doc&)>& of) {
        std::vector<std::vector<size_t>> chunks;
        const auto sameThrows = [&](size_t a, size_t b) { return std::equal(at[a].begin() + static_cast<std::ptrdiff_t>(knobs), at[a].end(), at[b].begin() + static_cast<std::ptrdiff_t>(knobs)); };
        for (size_t i = 0; i < at.size(); ++i) {
            const auto chunk = std::ranges::find_if(chunks, [&](const auto& c) { return c.size() < together && sameThrows(c[0], i); });
            chunk == chunks.end() ? chunks.push_back({i}) : chunk->push_back(i);
        }
        std::vector<Doc> docs;
        std::vector<std::vector<float>> out;
        for (const auto& c : chunks)
            docs.push_back(of(thrown(at[c[0]]))), out.emplace_back(c.size() * dwell);
        const auto x = repeated(together);
        std::vector<RenderJob> jobs;
        for (size_t c = 0; c < chunks.size(); ++c) {
            jobs.push_back({&docs[c], values(at[chunks[c][0]]), x.data(), out[c].data(), nullptr, static_cast<int>(out[c].size())});
            for (size_t i = 1; i < chunks[c].size(); ++i)
                jobs.back().then.push_back(values(at[chunks[c][i]]));
        }
        std::vector<std::complex<double>> level(at.size());
        if (!renderJobs(jobs, ids, 0, threads, callTimers, cancel))
            return decltype(level){};
        for (size_t c = 0; c < chunks.size(); ++c)
            for (size_t i = 0; i < chunks[c].size(); ++i)
                level[chunks[c][i]] = toneAt(out[c].data() + i * dwell + dwell / 2, dwell / 2);
        // a photocell is still on its way from the place before: such a place is played again from its own settled state
        std::vector<size_t> drifting;
        std::vector<std::vector<double>> alone;
        for (size_t c = 0; c < chunks.size(); ++c)
            for (size_t i = 1; i < chunks[c].size(); ++i)
                if (const auto early = toneAt(out[c].data() + i * dwell + dwell / 2, dwell / 4), late = toneAt(out[c].data() + i * dwell + 3 * dwell / 4, dwell / 4);
                    std::abs(late - early) > .003 * std::abs(late) + 1e-7)
                    drifting.push_back(chunks[c][i]), alone.push_back(at[chunks[c][i]]);
        const auto settled = rendered(alone, repeated(1), of);
        for (size_t i = 0; i < settled.size(); ++i)
            level[drifting[i]] = toneAt(settled[i].data() + dwell / 2, dwell / 2);
        return level;
    };
    const auto atControl = [&](const Doc& d) { return probeAt(d, controlPin); };
    const auto atSense = [&](const Doc& d) { return probeAt(d, sense); };
    report("measuring the control", 0);

    // how hot Full has to be played for 20 dB of reduction at the defaults, then the knobs whose turn the control follows there
    double drive = 1, pitch = 1000;
    bool banded = false;  // a de-esser: it hears how much of the sense is high, at any level
    {
        const auto swings = [&](double amplitude, double hz) {
            const auto moves = rendered({drawn}, tones({{amplitude, hz}}, rate / 4), atControl);
            // settled: the click a low tone starts with is high too
            return moves.empty() ? 0. : std::abs(std::accumulate(moves[0].end() - rate / 8, moves[0].end(), 0.) / (rate / 8) - moves[0][0]);
        };
        if (const double high = swings(.3, 6300); high > 3 * swings(.3, 100))
            pitch = 6300, banded = std::abs(high - swings(.05, 6300)) < .2 * high;
    }
    {
        auto x = tones({{.003, pitch}}, rate / 4);
        for (const double top : {1., 4., 16.})
            for (const float v : tones({{top, pitch}}, rate / 4))
                x.push_back(v);
        const auto gain = [&](const std::vector<float>& y, int part, double amplitude) { return 10 * std::log10(meanSquare(y.data() + part * rate / 4 + rate / 8, rate / 8) + 1e-20) - 20 * std::log10(amplitude); };
        auto y = rendered({drawn}, x, [](const Doc& d) { return d; });
        if (y.empty())
            return fail("Full did not render");
        // a device that hardly works as drawn has nothing to fit there: the laws start where one knob makes it work instead
        const auto works = [](const std::vector<float>& moves) {
            const auto [least, most] = std::ranges::minmax(moves);
            return static_cast<double>(most) - static_cast<double>(least);
        };
        if (const auto asDrawn = rendered({drawn}, x, atControl); !asDrawn.empty()) {
            std::vector<std::vector<double>> tried;
            std::vector<size_t> whose;
            for (size_t q = 0; q < knobs; ++q)
                for (const double end : {0., 1.})
                    tried.push_back(turned(q, (drawn[q] + end) / 2)), tried.push_back(turned(q, end)), whose.insert(whose.end(), 2, q);
            const auto moves = rendered(tried, x, atControl);
            size_t best = 0;
            for (size_t i = 1; i < moves.size(); ++i)
                best = works(moves[i]) > 1.5 * works(moves[best]) ? i : best;
            if (!moves.empty() && works(moves[best]) > 10 * works(asDrawn[0])) {
                const size_t q = whose[best];
                drawn = tried[best], controls[q].defaultPosition = drawn[q], controls[q].position = static_cast<float>(drawn[q]);
                for (auto& p : doc.components)
                    if (std::ranges::find(members[q], p.id) != members[q].end())
                        p.values["pos"] = drawn[q];
                y = rendered({drawn}, x, [](const Doc& d) { return d; });
                if (y.empty())
                    return fail("Full did not render");
                log("dynamics: as drawn it hardly works, so the laws start from " + controls[q].name + " at " + std::to_string(drawn[q]));
            }
        }
        for (int part = 1; part < 4 && gain(y[0], part, drive) > gain(y[0], 0, .003) - 20; ++part)
            drive = std::pow(4., part);
        drive = banded ? 1 : std::min(drive, 16.);
    }
    // each control's level at the sense and at the output with the control net held at rest: six points over a knob's travel, every throw
    double shut = 0;  // the control volts that shut the element furthest
    std::complex<double> through;  // and what it lets past then
    double restVolts = 0;  // where the gain element is open: a compressor's at rest, a gate's over its loudest tone
    bool gates = false;
    const auto openCut = [&](const Doc& d) { return cutAt(d, restVolts); };
    std::vector<std::vector<double>> places{drawn};
    std::vector<size_t> owner{0};
    constexpr std::array<double, 6> travel{0, .1, .25, .5, .75, 1};
    for (size_t q = 0; q < controls.size(); ++q)
        for (size_t i = 0; i < (controls[q].throws ? static_cast<size_t>(controls[q].throws) : travel.size()); ++i)
            places.push_back(turned(q, controls[q].throws ? static_cast<double>(i) / (controls[q].throws - 1) : travel[i])), owner.push_back(q);
    std::vector<std::complex<double>> openOut, openSensed, dryPart(places.size());
    std::complex<double> dryScale;  // the dry gain at the player's sum over its part of the output
    std::string bypassSwitch;
    int bypassThrow = 0;
    double bypassGain = 1;
    std::optional<size_t> blend;  // the knob that mixes the dry input in
    std::vector<std::vector<double>> positions{drawn};
    std::vector<size_t> moved;  // the knob of each pair of rows after the first
    const auto apart = [&](const std::vector<float>& a, const auto& b) {
        double worst = 0;
        for (size_t i = 0; i < a.size(); ++i)
            worst = std::max(worst, std::abs(static_cast<double>(a[i]) - b(i)));
        return worst;
    };
    {
        auto tail = tones({{drive * .7, pitch}}, rate / 4);
        tail.resize(tail.size() * 2);
        auto y = rendered({drawn}, tail, atControl);
        if (y.empty())
            return fail("the control did not render");
        const auto farthest = [&] { return static_cast<double>(*std::ranges::max_element(y[0], {}, [&](float v) { return std::abs(v - y[0][0]); })); };
        restVolts = y[0][0];
        if (rendered({drawn}, soft, openCut).empty()) {
            std::string without;
            for (const auto& id : gone)
                without += " " + id;
            return fail("the circuit does not play with " + controlPin.first + "." + std::to_string(controlPin.second) + " held and without" + without);
        }
        const auto passes = [&](double volts) {
            const auto out = rendered({drawn}, soft, [&](const Doc& d) { return cutAt(d, volts); });
            return out.empty() ? 0 : toneDb(out[0].data() + dwell / 2, dwell / 2);
        };
        if (gates = passes(farthest()) > passes(restVolts) + 6; gates) {
            banded = false, pitch = 1000;  // the key's own filter
            // where it opens as the tone grows, the test levels go from 36 dB under to 24 over that
            constexpr int step = rate / 10;
            std::vector<float> grows;
            for (int db = -96; db <= 0; db += 3)
                for (const float v : tones({{std::pow(10., db / 20.), 1000.}}, step))
                    grows.push_back(v);
            const auto moves = rendered({drawn}, grows, atControl);
            if (moves.empty())
                return fail("the control did not render");
            const auto [least, most] = std::ranges::minmax(moves[0]);
            const auto opens = std::ranges::find_if(moves[0], [&](float v) { return std::abs(v - moves[0][0]) > .5f * (most - least); }) - moves[0].begin();
            drive = std::pow(10., (24. - 96. + 3. * static_cast<double>(opens / step)) / 20.);
            tail = tones({{.7 * drive, 1000.}}, rate / 4);
            tail.resize(tail.size() * 2);
            y = rendered({drawn}, tail, atControl);
            if (y.empty())
                return fail("the control did not render");
            restVolts = farthest();
        }
        // the sense: the first of those nets where the cut leaves the audio as loud as in Full and ten times louder for ten times the input
        // (a log amplifier's or a rectifier's output is no sense)
        auto louder = soft;
        for (const float v : soft)
            louder.push_back(10 * v);
        std::vector<Pin> follows, nets;
        std::map<Pin, double> quietAt;
        for (const auto& net : order)
            if (const auto pin = pinOn(net, false); !pin.first.empty())
                nets.push_back(pin);
        const auto batch = static_cast<size_t>(std::max(threads, 1));
        for (size_t from = 0; from < nets.size() && follows.size() < 8; from += batch) {
            const std::span some(nets.begin() + static_cast<std::ptrdiff_t>(from), std::min(batch, nets.size() - from));
            std::vector<Doc> cuts, full;
            for (const auto& pin : some)
                cuts.push_back(probeAt(openCut(doc), pin)), full.push_back(probeAt(doc, pin));
            const auto heard = throughEach(cuts, louder), whole = throughEach(full, soft);
            for (size_t i = 0; i < some.size(); ++i) {
                const double quiet = toneDb(heard[i].data() + dwell / 2, dwell / 2), loudly = toneDb(heard[i].data() + dwell + dwell / 2, dwell / 2);
                if (quiet < -90 || std::abs(loudly - quiet - 20) > .5) {
                    log("dynamics: no sense at " + some[i].first + "." + std::to_string(some[i].second) + ", " + std::to_string(quiet) + " dB and " + std::to_string(loudly - quiet) + " dB up for 20 more");
                    continue;
                }
                const double inFull = toneDb(whole[i].data() + dwell / 2, dwell / 2);
                quietAt[some[i]] = quiet, std::abs(inFull - quiet) < .2 ? follows.push_back(some[i]) : log("dynamics: no sense at " + some[i].first + "." + std::to_string(some[i].second) + ", the cut moves it " + std::to_string(quiet - inFull) + " dB");
            }
        }
        if (follows.empty())
            return fail("none of the sidechain's " + std::to_string(nets.size()) + " nets follows the audio");
        // of those the first in front of the sidechain's own switches: where no throw moves the output against it, at 40 Hz or 1 kHz
        std::vector<std::vector<double>> thrownAt;
        for (size_t i = 0; i < places.size(); ++i)
            if (i == 0 || controls[owner[i]].throws)
                thrownAt.push_back(places[i]);
        const auto two = tones({{.003, 1000.}, {.003, 40.}}, dwell);
        const auto heardAt = [&](const std::function<Doc(const Doc&)>& of) {
            Vec db;
            for (const auto& out : rendered(thrownAt, two, of))
                for (const double hz : {40., 1000.})
                    db.push_back(decibels(toneAt(out.data() + dwell / 2, dwell / 2, hz)));
            return db;
        };
        // and where a knob that leaves Full's control alone (a level behind the loop) does not turn it
        auto outside = drawn;
        std::vector<std::vector<double>> farEnds;
        for (size_t q = 0; q < knobs; ++q)
            farEnds.push_back(turned(q, drawn[q] < .75 ? 1 : 0));
        const auto held = rendered(farEnds, tail, atControl);
        for (size_t q = 0; q < held.size(); ++q)
            if (apart(held[q], [&](size_t i) { return static_cast<double>(y[0][i]); }) < .02 * std::abs(farthest() - y[0][0]))
                outside[q] = farEnds[q][q];
        sense = follows[0];
        const auto out = thrownAt.size() > 1 ? heardAt(openCut) : Vec{};
        std::vector<Doc> turnedOut;  // each net with those knobs as drawn, then turned
        for (const auto& pin : follows)
            for (const auto* position : {&drawn, &outside}) {
                auto d = doc;
                for (size_t q = 0; q < knobs; ++q)
                    for (auto& p : d.components)
                        if (std::ranges::find(members[q], p.id) != members[q].end())
                            p.values["pos"] = (*position)[q];
                turnedOut.push_back(probeAt(d, pin));
            }
        const auto levels = throughEach(turnedOut, tail);
        double least = INFINITY;
        auto loudOut = rendered({drawn}, tail, [](const Doc& d) { return d; });
        for (auto& quiet : rendered({drawn}, soft, openCut))
            loudOut.push_back(std::move(quiet));
        for (size_t f = 0; f < follows.size(); ++f) {
            const auto& pin = follows[f];
            double moves = 0;
            if (const auto seen = out.empty() ? Vec{} : heardAt([&](const Doc& d) { return probeAt(openCut(d), pin); }); !seen.empty())
                for (size_t i = 2; i < seen.size(); ++i)
                    moves += std::abs(out[i] - seen[i] - out[i % 2] + seen[i % 2]);
            const auto loud = [&](size_t i) { return toneDb(levels[i].data() + rate / 8, rate / 8); };
            moves += 10 * std::abs(loud(2 * f + 1) - loud(2 * f));
            if (loudOut.size() == 2) {  // nor does an amplifier of the sidechain clip in front of it: it grows as the output does, or the input
                const double grows = loud(2 * f) - quietAt[pin];
                const double output = toneDb(loudOut[0].data() + rate / 8, rate / 8) - toneDb(loudOut[1].data() + dwell / 2, dwell / 2);
                moves += 10 * std::max(0., std::min(std::abs(grows - output), std::abs(grows - 20 * std::log10(.7 * drive / .003))) - .2);
            }
            log("dynamics: a sense at " + pin.first + "." + std::to_string(pin.second) + ", " + std::to_string(moves) + " dB apart from the output");
            if (moves < least - .1)
                least = moves, sense = pin;
            if (least < .05 * static_cast<double>(out.size()))  // each throw's levels within the renders' own spread
                break;
        }
        openOut = levelsAt(places, openCut), openSensed = levelsAt(places, [&](const Doc& d) { return probeAt(openCut(d), sense); });
        if (openOut.empty() || openSensed.empty())
            return fail("the open cut did not render");
        const auto atRest = [&](const std::vector<float>& a) { return [&a](size_t) { return static_cast<double>(a[0]); }; };
        const double swing = apart(y[0], atRest(y[0]));
        // what a control lets past the gain element: the part of the output that stays when the element shuts. A throw with nothing else is a bypass
        shut = gates ? y[0][0] : farthest();
        std::vector<std::vector<double>> ends;  // the control shuts the element further at some knob's end
        for (size_t q = 0; q < knobs && !gates; ++q)
            ends.push_back(turned(q, 0)), ends.push_back(turned(q, 1));
        for (const auto& volts : rendered(ends, tail, atControl))
            for (const double v : volts)
                shut = (v - restVolts) * (farthest() - restVolts) > 0 && std::abs(v - restVolts) > std::abs(shut - restVolts) ? v : shut;
        auto shutOut = levelsAt(places, [&](const Doc& d) { return cutAt(d, shut); });
        if (shutOut.empty())
            return fail("the shut cut did not render");
        through = shutOut[0] / openOut[0];
        for (size_t i = 1; i < places.size(); ++i) {
            if (!gates && std::abs(openOut[i] / openOut[0] - 1.) < .01)  // the element open, or let go of; a gate's bypass is as loud as the open gate
                continue;
            const auto q = owner[i];
            const auto dry = (shutOut[i] - through * openOut[i]) / (1. - through), wet = openOut[i] - dry;
            if (std::abs(dry) < 3 * std::abs(wet))
                continue;
            if (!controls[q].throws)
                blend = q;
            else {
                if (bypassSwitch.empty())  // a key listen passes the gain element by as well
                    bypassSwitch = controls[q].name, bypassThrow = static_cast<int>(std::lround(places[i][q] * (controls[q].throws - 1))), bypassGain = dry.real() / .003, openOut[i] = openOut[0];
                shutOut[i] = through * openOut[i];
            }
        }
        for (size_t i = 0; blend && i < places.size(); ++i)
            dryPart[i] = (shutOut[i] - through * openOut[i]) / (1. - through), openOut[i] -= dryPart[i];
        dryScale = openSensed[0] / openOut[0] / .003;
        // a knob that turns the sense or the output with the control held is a level, not the detector's
        std::vector<size_t> candidates;
        std::vector<std::vector<double>> scan;
        for (size_t q = 0; q < knobs; ++q) {
            const auto turns = [&](double to) {
                const auto i = static_cast<size_t>(std::ranges::find(places, turned(q, to)) - places.begin());
                return std::abs(decibels(openOut[i] / openOut[0])) > 1 || std::abs(decibels(openSensed[i] / openSensed[0])) > 1;
            };
            if (gates || (!turns(0) && !turns(1))) {  // a gate's rows each have their own sense
                candidates.push_back(q);
                for (const double to : {0., drawn[q] / 2, (1 + drawn[q]) / 2, 1.})
                    scan.push_back(turned(q, to));
            }
        }
        auto probing = tail;
        if (gates)  // a threshold shows only at the levels around it
            for (int db = -60; db <= 0; db += 6)
                for (const float v : tones({{drive * std::pow(10., db / 20.), pitch}}, rate / 10))
                    probing.push_back(v);
        const auto asDrawn = rendered({drawn}, probing, atControl);
        const auto heard = rendered(scan, probing, atControl);
        if (asDrawn.empty() || heard.size() != scan.size())
            return fail("the control did not render");
        for (size_t k = 0; k < candidates.size(); ++k) {
            const auto drawnAt = [&](size_t i) { return static_cast<double>(asDrawn[0][i]); };
            const auto silent = [&](size_t i) { return apart(heard[i], atRest(heard[i])) < .02 * swing; };  // says nothing: halfway there instead
            if (std::max({apart(heard[4 * k], drawnAt), apart(heard[4 * k + 1], drawnAt), apart(heard[4 * k + 2], drawnAt), apart(heard[4 * k + 3], drawnAt)}) > .05 * swing) {
                positions.push_back(scan[4 * k + (silent(4 * k) ? 1 : 0)]);
                positions.push_back(scan[4 * k + (silent(4 * k + 3) ? 2 : 3)]);
                moved.push_back(candidates[k]);
            } else
                log("dynamics: " + controls[candidates[k]].name + " leaves the control alone");
        }
    }
    log("dynamics: levels of " + std::to_string(places.size()) + " knob positions, " + std::to_string(moved.size()) + " knobs move the detector");
    const size_t knobRows = positions.size();
    std::vector<std::vector<double>> thrownTo;
    for (size_t q = knobs; q < controls.size(); ++q)
        for (int t = 0; t < controls[q].throws; ++t)
            if (const double to = static_cast<double>(t) / (controls[q].throws - 1); std::abs(to - drawn[q]) > 1e-6 && (controls[q].name != bypassSwitch || t != bypassThrow))
                thrownTo.push_back(turned(q, to));
    {  // a throw that leaves the control and the sense alone needs no row
        std::vector<std::vector<double>> all{drawn};
        all.insert(all.end(), thrownTo.begin(), thrownTo.end());
        auto x = tones({{drive * .7, 1000.}}, rate / 4);
        x.resize(x.size() * 2);
        const auto heard = rendered(all, x, atControl);
        if (heard.empty())
            return fail("the control did not render");
        const double swing = apart(heard[0], [&](size_t) { return static_cast<double>(heard[0][0]); });
        for (size_t i = 1; i < all.size(); ++i) {
            const auto place = static_cast<size_t>(std::ranges::find(places.begin() + 1, places.end(), all[i]) - places.begin());
            if (apart(heard[i], [&](size_t n) { return static_cast<double>(heard[0][n]); }) > .002 * swing || std::abs(decibels(openSensed[place] / openSensed[0])) > .01)
                positions.push_back(all[i]);
        }
    }

    // Full's sense and control on the steps, a burst and pool pieces
    report("measuring the detector", .1);
    std::vector<float> signal(pool.input.begin(), pool.input.begin() + std::min<std::ptrdiff_t>(6 * pool.length, std::ssize(pool.input)));
    for (const auto& x : {heldTone({{leadIn + 12000, -60.}, {12000, -54.}, {12000, -48.}, {12000, -42.}, {12000, -36.}, {12000, -30.}, {12000, -24.}, {12000, -18.},
                                    {12000, -12.}, {12000, -6.}, {12000, 0.}}, pitch),
                          heldTone({{leadIn + 24000, -50.}, {48000, -6.}, {96000, -50.}}, pitch)})
        signal.insert(signal.end(), x.begin(), x.end());
    for (auto& v : signal)
        v *= static_cast<float>(drive);
    std::vector<Row> rows;
    gb::Values base{};
    double direction = 1, low = INFINITY, high = -INFINITY, swing = 0;
    {
        // a sense in front of the element is the same whatever the control does, so one render has every setting that leaves its level alone
        auto senses = rendered({drawn}, signal, atSense);
        const auto open = rendered({drawn}, signal, [&](const Doc& d) { return probeAt(openCut(d), sense); });
        bool ahead = !senses.empty() && !open.empty() && apart(senses[0], [&](size_t i) { return static_cast<double>(open[0][i]); }) < 1e-3 * apart(open[0], [](size_t) { return 0.; });
        for (size_t i = 0; i < places.size(); ++i)
            ahead = ahead && (std::ranges::find(positions, places[i]) == positions.end() || std::abs(decibels(openSensed[i] / openSensed[0])) < .01);
        if (ahead)
            senses.resize(positions.size(), senses[0]);
        else
            senses = rendered(positions, signal, atSense);
        auto volts = rendered(positions, signal, atControl);
        if (senses.empty() || volts.empty())
            return fail("the sense or the control did not render");
        for (size_t r = 0; r < positions.size(); ++r) {
            Row row{r == 0 ? "default" : "", positions[r], std::move(senses[r]), std::move(volts[r]), 0, 1, 0, {}, {}};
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
            double least = INFINITY, moves = 0;
            for (double seconds = .001; seconds < 10; seconds *= 1.05) {
                const double mix = -std::expm1(-1 / (rate * seconds));
                double slow = rows[0].control[0], xy = 0, xx = 1e-20, yy = 0, sx = 0, sy = 0;
                const auto count = static_cast<double>(signal.size());
                for (size_t i = 0; i < signal.size(); ++i) {
                    slow += mix * (rows[0].control[i] - slow);
                    const double x = slow - rows[0].control[i], y = pin[0][i] - rows[0].control[i];
                    xy += x * y, xx += x * x, yy += y * y, sx += x, sy += y;
                }
                moves = yy - sy * sy / count;
                const double share = (xy - sx * sy / count) / (xx - sx * sx / count), left = yy - sy * sy / count - share * (xy - sx * sy / count);
                if (left < least)
                    least = left, base[gb::memory] = std::log(seconds), base[gb::share] = share;
            }
            log("dynamics: the gain element's pin reads " + std::to_string(base[gb::share]) + " of a copy " + std::to_string(std::exp(base[gb::memory])) + " s slow, " +
                std::to_string(1e3 * std::sqrt(least / static_cast<double>(signal.size()))) + " mV rms off");
            if (trails = least < .5 * moves; !trails)  // the audio on a grid, no second capacitor
                base[gb::share] = 0;
        }
    }
    base[gb::rest] = rows[0].rest;
    if (!trails)
        base[gb::memory] = 0;
    // the control goes further than at any of these settings where every knob asks for more: the element's table has to reach there
    const auto depth = [&](size_t r) { return direction * std::accumulate(rows[r].control.begin(), rows[r].control.end(), 0.); };
    std::vector<std::vector<double>> deepest(2, drawn);
    for (size_t q = 0; q < knobs; ++q)
        deepest[0][q] = 0, deepest[1][q] = 1;
    for (size_t m = 0; m < moved.size(); ++m)
        deepest[0][moved[m]] = deepest[1][moved[m]] = positions[depth(1 + 2 * m) > depth(2 + 2 * m) ? 1 + 2 * m : 2 + 2 * m][moved[m]] < drawn[moved[m]] ? 0 : 1;
    for (const auto& volts : rendered(deepest, signal, atControl))
        for (const double v : volts)
            low = std::min(low, v), high = std::max(high, v);
    if (second)
        low = std::min(low, rows[0].rest + direction * second->far), high = std::max(high, rows[0].rest + direction * second->far);
    log("dynamics: Full's sense and control at " + std::to_string(rows.size()) + " settings");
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
        // the output and the sense, each stepped along the rail in a few renders; where the element's pin trails the rail behind a slow
        // capacitor, the rail overshoots so that the pin itself is at the step's volts
        constexpr int hold = 128;
        const double keep = std::exp(-hold / (rate * std::exp(base[gb::memory]))), lag = trails ? base[gb::share] : 0;
        const std::array<Doc, 2> cuts{cutAt(d, rest), probeAt(cutAt(d, rest), sense)};
        const size_t chunks = (volts.size() + together) / together;  // each opens at rest and slides to its first step, which a jump would shake
        const auto x = repeated(together + 3);
        std::vector<std::vector<float>> y(2 * chunks);
        std::vector<RenderJob> jobs;
        for (size_t i = 0; i < y.size(); ++i) {
            std::vector<double> rail(dwell / hold, rest);
            double slow = rest;
            const auto step = [&](double from, double to) {
                for (int h = 1; h <= dwell / hold; ++h) {
                    rail.push_back((std::lerp(from, to, static_cast<double>(h * hold) / dwell) - lag * slow) / (1 - lag));
                    slow = rail.back() + keep * (slow - rail.back());
                }
            };
            const size_t begin = i / 2 * together;
            if (begin < volts.size())
                step(rest, volts[begin]), step(volts[begin], volts[begin]);
            for (size_t k = begin; k < std::min(volts.size(), begin + together); ++k)
                step(volts[k], volts[k]);
            y[i].resize(rail.size() * hold);
            jobs.push_back({&cuts[i % 2], {}, x.data(), y[i].data(), nullptr, static_cast<int>(y[i].size()), {}, rail});
        }
        std::ranges::stable_sort(jobs, {}, &RenderJob::document);
        std::vector<std::array<double, 2>> db(volts.size() + 1);
        if (!renderJobs(jobs, {}, 0, threads, callTimers, cancel))
            return decltype(db){};
        for (size_t side = 0; side < 2; ++side) {
            db.back()[side] = toneDb(y[side].data() + dwell / 2, dwell / 2);
            for (size_t i = 0; i < volts.size(); ++i)
                db[i][side] = toneDb(y[2 * (i / together) + side].data() + (i % together + 3) * dwell + dwell / 2, dwell / 2);
        }
        return db;
    };
    // a throw at a quarter, a half and all of its own control's reach: attenuation and the sense's share, dB
    const auto probe = [&](const Doc& d, const std::vector<double>& at) {
        auto db = table(d, at, restVolts);
        for (size_t i = 0; i + 1 < db.size(); ++i)
            db[i] = {db.back()[0] - db[i][0], db[i][1] - db[i][0] - db.back()[1] + db.back()[0]};
        return db;
    };
    std::vector<std::vector<double>> reaches(rows.size());
    std::vector<std::vector<std::array<double, 2>>> probed(rows.size());
    double first = axis(low), last = axis(high);
    const bool scaled = photocells.empty() && !gates;
    if (scaled) {
        double deepest = 0;
        for (size_t r = knobRows; r < rows.size(); ++r) {
            const double far = *std::ranges::max_element(rows[r].control, {}, [&](float v) { return direction * v; }) - rows[r].rest;
            if (direction * far < .01 * swing) {  // a sidechain switched off
                rows[r].span = 0;
                continue;
            }
            for (const double part : {.25, .5, 1.})
                reaches[r].push_back(rows[r].rest + part * far);
            probed[r] = probe(thrown(rows[r].position), reaches[r]);
            if (probed[r].empty())
                return fail("the gain element did not render");
            deepest = std::max(deepest, probed[r][2][0]);
        }
        // a throw that hands more of the control on takes the drawn table further than its own control goes
        for (int i = 0; i < 5; ++i) {
            double& end = direction > 0 ? last : first;
            const auto db = probe(doc, {end});
            if (db.empty() || db[0][0] > deepest - .05)
                break;
            end = rows[0].rest + 1.6 * (end - rows[0].rest);
        }
        // and what no programme reaches would only coarsen it
        double &deep = direction > 0 ? last : first, &open = direction > 0 ? first : last;
        for (int i = 0; i < 8; ++i) {
            const double nearer = rows[0].rest + .7 * (deep - rows[0].rest);
            const auto db = probe(doc, {nearer});
            if (db.empty() || db[0][0] < 50)
                break;
            deep = nearer;
        }
        if (valve)  // the audio swings the grids past the rest volts too
            open -= .4 * (deep - open);
    }
    const double step = (last - first) / static_cast<double>(points - 1);
    std::vector<double> all(points);
    for (size_t i = 0; i < points; ++i)
        all[i] = first + step * static_cast<double>(i);
    for (size_t r = 0; r < rows.size(); r = r ? r + 1 : knobRows) {
        const Doc d = thrown(rows[r].position);
        if (r && scaled) {
            if (reaches[r].empty())
                continue;
            const auto off = [&](double scale) {
                double worst = 0;
                for (size_t i = 0; i < reaches[r].size(); ++i) {
                    const auto [attenuation, share] = cells[0].at(rows[r].rest + scale * (reaches[r][i] - rows[r].rest));
                    const double drawnDb = 20 * std::log10(attenuation), db = probed[r][i][0];
                    if (std::min(drawnDb, db) < 40)  // past that Preview's tolerance is as loud as the tone
                        worst = std::max({worst, std::abs(drawnDb - db), std::abs(20 * std::log10(share) - probed[r][i][1])});
                }
                return worst;
            };
            double least = off(1);
            for (double scale = 0; least > .1 && scale < 1e3; scale = scale > 0 ? scale * 1.005 : 1e-3)
                if (const double worst = off(scale); worst < least - 1e-9)
                    least = worst, rows[r].span = scale;
            log("dynamics: " + rows[r].name + " takes " + std::to_string(rows[r].span) + " of the control to the element, " + std::to_string(least) + " dB off");
            if (least < .3 || !cellSwitch.empty())
                continue;
            rows[r].span = 1;
        } else if (r) {
            const auto few = table(d, {all[points - 1]}, restVolts);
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
            const auto db = table(d, where, restVolts);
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
        const auto open = static_cast<size_t>(std::ranges::min_element(cell.attenuation) - cell.attenuation.begin());
        // past 40 dB Preview's tolerance is as loud as the tone: a share that undid the attenuation up to there (a sense in front of the element) goes on doing so
        const auto beyond = [&](size_t i, size_t from) {
            const double undone = std::log(cell.sense[from]) / std::max(std::log(cell.attenuation[from]), .1);
            if (cell.attenuation[i] > 100)
                cell.sense[i] = cell.sense[from] * (undone > .9 ? cell.attenuation[i] / cell.attenuation[from] : 1.);
        };
        for (size_t i = open + 1; i < points; ++i)
            beyond(i, i - 1);
        for (size_t i = open; i-- > 0;)
            beyond(i, i + 1);
        cell.integrate();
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
            if (!lit.empty() && gain)
                at = gb::light(lit, volts);
            else if (row.span != 1)
                at = row.rest + row.span * (volts - row.rest);
            if (i % stride)
                continue;
            if (seen)
                seen->push_back(20 * (lit.empty() ? volts / span : lit[0].part.illumination(volts)));
            if (gain)
                gain->push_back(10 * std::log10(std::pow(cell.at(at).first, -2) + 1e-4));  // past 40 dB a burst's first cycles are only shut out
        }
    };
    for (auto& row : rows) {
        double slow = row.control[0];
        const double mix = -std::expm1(-1 / (rate * std::exp(base[gb::memory])));
        Vec seen, gain;
        measured(row, signal.size(), [&](size_t i) { return slow += mix * (row.control[i] - slow), row.control[i] + base[gb::share] * (slow - row.control[i]); }, &seen, &gain);
        row.seen.assign(seen.begin(), seen.end()), row.gain.assign(gain.begin(), gain.end());
    }
    auto kind = gb::Kind::rectifier;
    bool slowBeside = false;
    const auto miss = [&](const gb::Values& p, const Row& row, bool inGain, Vec& out, size_t samples) {
        gb::Detector detector;
        auto v = p;
        v[gb::rest] = row.rest, v[gb::span] = 0;  // the element's, not the detector's
        if (kind == gb::Kind::gate)
            gb::keepOpenEnd(v, rows[0].rest, direction);
        detector.set(v, direction, kind, rate);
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
    bound(gb::blockHz, std::log(.2), std::log(500.)), bound(gb::highCutHz, std::log(1000.), std::log(23000.)), bound(gb::drop, -5, 200), bound(gb::softness, std::log(.01), std::log(5.));
    bound(gb::attack, std::log(1e-7), std::log(5.)), bound(gb::release, std::log(1e-4), std::log(2000.)), bound(gb::coupling, 0, 5);
    bound(gb::average, std::log(1e-6), std::log(1.)), bound(gb::slope, -12, 6), bound(gb::load, std::log(.01), std::log(1e3)), bound(gb::memory, std::log(1e-3), std::log(100.)), bound(gb::holdFor, std::log(1e-5), std::log(5.));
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
    std::vector<gb::Param> timing{gb::driveDb, gb::drop, gb::attack, gb::release};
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
        for (double db = -42; db <= 2; db += 4)
            for (const float v : tones({{std::pow(10., db / 20) * drive, pitch}}, tone))
                sweep.push_back(v);
        const size_t levels = sweep.size();
        sweep.resize(levels + 2 * rate);  // the control lets go of the loudest level before the pitches
        for (const double hz : pitches)
            for (const float v : tones({{.2 * drive, hz}}, tone))
                sweep.push_back(v);
        const auto heard = rendered({drawn}, sweep, atSense), moves = rendered({drawn}, sweep, atControl);
        if (heard.empty() || moves.empty())
            return fail("the sweep did not render");
        std::vector<std::pair<double, double>> read;  // the sense's level, dB, and the control's top: the pitches, then the levels
        for (size_t t = 0; t < pitches.size() + levels / tone; ++t) {
            const size_t from = t < pitches.size() ? levels + 2 * rate + t * tone : (t - pitches.size()) * tone;
            double mean = 0, power = 0, top = 0;
            for (size_t i = from + tone / 2; i < from + tone; ++i)
                mean += static_cast<double>(heard[0][i]) / (tone / 2);
            for (size_t i = from + tone / 2; i < from + tone; ++i)
                power += std::pow(static_cast<double>(heard[0][i]) - mean, 2), top = std::max(top, direction * (static_cast<double>(moves[0][i]) - rows[0].rest));
            read.emplace_back(10 * std::log10(power / (tone / 2) + 1e-20), top);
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
        // a control that follows the sense's level in dB comes from an RMS cell or a log amplifier, one that follows its volts from a rectifier
        std::array<double, 2> kindMiss{};
        double perDb = 0, thresholdDb = 0;
        for (const bool inDb : {false, true}) {
            double n = 0, sx = 0, sy = 0, xx = 0, xy = 0, yy = 0, most = 0;
            for (size_t k = pitches.size(); k < read.size(); ++k)
                most = std::max(most, read[k].second);
            for (size_t k = pitches.size(); k < read.size(); ++k)
                if (const double y = read[k].second; y > .1 * most) {
                    const double x = inDb ? read[k].first : std::pow(10., read[k].first / 20);
                    n += 1, sx += x, sy += y, xx += x * x, xy += x * y, yy += y * y;
                }
            const double slope = (n * xy - sx * sy) / (n * xx - sx * sx + 1e-30), offset = (sy - slope * sx) / n;
            kindMiss[inDb] = std::sqrt(std::max(yy - slope * xy - offset * sy, 0.) / n) / most;
            if (inDb)
                perDb = slope, thresholdDb = -offset / slope;
        }
        const bool logarithmic = !gates && !banded && kindMiss[1] < .5 * kindMiss[0] && kindMiss[1] < .05;
        std::string curve;
        for (size_t k = pitches.size(); k < read.size(); ++k)
            curve += " " + std::to_string(read[k].second) + "@" + std::to_string(read[k].first).substr(0, 5);
        log("dynamics: the control over the sense's level, V at dB:" + curve);
        log("dynamics: a " + std::string(logarithmic ? "logarithmic detector" : "rectifier") + ", the control " + std::to_string(kindMiss[0]) + " of its top off a line on the sense's volts and " +
            std::to_string(kindMiss[1]) + " on its dB, " + std::to_string(perDb) + " V per dB over " + std::to_string(thresholdDb) + " dB");
        if (logarithmic) {
            kind = gb::Kind::logarithmic, timing = {gb::driveDb, gb::slope, gb::attack, gb::release};
            shape = {gb::driveDb, gb::lowCutHz, gb::shelfLow, gb::shelfHigh, gb::shelfHz, gb::shelfQ, gb::blockHz, gb::highCutHz, gb::average, gb::slope, gb::softness, gb::attack, gb::release};
            base[gb::ceiling] = highest[gb::ceiling], base[gb::softness] = std::log(.02 * swing), base[gb::slope] = std::log(perDb * 20 / std::numbers::ln10);
            bound(gb::softness, std::log(1e-4 * swing), std::log(swing));
        }
        const auto flat = base;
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
            for (double gain = logarithmic ? -3 : -12; gain <= (logarithmic ? 3 : 24); gain += logarithmic ? 3 : 6)
                for (const double attack : logarithmic ? std::vector{1e-6, 1e-3, 1e-2, .1} : std::vector{1e-6, 3e-3, .1, 1.})
                    for (const double release : logarithmic ? std::vector{1e-4, .05, .3, 1.} : std::vector{1e-3, .05, .3, 1.}) {
                        auto p = from;
                        p[gb::attack] = std::log(attack), p[gb::release] = std::log(release);
                        if (logarithmic)
                            for (const double average : {1e-6, 3e-3, .03})
                                p[gb::driveDb] = gain - thresholdDb - levelAt(p, 1000), p[gb::average] = std::log(average), starts.push_back(p);
                        else
                            for (const double drop : attack < .1 ? std::array{.4, 1.5} : std::array{10., 40.})  // a transistor's current into the capacitor hardly minds its volts
                                for (const double top : {.5, 4.})
                                    for (const double bias : {-.6, .6}) {
                                        p[gb::driveDb] = 20 * std::log10((reach + drop) / loud) + gain - levelAt(p, 1000), p[gb::drop] = drop;
                                        p[gb::ceiling] = std::log(top * (reach + drop)), p[gb::bias] = bias;
                                        starts.push_back(p);
                                    }
                    }
        if (gates) {
            kind = gb::Kind::gate, timing = {gb::driveDb, gb::holdFor, gb::attack, gb::release};
            shape = {gb::driveDb, gb::lowCutHz, gb::shelfLow, gb::shelfHigh, gb::shelfHz, gb::shelfQ, gb::ceiling, gb::average, gb::slope, gb::softness, gb::holdFor, gb::attack, gb::release};
            base[gb::ceiling] = std::log(swing), base[gb::softness] = std::log(.02 * swing), base[gb::lowCutHz] = base[gb::blockHz] = 0;
            bound(gb::ceiling, std::log(.3 * swing), std::log(3 * swing)), bound(gb::softness, std::log(1e-4 * swing), std::log(swing));
            const auto opens = std::ranges::find_if(read.begin() + static_cast<std::ptrdiff_t>(pitches.size()), read.end(), [&](const auto& r) { return r.second > .5 * swing; });
            const double openDb = opens == read.end() ? 0 : opens->first;
            starts.clear();
            for (const double over : {-9., -6., -3., 0., 3., 6.})
                for (const double steep : {1., 6., 20.})  // dB from shut to open
                    for (const double average : {1e-4, 3e-3, .02})
                        for (const double hold : {1e-3, .03, .2})
                            for (const double attack : {1e-5, 1e-3, .02})
                                for (const double release : {.01, .05, .2, 1.}) {
                                    auto p = base;
                                    p[gb::driveDb] = over - openDb, p[gb::slope] = std::log(swing / steep * 20 / std::numbers::ln10), p[gb::average] = std::log(average);
                                    p[gb::holdFor] = std::log(hold), p[gb::attack] = std::log(attack), p[gb::release] = std::log(release), starts.push_back(p);
                                }
        }
        if (banded) {
            kind = gb::Kind::band, timing = {gb::driveDb, gb::slope, gb::lowCutHz, gb::attack, gb::release};
            shape = {gb::driveDb, gb::lowCutHz, gb::shelfLow, gb::shelfHigh, gb::shelfHz, gb::shelfQ, gb::highCutHz, gb::ceiling, gb::average, gb::slope, gb::softness, gb::attack, gb::release};
            bound(gb::lowCutHz, std::log(100.), std::log(15000.)), bound(gb::ceiling, std::log(1e-7 * loud), std::log(loud)), bound(gb::softness, std::log(1e-4 * swing), std::log(swing));
            base[gb::softness] = std::log(.02 * swing);
            starts.clear();
            for (const double cut : {1000., 2000., 4000., 8000.})
                for (double over = 2; over < 32; over += 4)  // dB of the band over the threshold when it is all there is
                    for (const double average : {1e-3, 5e-3, .02})
                        for (const double quiet : {1e-4, 1e-2})
                            for (const double attack : {1e-6, 1e-3, .01})
                                for (const double release : {1e-3, .02, .1}) {
                                    auto p = base;
                                    p[gb::lowCutHz] = std::log(cut), p[gb::driveDb] = over, p[gb::slope] = std::log(swing / over * 20 / std::numbers::ln10), p[gb::average] = std::log(average);
                                    p[gb::ceiling] = std::log(quiet * loud), p[gb::attack] = std::log(attack), p[gb::release] = std::log(release), starts.push_back(p);
                                }
        }
        starts = bestOf(starts, 0, 3);
        for (auto& p : starts)
            p = fitted(fitted(p, timing, {0}, false, 5), shape, {0}, false, 10);
        base = bestOf(starts, 0, 1)[0];
        base = fitted(base, shape, {0}, true, 20);
        if (kind == gb::Kind::rectifier && photocells.empty() && rms(base, rows[0]) > .3) {  // the diodes may sit behind coupling capacitors small enough to give up their charge
            const auto rectifier = std::exchange(base, flat);
            const double off = rms(rectifier, rows[0]);
            kind = gb::Kind::coupled;
            starts.clear();
            for (double gain = -6; gain <= 18; gain += 6)
                for (const double drop : {.4, 3., 12.})
                    for (const double load : {3., 30.})
                        for (const double leak : {3., 30.})
                            for (const double attack : {1e-5, 1e-3, .03})
                                for (const double release : {.1, .5, 2.}) {
                                    auto p = base;
                                    p[gb::driveDb] = 20 * std::log10((reach + drop) / loud) + gain, p[gb::drop] = drop, p[gb::ceiling] = std::log(8 * (reach + drop)), p[gb::load] = std::log(load);
                                    p[gb::blockHz] = std::log(leak), p[gb::attack] = std::log(attack), p[gb::release] = std::log(release);
                                    starts.push_back(p);
                                }
            auto coupled = shape;
            std::erase(coupled, gb::bias);  // two balanced diodes
            coupled.push_back(gb::load);
            starts = bestOf(starts, 0, 3);
            for (auto& p : starts)
                p = fitted(fitted(p, {gb::driveDb, gb::drop, gb::load, gb::attack, gb::release}, {0}, false, 10), coupled, {0}, false, 10);
            base = fitted(bestOf(starts, 0, 1)[0], coupled, {0}, true, 20);
            log("dynamics: diodes behind coupling capacitors " + std::to_string(rms(base, rows[0])) + " dB rms of gain, a rectifier " + std::to_string(off));
            if (rms(base, rows[0]) < .8 * off)
                shape = coupled;
            else
                kind = gb::Kind::rectifier, base = rectifier;
        }
        if (kind != gb::Kind::gate && !trails && rms(base, rows[0]) > .5) {  // an automatic release: a slow capacitor beside the first
            starts.clear();
            for (const double coupling : {.2, 1., 4.})
                for (const double slow : {.03, .2, 1., 5.})
                    for (const double release : {.02, .1, .5, 2.})
                        starts.push_back(base), starts.back()[gb::coupling] = coupling, starts.back()[gb::memory] = std::log(slow), starts.back()[gb::release] = std::log(release);
            auto two = shape;
            two.insert(two.end(), {gb::coupling, gb::memory});
            starts = bestOf(starts, 0, 3);
            for (auto& p : starts)
                p = fitted(p, two, {0}, false, 15);
            const auto p = fitted(bestOf(starts, 0, 1)[0], two, {0}, true, 20);
            log("dynamics: with a slow capacitor beside the first " + std::to_string(rms(p, rows[0])) + " dB rms of gain, without it " + std::to_string(rms(base, rows[0])));
            if (rms(p, rows[0]) < .7 * rms(base, rows[0]))
                base = p, shape = two, slowBeside = true;
        }
        if (kind == gb::Kind::rectifier && rms(base, rows[0]) > .7 && std::ranges::any_of(parts, [&](const auto& p) { return sidechain(p) && p.type == "bjt"; })) {  // no rectifier: transistors pumping the capacitor may be
            const auto rectifier = std::exchange(base, flat);
            const double off = rms(rectifier, rows[0]);
            kind = gb::Kind::pump;
            base[gb::bias] = 0, base[gb::driveDb] = 0, base[gb::lowCutHz] = base[gb::blockHz] = 0;
            starts.clear();
            // the peaks the control moves at bound what the coupling capacitors swallow: a few percent off, and the pump is many dB off
            double least = loud, most = 0;
            for (size_t k = pitches.size(); k < read.size(); ++k)
                if (const double peak = std::numbers::sqrt2 * std::pow(10., read[k].first / 20); read[k].second > .1 * swing)
                    least = std::min(least, peak), most = std::max(most, peak);
            for (double drop = 1.03 * most; drop > .75 * least; drop /= 1.03)
                for (double slope = .01; slope < 6; slope *= 2)
                    for (const double release : {.1, .5, 2.})
                        for (const auto& [attack, top] : {std::pair{1e-7, 1e4}, std::pair{1e-3, 1.1 * swing}, std::pair{1e-2, 1.1 * swing}, std::pair{1e-2, 2 * swing}, std::pair{.1, 2 * swing}})
                            starts.push_back(base), starts.back()[gb::drop] = drop, starts.back()[gb::slope] = std::log(slope * reach / loud), starts.back()[gb::release] = std::log(release),
                                starts.back()[gb::attack] = std::log(attack), starts.back()[gb::ceiling] = std::log(top);
            const std::vector<gb::Param> pumped{gb::drop, gb::slope, gb::attack, gb::ceiling, gb::release, gb::lowCutHz, gb::blockHz, gb::shelfLow, gb::shelfHigh, gb::shelfHz, gb::shelfQ, gb::highCutHz};
            starts = bestOf(starts, 0, 3);
            for (auto& p : starts)
                p = fitted(p, pumped, {0}, false, 15);
            base = fitted(bestOf(starts, 0, 1)[0], pumped, {0}, true, 20);
            log("dynamics: transistors pumping the capacitor " + std::to_string(rms(base, rows[0])) + " dB rms of gain, a rectifier charging it " + std::to_string(off));
            if (rms(base, rows[0]) < off)
                timing = {gb::drop, gb::slope, gb::attack, gb::release}, shape = pumped, slowBeside = false;
            else
                kind = gb::Kind::rectifier, base = rectifier;
        }
    }
    // a second capacitor behind a resistor (a two-stage release), kept where it takes a fifth of the miss away
    const std::vector<gb::Param> stage{gb::coupling, gb::memory, gb::release};
    const auto twoStage = [&](const gb::Values& p, size_t r) {
        std::vector<gb::Values> starts;
        for (const double seconds : {.05, .3, 2., 10.})
            for (const double coupling : {.3, 1., 4.})
                for (const double release : {0., 1.5})
                    starts.push_back(p), starts.back()[gb::memory] = std::log(seconds), starts.back()[gb::coupling] = coupling, starts.back()[gb::release] += release;
        auto free = timing;
        free.insert(free.end(), {gb::coupling, gb::memory});
        return fitted(fitted(bestOf(starts, r, 1)[0], stage, {r}, false, 10), free, {r}, true, 15);
    };
    // a throw that hands more of the control on shows the detector's knee at a larger scale
    for (size_t r = knobRows; r < rows.size(); ++r)
        if (rows[r].span > 1.5 && rms(base, rows[r]) > 1.3 * rms(base, rows[0]) + .05)
            if (const auto p = fitted(base, shape, {0, r}, true, 25); std::max(rms(p, rows[0]), rms(p, rows[r])) < rms(base, rows[r])) {
                log("dynamics: fitted at " + rows[r].name + " too: " + std::to_string(rms(base, rows[r])) + " -> " + std::to_string(rms(p, rows[r])) + " dB rms of gain there");
                base = p;
            }
    log("dynamics: detector at the defaults " + std::to_string(rms(base, rows[0])) + " dB rms of gain; drive " + std::to_string(base[gb::driveDb]) + " dB, drop " +
        std::to_string(base[gb::drop]) + " V, slope " + std::to_string(std::exp(base[gb::slope])) + " V, averaging " + std::to_string(std::exp(base[gb::average])) + " s, attack " + std::to_string(std::exp(base[gb::attack])) + " s, release " + std::to_string(std::exp(base[gb::release])) + " s, coupling " +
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
            // values that only help together (a release that shares its capacitor with the attack), or an equaliser in the sidechain
            for (const auto& all : {timing, std::vector<gb::Param>{gb::driveDb, gb::shelfLow, gb::shelfHz, gb::shelfQ, gb::shelfHigh}})
                if (error > 1.5 * rms(base, rows[0]) + .1) {
                    const std::array<gb::Values, 2> tried{refit(base, all, at), refit(base, all, at + 1)};
                    if (const double e = std::max(rms(tried[0], rows[at]), rms(tried[1], rows[at + 1])); e < .7 * error)
                        error = e, now = tried, free = all;
                }
            for (const auto p : free) {
                std::vector<std::pair<double, double>> offset;
                for (const size_t e : {size_t{0}, size_t{1}})
                    offset.emplace_back(c.fraction(rows[at + e].position[q]), now[e][p] - base[p]);
                double off = 0;
                const double middle = c.fraction(c.defaultPosition);
                curves.push_back({p, q, {}, knobLaw(offset, middle, &off, p == gb::slope)});
                if (off > .05 * std::max(std::abs(offset[0].second), std::abs(offset[1].second)))  // both ends to one side: straight lines from the default
                    for (int i = 0; i <= 32; ++i) {
                        const double f = i / 32.;
                        const auto& [to, value] = offset[f > middle];
                        curves.back().values.push_back(value * std::clamp((f - middle) / (to - middle), 0., 1.));
                    }
                for (const size_t e : {size_t{0}, size_t{1}})
                    offsets[at + e][p] = curves.back().values.empty() ? curves.back().law.at(offset[e].first, middle) : offset[e].second;
            }
            std::string names;
            for (const auto p : free)
                names += " " + nameOf(p) + " " + std::to_string(now[0][p] - base[p]) + "/" + std::to_string(now[1][p] - base[p]);
            log("dynamics: " + c.name + " moves" + (names.empty() ? " nothing" : names) + ": " + std::to_string(before) + " -> " + std::to_string(error) + " dB rms of gain");
        }
    }
    // the shape once more over the drawn throw's rows together, each at its laws
    if (knobRows > 1) {
        std::vector<size_t> knobbed(knobRows);
        std::iota(knobbed.begin(), knobbed.end(), size_t{0});
        base = fitted(base, shape, knobbed, true, 8);
    }
    // each switch throw: its own four values
    auto extended = timing;
    extended.insert(extended.end(), {gb::softness, kind == gb::Kind::logarithmic || gates || banded ? gb::average : gb::ceiling, gb::lowCutHz});
    if (kind == gb::Kind::rectifier)
        extended.push_back(gb::bias);
    extended.push_back(gb::coupling);
    if (kind == gb::Kind::coupled)
        extended.push_back(gb::load);
    if (!trails)
        extended.push_back(gb::memory);
    if (gates)  // an expander's throw
        extended.push_back(gb::slope);
    for (size_t r = knobRows; r < rows.size() && !cancel; ++r) {
        if (rows[r].span == 0)
            continue;
        const double enough = std::max(1.3 * rms(base, rows[0]) + .05, .3);
        auto p = base;
        for (size_t before = knobRows; before < r; ++before) {  // the same circuit as an earlier throw, or close to it
            auto same = base;
            for (const auto f : extended)
                same[f] += offsets[before][f];
            if (rms(same, rows[r]) < rms(p, rows[r]))
                p = same;
        }
        if (rms(p, rows[r]) > enough)  // another capacitor: its charge, its release and what the coupling capacitors bring move together
            for (const double times : {-2.2, -1.1, 1.1, 2.2}) {
                auto other = base;
                other[gb::attack] += times, other[gb::release] += times, other[gb::load] += times;
                if (rms(other, rows[r]) < rms(p, rows[r]))
                    p = other;
            }
        const auto from = p;
        for (const auto f : {gb::release, gb::driveDb, gb::drop, gb::attack})  // most throws move one value, or none
            if (rms(p, rows[r]) > enough && std::ranges::find(timing, f) != timing.end())
                if (const auto one = refit(from, {f}, r); rms(one, rows[r]) < rms(p, rows[r]))
                    p = one;
        if (rms(p, rows[r]) > enough) {
            std::vector<gb::Values> starts{p};
            for (const double gain : {-6., 0., 6.})
                for (const double second : {-1., -.3, 0., .3, 1.})
                    for (const double release : {-3., -1.5, 0., 1.})
                        for (const double cut : {0., 3.}) {  // a sidechain's high-pass throw
                            starts.push_back(base);
                            starts.back()[gb::driveDb] += gain, starts.back()[timing[1]] += second, starts.back()[gb::release] += release, starts.back()[gb::lowCutHz] += cut;
                        }
            for (size_t i = 0, count = gates ? starts.size() : 0; i < count; ++i)  // an expander's
                starts.push_back(starts[i]), starts.back()[gb::slope] -= 3;
            for (auto to : bestOf(starts, r, 2)) {
                to = fitted(fitted(to, timing, {r}, false, 8), timing, {r}, true, 10);
                if (rms(to, rows[r]) > 1.2 * rms(base, rows[0]) + .05)  // a throw may move the filter, the rectifier's knee and the second capacitor too
                    to = fitted(to, extended, {r}, true, 20);
                if (rms(to, rows[r]) < rms(p, rows[r]))
                    p = to;
                if (rms(p, rows[r]) <= enough)
                    break;
            }
            if (rms(p, rows[r]) > enough && !trails && !slowBeside)
                if (const auto two = twoStage(p, r); rms(two, rows[r]) < .8 * rms(p, rows[r]))
                    p = two;
        }
        for (const auto f : extended)
            offsets[r][f] = p[f] - base[f];
    }
    for (size_t q = knobs; q < controls.size(); ++q)
        for (const auto f : extended) {
            DynamicsLight::Curve curve{f, q, std::vector<double>(static_cast<size_t>(controls[q].throws)), {}};
            for (size_t r = knobRows; r < rows.size(); ++r)
                if (rows[r].position[q] != drawn[q])
                    curve.values[static_cast<size_t>(std::lround(rows[r].position[q] * (controls[q].throws - 1)))] = offsets[r][f];
            if (std::ranges::any_of(curve.values, [](double v) { return v != 0; }))
                curves.push_back(std::move(curve));
        }
    for (size_t r = knobRows; r < rows.size(); ++r)
        if (rows[r].span != 1)
            for (size_t q = knobs; q < controls.size(); ++q)
                if (rows[r].position[q] != drawn[q]) {
                    auto curve = std::ranges::find_if(curves, [&](const auto& c) { return c.parameter == gb::span && c.control == q; });
                    if (curve == curves.end())
                        curve = curves.insert(curves.end(), {gb::span, q, std::vector<double>(static_cast<size_t>(controls[q].throws)), {}});
                    curve->values[static_cast<size_t>(std::lround(rows[r].position[q] * (controls[q].throws - 1)))] = std::log(rows[r].span + 1e-30);
                }
    if (cancel)
        return result.outcome = Result::Outcome::cancelled, result;
    if (asSecond) {  // its knobs' levels are the first one's too, both hear the element's output
        *asSecond = {{kind, base, curves, gates ? direction : 0}, controls, openSensed[0], {}, 0};
        for (const auto& row : rows)
            for (const float v : row.control)
                asSecond->far = std::max(asSecond->far, gates ? direction * (restVolts - v) : direction * (v - row.rest));
        const auto rests = gates ? rendered(places, std::vector<float>(256), atControl) : std::vector<std::vector<float>>{};
        for (size_t i = 1; i < rests.size();) {
            const size_t q = owner[i];
            std::vector<std::pair<double, double>> offset;
            for (; i < places.size() && owner[i] == q; ++i)
                offset.emplace_back(controls[q].fraction(places[i][q]), rests[i][0] - rests[0][0]);
            if (std::ranges::all_of(offset, [](const auto& o) { return std::abs(o.second) < 1e-4; }))
                continue;
            auto& curve = asSecond->side.curves.emplace_back(DynamicsLight::Curve{gb::rest, q, {}, {}});
            if (controls[q].throws)
                for (const auto& [_, volts] : offset)
                    curve.values.push_back(volts);
            else
                curve.law = knobLaw(offset, controls[q].fraction(controls[q].defaultPosition));
        }
        for (size_t i = 1; i < places.size(); ++i)
            if (const size_t q = owner[i]; controls[q].throws) {
                if (asSecond->throws.empty() || asSecond->throws.back().control != q)
                    asSecond->throws.push_back({gb::driveDb, q, {}, {}});
                asSecond->throws.back().values.push_back(controls[q].name == bypassSwitch ? 0 : decibels(openSensed[i] / openSensed[0]));
            }
        return result.outcome = Result::Outcome::ok, result;
    }

    // the rest volts each control leaves, and each knob's level at the open cut's sense and output: six points over the travel
    report("fitting the audio path", .85);
    // a row has its own rest; of the others both ends of a knob, and its middle only where they differ
    std::vector<double> rests(places.size(), NAN);
    const auto restAt = [&](const std::vector<size_t>& which) {
        std::vector<std::vector<double>> wanted;
        for (const size_t i : which)
            wanted.push_back(places[i]);
        const auto y = rendered(wanted, std::vector<float>(256), atControl);
        for (size_t i = 0; i < y.size(); ++i)
            rests[which[i]] = y[i][0];
        return y.size() == wanted.size();
    };
    std::vector<size_t> ends, middles;
    for (size_t i = 0; i < places.size(); ++i) {
        if (const auto row = std::ranges::find(rows, places[i], &Row::position); row != rows.end())
            rests[i] = row->rest;
        else if (controls[owner[i]].throws || places[i][owner[i]] == 0 || places[i][owner[i]] == 1)
            ends.push_back(i);
    }
    if (!restAt(ends))
        return fail("the control did not render places rest");
    for (size_t i = 1; i < places.size(); ++i)
        if (std::isnan(rests[i])) {
            const auto from = static_cast<size_t>(std::ranges::find(owner.begin() + 1, owner.end(), owner[i]) - owner.begin());
            if (std::max(std::abs(rests[from] - rests[0]), std::abs(rests[from + travel.size() - 1] - rests[0])) > 1e-4)
                middles.push_back(i);
            else
                rests[i] = rests[0];
        }
    if (!restAt(middles))
        return fail("the control did not render places rest");
    Vec preOffset(places.size()), makeupDb(places.size()), dryDb(places.size());
    double dry = 0;  // the dry input's sign
    if (blend) {  // its level over the mix knob's travel, and over the other controls' with the mix knob at its dry end
        size_t dryest = 0;
        for (size_t i = 0; i < places.size(); ++i)
            dryest = owner[i] == *blend && std::abs(dryPart[i]) > std::abs(dryPart[dryest]) ? i : dryest;
        auto dryPlaces = places;
        for (auto& place : dryPlaces)
            place[*blend] = places[dryest][*blend];
        auto level = levelsAt(dryPlaces, [&](const Doc& d) { return cutAt(d, shut); });
        const auto open = levelsAt(dryPlaces, openCut);
        if (level.empty() || open.empty())
            return fail("the dry path did not render");
        for (size_t i = 0; i < level.size(); ++i)  // a dry knob of its own leaves the wet in
            level[i] = (level[i] - through * open[i]) / (1. - through);
        for (size_t i = 0; i < places.size(); ++i)
            dryDb[i] = i && owner[i] != *blend ? decibels(level[i] / level[0]) : std::max(decibels(dryPart[i] / dryPart[dryest]), -80.);
        base[gb::dryDb] = decibels(dryPart[dryest] * dryScale) + dryDb[0];
        for (size_t i = 1; i < places.size(); ++i)
            dryDb[i] += owner[i] == *blend ? 0 : dryDb[0];
        dry = (dryPart[dryest] * dryScale).real() < 0 ? -1 : 1;
    }
    // the tone knobs behind the element: what the ends of each control's travel do to a chord beyond their level at 1 kHz, as shelves on one corner
    std::vector<std::array<double, 3>> tone(places.size());  // under the corner, over it, at 1 kHz
    {
        Vec bands;
        for (double hz = 40; hz < 13000; hz *= std::sqrt(2.))
            bands.push_back(std::round(hz));
        bands.push_back(1000);
        std::vector<float> chord(static_cast<size_t>(2 * rate));
        for (size_t i = 0; i < chord.size(); ++i)
            for (size_t b = 0; b < bands.size(); ++b)
                chord[i] += static_cast<float>(.002 * std::sin(2 * std::numbers::pi * (bands[b] * static_cast<double>(i) / rate + .37 * static_cast<double>(b * b))));
        std::vector<Vec> shape(places.size());
        const auto listen = [&](const std::vector<size_t>& which) {  // dB per band against the drawn knobs, over the same at 1 kHz
            std::vector<std::vector<double>> at{drawn};
            for (const size_t i : which)
                at.push_back(places[i]);
            const auto y = rendered(at, chord, openCut);
            std::vector<Vec> db;
            for (const auto& wave : y) {
                auto& levels = db.emplace_back();
                for (const double hz : bands) {
                    std::complex<double> sum;
                    for (size_t i = static_cast<size_t>(rate); i < wave.size(); ++i)
                        sum += static_cast<double>(wave[i]) * std::polar(1., -2 * std::numbers::pi * hz * static_cast<double>(i) / rate);
                    levels.push_back(decibels(sum));
                }
            }
            for (size_t k = 0; k < which.size() && y.size() == at.size(); ++k)
                for (size_t b = 0; b < bands.size(); ++b)
                    shape[which[k]].push_back(db[k + 1][b] - db[0][b] - db[k + 1].back() + db[0].back());
            return y.size() == at.size();
        };
        const auto bends = [&](size_t i) { return !shape[i].empty() && std::ranges::any_of(shape[i], [](double db) { return std::abs(db) > 1; }); };
        std::vector<size_t> ends, middles, toned;
        for (size_t i = 1; i < places.size(); ++i) {
            const auto& c = controls[owner[i]];
            const bool bypassed = c.name == bypassSwitch && std::lround(places[i][owner[i]] * (c.throws - 1)) == bypassThrow;
            if (!bypassed && owner[i] != blend && std::ranges::find(moved, owner[i]) == moved.end() && std::abs(openOut[i] / openOut[0]) > 1e-3 &&
                (c.throws || places[i][owner[i]] == 0 || places[i][owner[i]] == 1))
                ends.push_back(i);
        }
        if (!ends.empty() && !listen(ends))
            return fail("the tone knobs did not render");
        for (size_t i = 1; i < places.size(); ++i)
            if (shape[i].empty() && !controls[owner[i]].throws && std::ranges::any_of(ends, [&](size_t e) { return owner[e] == owner[i] && bends(e); }))
                middles.push_back(i);
        if (!middles.empty() && !listen(middles))
            return fail("the tone knobs did not render");
        for (size_t i = 1; i < places.size(); ++i)
            if (std::ranges::any_of(ends, [&](size_t e) { return owner[e] == owner[i] && bends(e); }) && !shape[i].empty())
                toned.push_back(i);
        if (!toned.empty()) {
            const auto shelf = [](double low, double high, double corner, double hz) {
                const std::complex<double> s(0, hz / std::exp(corner));
                return decibels((std::pow(10., low / 20) + std::pow(10., high / 20) * s) / (1. + s));
            };
            double least = INFINITY;
            Vec best;
            for (const double hz : {200., 700., 2500.}) {
                Vec start(1 + 2 * toned.size()), from(start.size(), -40.), to(start.size(), 40.);
                start[0] = std::log(hz), from[0] = std::log(30.), to[0] = std::log(15000.);
                double loss = 0;
                const auto w = leastSquares([&](const Vec& v, Vec& r) {
                    for (size_t k = 0; k < toned.size(); ++k) {
                        const double low = v[1 + 2 * k], high = v[2 + 2 * k], middle = shelf(low, high, v[0], 1000);
                        for (size_t b = 0; b < bands.size(); ++b)
                            r.push_back(shelf(low, high, v[0], bands[b]) - middle - shape[toned[k]][b]);
                        r.push_back(.01 * (low + high));  // both alike is only a level
                    }
                }, start, from, to, 60, threads, cancel, &loss);
                if (loss < least)
                    least = loss, best = w;
            }
            if (best.empty())  // cancelled
                return fail("the tone knobs did not fit");
            base[gb::toneHz] = best[0];
            for (size_t k = 0; k < toned.size(); ++k)
                tone[toned[k]] = {best[1 + 2 * k], best[2 + 2 * k], shelf(best[1 + 2 * k], best[2 + 2 * k], best[0], 1000)};
            log("dynamics: tone at " + std::to_string(toned.size()) + " places as shelves on " + std::to_string(std::exp(best[0])) + " Hz, " +
                std::to_string(std::sqrt(least / static_cast<double>(toned.size() * bands.size()))) + " dB rms off");
        }
    }
    for (size_t i = 1; i < places.size();) {
        const size_t q = owner[i];
        const auto& c = controls[q];
        std::array<std::vector<std::pair<double, double>>, 6> offset;  // before the element, behind it, the rest volts, the dry input, the tone
        for (; i < places.size() && owner[i] == q; ++i) {
            const bool turns = std::ranges::find(moved, q) == moved.end();  // a knob of the detector's turns no level
            if (c.name == bypassSwitch && std::lround(places[i][q] * (c.throws - 1)) == bypassThrow) {
                for (auto& o : offset)
                    o.emplace_back(places[i][q], 0);
                continue;
            }
            const double f = c.fraction(places[i][q]), before = turns ? decibels(openSensed[i] / openSensed[0]) : 0;
            preOffset[i] = before, makeupDb[i] = turns ? std::max(decibels(openOut[i] / openOut[0]) - before, -80.) : 0;
            offset[0].emplace_back(f, before), offset[1].emplace_back(f, makeupDb[i] - tone[i][2]), offset[2].emplace_back(f, rests[i] - rests[0]), offset[3].emplace_back(f, blend ? dryDb[i] - dryDb[0] : 0);
            offset[4].emplace_back(f, tone[i][0]), offset[5].emplace_back(f, tone[i][1]);
        }
        for (size_t part = 0; part < offset.size(); ++part) {
            const auto parameter = std::array{gb::preDb, gb::makeupDb, gb::rest, gb::dryDb, gb::toneLow, gb::toneHigh}[part];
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
            if (best.empty())  // cancelled
                return least;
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
        if (std::isinf(before) || std::isinf(after))
            return fail("the path did not fit");
        log("dynamics: the path to the sense " + std::to_string(before) + " dB rms off, from there to the output " + std::to_string(after));
    }

    // the output stage, before or behind the make-up knobs: Full's waveform on a tone's steps and the loudest pool piece, from what its gain
    // element hands on. The open cut would overdrive the stage as no reduced signal does, and the knee it asks for distorts at every level.
    bool clipFirst = false;
    int clipOrder = 0, clipGrid = 0, inputOrder = 0;
    enum class Place { element, knob, behind };  // the clip in front of the element, in front of the knob that sets its level, or behind the element
    auto inputPlace = Place::element;
    double gridSwing = 0;  // of a valve, volts per unit in front of it
    {
        std::vector<float> x;
        for (const auto& [db, hz] : {std::pair{-6., 100.}, {-24., 1000.}, {-12., 1000.}, {-6., 1000.}, {0., 1000.}, {6., 1000.}, {6., 100.}})  // a low note from rest first
            for (const float v : tones({{std::pow(10., db / 20), hz}}, rate / 5))
                x.push_back(v);
        size_t loudest = 0;
        const auto piece = static_cast<size_t>(pool.length);
        const auto power = [&](size_t i) { return meanSquare(pool.input.data() + i * piece, pool.length); };
        for (size_t i = 1; i < static_cast<size_t>(pool.pieces()); ++i)
            loudest = power(i) > power(loudest) ? i : loudest;
        x.insert(x.end(), pool.input.begin() + static_cast<std::ptrdiff_t>(loudest * piece), pool.input.begin() + static_cast<std::ptrdiff_t>((loudest + 1) * piece));
        // the drawn knobs, the top of each knob or switch that raises the level, all of those together, the bottom of the detector's
        std::vector<std::vector<double>> tops{drawn, drawn};
        Vec makeups{1, 1}, pres{1, 1};
        for (size_t i = 1; i < places.size(); ++i) {
            const size_t q = owner[i];
            if (places[i][q] == 1 && std::max(preOffset[i], makeupDb[i]) > .5) {
                tops.push_back(places[i]), makeups.push_back(std::pow(10., makeupDb[i] / 20)), pres.push_back(std::pow(10., preOffset[i] / 20));
                tops[1][q] = 1, makeups[1] *= makeups.back(), pres[1] *= pres.back();
            } else if (!controls[q].throws && places[i][q] == 0 && std::ranges::find(moved, q) != moved.end()) {
                tops.push_back(places[i]), makeups.push_back(1), pres.push_back(1);
            }
        }
        if (const auto off = std::ranges::find(rows, 0., &Row::span); off != rows.end())  // the sidechain switched off, not one that hears another input
            if (const auto i = static_cast<size_t>(std::ranges::find(places, off->position) - places.begin()); std::abs(openOut[i]) > .1 * std::abs(openOut[0]))
                tops.push_back(places[i]), makeups.push_back(std::pow(10., makeupDb[i] / 20)), pres.push_back(std::pow(10., preOffset[i] / 20));
        for (size_t m = 0; m < moved.size(); ++m) {  // where the element takes least, so the output is loudest
            const size_t q = moved[m], r = depth(1 + 2 * m) < depth(2 + 2 * m) ? 1 + 2 * m : 2 + 2 * m;
            tops[1][q] = positions[r][q] < drawn[q] ? 0 : 1;
            for (size_t i = 1; i < places.size(); ++i)
                if (owner[i] == q && places[i][q] == tops[1][q])
                    makeups[1] *= std::pow(10., makeupDb[i] / 20), pres[1] *= std::pow(10., preOffset[i] / 20);
        }
        const auto y = rendered(tops, x, [](const Doc& d) { return d; }), sensed = rendered(tops, x, atSense), volts = rendered(tops, x, atControl);
        if (y.empty() || sensed.empty() || volts.empty())
            return fail("the output stage did not render");
        std::vector<Vec> fronts(tops.size()), shares(tops.size()), axes(tops.size());  // what the element hands on, its attenuation, the control on it
        const double mix = -std::expm1(-1 / (rate * std::exp(base[gb::memory])));
        for (size_t t = 0; t < tops.size(); ++t) {
            auto lit = photocells;
            double slow = volts[t][0];
            for (size_t i = 0; i < x.size(); ++i) {
                slow += mix * (volts[t][i] - slow);
                const double pin = volts[t][i] + base[gb::share] * (slow - volts[t][i]);
                axes[t].push_back(lit.empty() ? pin : gb::light(lit, pin));
                const auto [attenuation, share] = cells[0].at(axes[t].back());
                fronts[t].push_back((sensed[t][i] - sensed[t][0]) / share), shares[t].push_back(attenuation);
            }
        }
        const auto through = [](const std::array<double, 5>& weights, Vec& v) {
            const auto c = gb::analog(weights, rate);
            double z1 = 0, z2 = 0;
            for (auto& sample : v) {
                const double in = sample;
                sample = c[0] * in + z1, z1 = c[1] * in - c[3] * sample + z2, z2 = c[2] * in - c[4] * sample;
            }
        };
        // the element's own input: what it hands on times its attenuation, from the path in front of it
        {
            std::vector<Vec> ahead(tops.size(), Vec(x.begin(), x.end()));
            for (auto& wave : ahead)
                through(pre, wave);
            const auto offInput = [&](Place place, int knee, const Vec& ceilings, Vec& residual) {
                const gb::OutputClip clip{std::exp(ceilings[0]), std::exp(ceilings[1]), knee};
                for (size_t t = 0; t < tops.size(); ++t) {
                    double energy = 1e-20;
                    for (const double v : fronts[t])
                        energy += v * v / stride;
                    // each 10 ms at its own best gain: the clip only answers for the distortion. A valve's bend is its level too
                    for (size_t from = 0; from < x.size(); from += rate / 100) {
                        const size_t to = std::min<size_t>(from + rate / 100, x.size());
                        const size_t begin = residual.size();
                        double cc = 1e-20, cf = 0;
                        for (size_t i = from; i < to; i += stride) {
                            const double in = place == Place::knob ? pres[t] * clip(ahead[t][i]) : place == Place::element ? clip(ahead[t][i] * pres[t]) : ahead[t][i] * pres[t];
                            const double handed = in / shares[t][i] * (gridSwing > 0 ? cells[0].bend(axes[t][i], gridSwing * in) : 1), c = place == Place::behind ? clip(handed) : handed;
                            cc += c * c, cf += c * fronts[t][i], residual.push_back(c);
                        }
                        for (size_t i = from, at = begin; i < to; i += stride, ++at)
                            residual[at] = ((valve ? 1 : cf / cc) * residual[at] - fronts[t][i]) / std::sqrt(energy);
                    }
                }
            };
            const auto lossAt = [&](Place place, int knee, const Vec& ceilings) {
                Vec residual;
                offInput(place, knee, ceilings, residual);
                return std::inner_product(residual.begin(), residual.end(), residual.begin(), 0.);
            };
            const double linear = lossAt(Place::element, 1, {20, 20});
            const auto swung = [&](Place place, int knee, const Vec& ceilings, double step) {  // the audio on the grids, no larger than the control
                double best = gridSwing, top = 0, loss = lossAt(place, knee, ceilings);
                for (size_t t = 0; t < tops.size(); ++t)
                    for (const double v : ahead[t])
                        top = std::max(top, std::abs(v) * pres[t]);
                for (double volts = 1e-4 * swing / top; volts < swing / top; volts *= step) {
                    gridSwing = volts;
                    if (const double now = lossAt(place, knee, ceilings); now < loss)
                        loss = now, best = volts;
                }
                gridSwing = best;
                return loss;
            };
            const double unclipped = valve ? swung(Place::element, 1, {20, 20}, 1.1) : linear;
            if (valve)
                log("dynamics: the valves' grids swing " + std::to_string(gridSwing) + " V per unit in front of them: " + std::to_string(10 * std::log10(linear / static_cast<double>(tops.size()))) + " -> " +
                    std::to_string(10 * std::log10(unclipped / static_cast<double>(tops.size()))) + " dB under what Full's hand on");
            double least = .8 * unclipped, clipSwing = 0;
            const double swings = gridSwing;
            for (const auto place : {Place::element, Place::knob, Place::behind})
                for (const int knee : {1, 2, 4}) {
                    if (unclipped < 1e-6 * static_cast<double>(tops.size()))
                        break;
                    gridSwing = swings;
                    double top = 0;
                    for (size_t t = 0; t < tops.size(); ++t)
                        for (size_t i = 0; i < x.size(); ++i)
                            top = std::max(top, std::abs(ahead[t][i]) * (place == Place::knob ? 1 : pres[t]) / (place == Place::behind ? shares[t][i] : 1));
                    std::pair<double, double> start{INFINITY, 0};
                    for (double down = 0; down < 60; down += 3)
                        start = std::min(start, {lossAt(place, knee, Vec(2, std::log(top) - down / 20 * std::numbers::ln10)), std::log(top) - down / 20 * std::numbers::ln10});
                    double loss = 0;
                    Vec v(2, start.second);
                    for (int round = 0; round < (valve ? 2 : 1); ++round) {  // a clip changes how far the grids seem to swing
                        v = leastSquares([&](const Vec& w, Vec& residual) { offInput(place, knee, w, residual); }, v, Vec(2, start.second - 4), Vec(2, start.second + 4), 25, threads, cancel, &loss);
                        if (valve)
                            loss = swung(place, knee, v, 1.3);
                    }
                    if (loss < least)
                        least = loss, inputOrder = knee, inputPlace = place, clipSwing = gridSwing, base[gb::inputUp] = v[0], base[gb::inputDown] = v[1];
                }
            gridSwing = inputOrder ? clipSwing : swings;
            log("dynamics: the element's input, the difference under what Full's hands on " + std::to_string(10 * std::log10(unclipped / static_cast<double>(tops.size()))) + " dB unclipped, " +
                (inputOrder ? std::to_string(10 * std::log10(least / static_cast<double>(tops.size()))) + " dB " + (inputPlace == Place::knob ? "in front of the level knob" : inputPlace == Place::element ? "in front of the element" : "behind the element") + ", grids swinging " + std::to_string(gridSwing) + ", knee " + std::to_string(inputOrder) + ", ceilings " +
                                  std::to_string(std::exp(base[gb::inputUp])) + " and " + std::to_string(std::exp(base[gb::inputDown]))
                            : "left linear"));
        }
        struct Shape {
            bool before;
            int order, grid;
        };
        const auto off = [&](const Shape& form, const gb::Values& p, Vec& residual) {
            Vec wave(x.size());
            for (size_t t = 0; t < tops.size(); ++t) {
                gb::OutputStage stage;
                stage.set(p, form.order, form.grid, rate);
                for (size_t i = 0; i < wave.size(); ++i)
                    wave[i] = form.before ? makeups[t] * stage(fronts[t][i]) : stage(makeups[t] * fronts[t][i]);
                through(rumble, wave), through(post, wave);
                const double scale = 1 / std::sqrt(meanSquare(y[t].data(), static_cast<int>(y[t].size())) * static_cast<double>(wave.size() / stride) + 1e-20);
                for (size_t i = 0; i < wave.size(); i += stride)
                    residual.push_back((wave[i] - static_cast<double>(y[t][i])) * scale);
            }
        };
        const auto lossOf = [&](const Shape& form, const gb::Values& p) {
            Vec residual;
            off(form, p, residual);
            return std::inner_product(residual.begin(), residual.end(), residual.begin(), 0.);
        };
        const double linear = lossOf({false, 0, 0}, base);
        double peak = 0;
        for (size_t t = 0; t < tops.size(); ++t)
            for (const double v : fronts[t])
                peak = std::max(peak, std::abs(v) * makeups[t]);
        // the place and the knee with one ceiling for both sides, then all of the stage's values without a grid and with one on either side
        std::vector<std::pair<Shape, double>> tries;
        for (const bool before : {false, true})
            for (const int knee : {1, 2, 4})
                for (double down = 0; down < 48; down += 2)
                    tries.push_back({{before, knee, 0}, std::log(peak) - down / 20 * std::numbers::ln10});
        Vec losses(tries.size());
        const auto ceilings = [&](gb::Values p, double volts) { return p[gb::clipUp] = p[gb::clipDown] = p[gb::gridVolts] = volts, p; };
        parallel(threads, tries.size(), &cancel, [&](size_t, size_t i) { return losses[i] = lossOf(tries[i].first, ceilings(base, tries[i].second)), true; });
        double least = .8 * linear;
        constexpr size_t ceilingsTried = 24;  // per place and knee; a grid's shift changes which knee is best, so each gets its own fit
        for (size_t block = 0; block < tries.size(); block += ceilingsTried) {
            const auto group = losses.begin() + static_cast<std::ptrdiff_t>(block);
            const auto start = static_cast<size_t>(std::min_element(group, group + ceilingsTried) - losses.begin());
            if (losses[start] >= linear)
                continue;
            for (const int grid : {0, -1, 1}) {
                auto p = ceilings(base, tries[start].second);
                p[gb::gridCharge] = std::log(.005), p[gb::gridRelease] = std::log(.03);
                auto form = tries[start].first;
                form.grid = grid;
                std::vector<gb::Param> free{gb::clipUp, gb::clipDown};
                if (grid)
                    free.insert(free.end(), {gb::gridVolts, gb::gridCharge, gb::gridRelease});
                const auto with = [&](const Vec& v) {
                    auto q = p;
                    for (size_t i = 0; i < free.size(); ++i)
                        q[free[i]] = v[i];
                    return q;
                };
                Vec from, bottom, top;
                for (const auto f : free) {
                    const bool volts = f == gb::clipUp || f == gb::clipDown || f == gb::gridVolts;
                    from.push_back(p[f]), bottom.push_back(volts ? p[f] - 4 : std::log(f == gb::gridCharge ? 1e-4 : 1e-3)), top.push_back(volts ? p[f] + 4 : std::log(f == gb::gridCharge ? 10. : 3.));
                }
                double loss = 0;
                const auto v = leastSquares([&](const Vec& w, Vec& residual) { off(form, with(w), residual); }, from, bottom, top, 25, threads, cancel, &loss);
                if (loss < (grid ? .9 : 1) * least)
                    least = loss, clipOrder = form.order, clipFirst = form.before, clipGrid = grid, base = with(v);
            }
        }
        const auto under = [](double loss, size_t takes) { return std::to_string(10 * std::log10(loss / static_cast<double>(takes) + 1e-20)); };
        log("dynamics: output stage, the difference under Full's output " + under(linear, tops.size()) + " dB unclipped, " +
            (clipOrder ? under(least, tops.size()) + " dB clipping " + (clipFirst ? "before" : "behind") + " the make-up, knee " + std::to_string(clipOrder) + ", ceilings " +
                             std::to_string(std::exp(base[gb::clipUp])) + " and " + std::to_string(std::exp(base[gb::clipDown])) + ", grid " + std::to_string(clipGrid) + " over " +
                             std::to_string(std::exp(base[gb::gridVolts])) + " charging in " + std::to_string(std::exp(base[gb::gridCharge])) + " s, back in " +
                             std::to_string(std::exp(base[gb::gridRelease])) + " s"
                       : "left linear"));
    }

    // the Lite
    std::ostringstream s;
    s.precision(10);
    const auto list = [&](const auto& v) {
        for (size_t i = 0; i < v.size(); ++i)
            s << (i ? ", " : "") << v[i];
        s << "]";
    };
    wdf::json::Value shipped;
    std::string unread;
    wdf::json::Value::parse(shippedLite(given), shipped, unread);
    s << R"({"format": "livewdf-dynamics-light", "fit_warped": false, "version": )" << (kind == gb::Kind::gate || (second && second->side.kind == gb::Kind::gate) ? 3 : 2) << R"(, "device": ")" << document.name << R"(", "sample_rate": 48000, "whole": {"direction": )" << direction
      << R"(, "clip_before_makeup": )" << (clipFirst ? "true" : "false") << R"(, "clip_order": )" << clipOrder << R"(, "clip_grid": )" << clipGrid << R"(, "input_clip_order": )" << inputOrder << R"(, "input_clip_before_level": )" << (inputPlace == Place::knob ? "true" : "false") << R"(, "input_clip_behind_element": )" << (inputPlace == Place::behind ? "true" : "false");
    if (const auto& moves = shipped["whole"]["tick_moves"]; moves.isNumber())
        s << R"(, "tick_moves": )" << moves.asDouble();
    s << R"(, "valve": )" << gridSwing << R"(, "dry": )" << dry << R"(, "controls": [)";
    auto shown = controls;
    if (second)
        for (const auto& c : second->controls)
            if (std::ranges::find(shown, c.name, &DynamicsLight::Control::name) == shown.end())
                shown.push_back(c);
    for (size_t q = 0; q < shown.size(); ++q)
        s << (q ? ", " : "") << R"({"name": ")" << shown[q].name << R"(", "throws": )" << shown[q].throws << R"(, "default": )" << shown[q].defaultPosition
          << R"(, "taper": ")" << shown[q].taper << R"(", "taper_mid": )" << shown[q].taperMid << "}";
    s << "]";
    if (!bypassSwitch.empty())
        s << R"(, "bypass": {"switch": ")" << bypassSwitch << R"(", "throws": )" << std::ranges::find(controls, bypassSwitch, &DynamicsLight::Control::name)->throws << R"(, "throw": )"
          << bypassThrow << R"(, "gain": )" << bypassGain << "}";
    s << R"(, "pre": [)", list(pre), s << R"(, "low": [)", list(rumble), s << R"(, "post": [)", list(post), s << R"(, "photocells": [)";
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
            s << (t ? ", " : ""), writeCell(cells[row == rows.end() ? 0 : row->cell]);
        }
    }
    const auto writeParameters = [&](const DynamicsLight::Sidechain& side, const std::vector<DynamicsLight::Control>& own, bool path) {
        if (side.direction != 0)
            s << R"("direction": )" << side.direction << ", ";
        s << R"("detector": ")" << gb::kinds[static_cast<size_t>(side.kind)] << R"(", "parameters": {)";
        bool comma = false;
        for (size_t p = 0; p < gb::count; ++p) {
            const bool logarithmic = side.kind == gb::Kind::logarithmic || side.kind == gb::Kind::gate || side.kind == gb::Kind::band;
            if (((p == gb::clipUp || p == gb::clipDown) && !clipOrder) || (p >= gb::gridVolts && p <= gb::gridRelease && !clipGrid) || ((p == gb::inputUp || p == gb::inputDown) && !inputOrder) ||
                (p == gb::average && !logarithmic) || (p == gb::slope && !logarithmic && side.kind != gb::Kind::pump) || (p == gb::load && side.kind != gb::Kind::coupled) || (p == gb::holdFor && side.kind != gb::Kind::gate) ||
                (p == gb::dryDb && !blend) || (!path && (p == gb::preDb || p == gb::makeupDb || (p == gb::rest && side.direction == 0) || (p >= gb::dryDb && p != gb::load && p != gb::span))))
                continue;
            s << (std::exchange(comma, true) ? ", " : "") << '"' << gb::names[p] << R"(": {"base": )" << side.base[p];
            for (const bool law : {true, false}) {
                s << (law ? R"(, "laws": {)" : R"(, "curves": {)");
                bool more = false;
                for (const auto& c : side.curves)
                    if (c.parameter == p && c.values.empty() == law) {
                        s << (std::exchange(more, true) ? ", " : "") << '"' << own[c.control].name << R"(": [)";
                        law ? list(std::array{c.law.scale, c.law.end, c.law.load}) : list(c.values);
                    }
                s << "}";
            }
            s << "}";
        }
        s << "}";
    };
    s << "], ", writeParameters({kind, base, curves}, controls, true);
    if (second) {  // it hears its own net: the element's output times the level between the two, and what each throw does to that
        auto side = second->side;
        const auto between = second->sensed / openSensed[0];
        side.base[gb::driveDb] += decibels(between), side.base[gb::bias] *= between.real() < 0 ? -1 : 1;
        for (auto ahead : second->throws) {
            const auto mine = static_cast<size_t>(std::ranges::find(controls, second->controls[ahead.control].name, &DynamicsLight::Control::name) - controls.begin());
            const auto same = std::ranges::find_if(side.curves, [&](const auto& c) { return c.parameter == gb::driveDb && c.control == ahead.control; });
            for (size_t t = 0; t < ahead.values.size(); ++t) {
                if (mine < controls.size() && controls[mine].name != bypassSwitch) {
                    const auto place = static_cast<size_t>(std::ranges::find(places.begin() + 1, places.end(), turned(mine, static_cast<double>(t) / static_cast<double>(ahead.values.size() - 1))) - places.begin());
                    ahead.values[t] -= decibels(openSensed[place] / openSensed[0]);
                }
                if (same != side.curves.end())
                    same->values[t] += ahead.values[t];
            }
            if (same == side.curves.end())
                side.curves.push_back(std::move(ahead));
        }
        s << R"(, "second": {)", writeParameters(side, second->controls, false), s << "}";
    }
    s << "}}";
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

}  // namespace

Result prepareDynamicsLite(const Doc& document, const wdf::ProfileSection& given, const Pool& pool, int threads, bool callTimers,
                           const std::atomic<bool>& cancel, const std::function<void(const std::string&, double)>& report,
                           const std::function<void(const std::string&)>& say) {
    auto found = document.detectedSections();
    std::erase_if(found, [](const auto& section) { return section.type != "dynamics" || section.parts.empty(); });
    if (found.size() < 2) {
        const auto [held, others, alone] = found.empty() ? Beside{} : gateOffAsDrawn(document, found[0], threads, callTimers, cancel);
        if (say && !held.empty())
            say("dynamics: a gate beside the compressor, off as drawn, with" + std::accumulate(held.begin(), held.end(), std::string(), [](std::string all, const auto& name) { return all + " [" + name + "]"; }));
        Second gate;
        const bool both = !alone.components.empty() &&
                          fitDynamics(alone, found[0], pool, threads, callTimers, cancel, [&](const std::string& stage, double f) { report(stage, f / 2); }, say, nullptr, &gate, others).outcome == Result::Outcome::ok && gate.side.direction != 0;
        if (cancel)
            return {Result::Outcome::cancelled, {}, {}};
        if (say && !held.empty() && !both)
            say("dynamics: the gate stays out of the Lite");
        return fitDynamics(document, given, pool, threads, callTimers, cancel, [&](const std::string& stage, double f) { report(stage, both ? .5 + f / 2 : f); }, say, both ? &gate : nullptr, nullptr, held);
    }
    // the second sidechain is fitted alone: the two-way switches thrown until its control moves and the first one's does not
    const auto tone = tones({{4., 1000.}}, rate / 4);
    const auto swings = [&](const std::vector<Doc>& docs) {
        std::vector<Doc> probes;
        for (const auto& doc : docs)
            for (const auto& section : {found[0], found[1]}) {
                const auto control = std::ranges::find(section.ports, std::string("control"), &wdf::ProfileSection::Port::role);
                probes.push_back(probeAt(doc, control->part + ":" + control->pin));
            }
        std::vector<std::vector<float>> y(probes.size(), std::vector<float>(tone.size()));
        std::vector<RenderJob> jobs;
        for (size_t i = 0; i < probes.size(); ++i)
            jobs.push_back({&probes[i], {}, tone.data(), y[i].data()});
        std::vector<double> swing(probes.size());
        if (renderJobs(jobs, {}, static_cast<int>(tone.size()), threads, callTimers, cancel))
            for (size_t i = 0; i < y.size(); ++i)
                for (const float v : y[i])
                    swing[i] = std::max<double>(swing[i], std::abs(v - y[i][0]));
        return swing;
    };
    Doc alone = document;
    alone.powerAmpProfile.clear(), alone.profileSections.clear();
    for (const size_t side : {size_t{1}, size_t{0}}) {  // on with the second, then off with the first
        std::vector<Doc> tries{alone};
        for (const auto& group : wdf::switchControlGroups(alone)) {
            Doc flipped = alone;
            for (auto& p : flipped.components)
                if (std::ranges::find(group.members, p.id, &wdf::LiveControlMember::id) != group.members.end() && wdf::switchResThrowCount(p) == 2)
                    p.properties["select"] = std::to_string(1 - wdf::switchResPosition(p));
            tries.push_back(std::move(flipped));
        }
        const auto swing = swings(tries);
        size_t best = 0;
        for (size_t i = 1; i < tries.size(); ++i)
            if (side ? swing[2 * i + 1] > 2 * swing[2 * best + 1] : swing[2 * i] < .1 * swing[2 * best] && swing[2 * i + 1] > .5 * swing[1])
                best = i;
        alone = tries[best];
    }
    Second second;
    const auto secondly = fitDynamics(alone, found[1], pool, threads, callTimers, cancel, [&](const std::string& stage, double f) { report(stage, f / 2); }, say, nullptr, &second);
    if (secondly.outcome != Result::Outcome::ok)
        return secondly;
    found[0].modelFile = given.modelFile, found[0].modelInline = given.modelInline;
    return fitDynamics(document, found[0], pool, threads, callTimers, cancel, [&](const std::string& stage, double f) { report(stage, .5 + f / 2); }, say, &second, nullptr);
}

}  // namespace livewdf::litefit

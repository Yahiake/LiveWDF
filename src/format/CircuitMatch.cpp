#include "format/CircuitMatch.h"

#include "format/Document.h"
#include "format/PartLibrary.h"

#include <algorithm>
#include <deque>

namespace wdf::match {
namespace {

// The adapter's per-kind knowledge: the terminals a signal enters and leaves an active part by, its control and supply pins.
const std::map<std::string, std::pair<std::set<std::string>, std::set<std::string>>> activeTerminals{
    {"bjt", {{"base", "emitter"}, {"collector", "emitter"}}}, {"opamp", {{"pos", "neg"}, {"out"}}}, {"idealopamp", {{"pos", "neg"}, {"out"}}},
    {"vcvs", {{"pos", "neg", "in", "inp", "inn"}, {"out", "outp"}}}, {"jfet", {{"gate", "source"}, {"drain", "source"}}},
    {"mosfet", {{"gate", "source"}, {"drain", "source"}}}, {"triode", {{"grid", "cathode"}, {"plate", "cathode"}}},
    {"pentode", {{"grid", "cathode"}, {"plate", "cathode"}}}, {"vca", {{"in", "control"}, {"out"}}}, {"ca3080", {{"pos", "neg", "bias"}, {"out"}}},
    {"bbd", {{"in", "clock"}, {"out"}}}};
const std::set<std::string> activeKinds{"triode", "pentode", "jfet", "mosfet", "bjt", "opamp", "idealopamp", "ca3080", "vcvs", "vca",
                                        "that2180", "dbx200", "dbx209", "rmsdet", "bbd", "ne570"};

bool isControl(const std::string& kind, const std::string& pin) {
    return (kind == "photores" && pin.starts_with("sense")) || (kind == "vca" && pin == "control") || (kind == "that2180" && pin.starts_with("ec")) ||
           (kind == "ca3080" && pin == "bias") || (kind == "dbx200" && (pin == "pi" || pin == "ni")) || (kind == "bbd" && pin == "clock") ||
           ((kind == "jfet" || kind == "mosfet") && pin == "gate") || ((kind == "triode" || kind == "pentode") && pin == "grid");
}

int flagsOf(const std::string& kind, const std::string& pin) {
    const auto active = activeTerminals.find(kind);
    int f = active == activeTerminals.end() ? in | out : (active->second.first.contains(pin) ? in : 0) | (active->second.second.contains(pin) ? out : 0);
    if (isControl(kind, pin))
        f |= control;
    if (((kind == "opamp" || kind == "idealopamp" || kind == "vcvs") && (pin == "out" || pin == "outp")) || (kind == "bjt" && pin == "emitter") ||
        ((kind == "jfet" || kind == "mosfet") && pin == "source") || ((kind == "triode" || kind == "pentode") && pin == "cathode"))
        f |= drives;
    if ((kind == "vca" || kind == "ca3080") && pin == "out")
        f |= current;
    if (pin == "vcc" || pin == "vee")
        f |= rail;
    return f;
}

}  // namespace

View view(const LiveWDFDocument& doc) {
    View v;
    std::map<std::string, int> netOf;
    const auto net = [&](const std::string& name) { return netOf.try_emplace(name, static_cast<int>(netOf.size())).first->second; };
    v.ground = net(doc.groundNode.empty() ? "0" : doc.groundNode);
    for (const auto& c : doc.components) {
        View::Part p{c.id, c.type, c.properties.contains("label") ? c.properties.at("label") : "", {}, c.values};
        p.circuit = c.type != "gnd" && c.type != "net_label" && c.type != "scope" && c.type != "in" && c.type != "out" && !c.properties.contains("preampOnly");
        p.active = activeKinds.contains(c.type);
        const auto hz = c.values.find("freq");
        p.source = c.type == "bbd" || ((c.type == "src" || c.type == "isrc") && sourceModeOf(c) == SourceMode::AC && !(hz != c.values.end() && hz->second >= 45 && hz->second <= 65));
        p.user = !(c.properties.contains("internal") && c.properties.at("internal") == "true");
        for (const auto& name : livewdf::editor::partPins(c))
            if (const auto at = c.pins.find(name); at != c.pins.end() && !at->second.empty())
                p.pins.push_back({name, flagsOf(c.type, name), net(at->second)});
        v.parts.push_back(std::move(p));
    }
    v.in = netOf.contains(doc.inputNet()) ? netOf.at(doc.inputNet()) : -1;
    v.out = netOf.contains(doc.outputNet()) ? netOf.at(doc.outputNet()) : -1;
    v.supply.assign(netOf.size(), false);
    v.supply[static_cast<size_t>(v.ground)] = true;
    for (const auto& name : doc.supplyNets())
        if (netOf.contains(name))
            v.supply[static_cast<size_t>(netOf.at(name))] = true;
    v.on.resize(netOf.size());
    for (int i = 0; i < static_cast<int>(v.parts.size()); ++i) {
        auto& pins = v.parts[i].pins;
        // a bypass throw joins the jacks; the effect is what is drawn between them
        if (const auto common = std::ranges::find(pins, std::string("in"), &View::Pin::name); v.parts[i].kind == "switch_res" && common != pins.end()) {
            const int c = common->net;
            std::erase_if(pins, [&](const View::Pin& p) { return p.name != "in" && ((c == v.in && p.net == v.out) || (c == v.out && p.net == v.in)); });
        }
        for (const auto& pin : pins)
            if (v.links(pin, i) && std::ranges::find(v.on[pin.net], i) == v.on[pin.net].end())
                v.on[pin.net].push_back(i);
    }
    return v;
}

int View::part(const std::string& id) const { return static_cast<int>(std::ranges::find(parts, id, &Part::id) - parts.begin()); }

int View::net(int i, const std::string& pin) const {
    const auto& pins = parts[static_cast<size_t>(i)].pins;
    const auto at = std::ranges::find(pins, pin, &Pin::name);
    return at == pins.end() || at->net == ground ? -1 : at->net;
}

std::vector<bool> View::held() const {
    std::vector<bool> h(supply.size(), false);
    for (const auto& p : parts)
        if (p.kind == "cap" && p.values.contains("value") && p.values.at("value") >= 1e-6)
            for (const auto& pin : p.pins)
                h[pin.net] = h[pin.net] || std::ranges::all_of(p.pins, [&](const Pin& q) { return q.net == pin.net || supply[q.net]; });
    return h;
}

std::vector<bool> View::heard() const {
    const auto h = held();
    std::vector<bool> heard(supply.size(), false);
    for (std::vector<int> stack{in, out}; !stack.empty();) {
        const int n = stack.back();
        stack.pop_back();
        if (n < 0 || heard[n])
            continue;
        heard[n] = true;
        if (h[n] && n != in && n != out)
            continue;
        for (const int i : on[n])
            for (const auto& pin : parts[i].pins)
                if (!(pin.flags & control) && links(pin, i))
                    stack.push_back(pin.net);
    }
    return heard;
}

std::vector<int> View::reach(int from, const std::vector<bool>& avoid, int avoidNet, std::vector<int>* order) const {
    std::vector<bool> drivenNet(supply.size(), false), sink(supply.size(), false), outs(supply.size(), false);
    for (const auto& p : parts)
        for (const auto& pin : p.pins) {
            drivenNet[pin.net] = drivenNet[pin.net] || (pin.flags & drives);
            outs[pin.net] = outs[pin.net] || (p.active && activeTerminals.contains(p.kind) && (pin.flags & out) && !(pin.flags & current));
            sink[pin.net] = sink[pin.net] || (activeTerminals.contains(p.kind) && (pin.flags & in) && !(pin.flags & out));
        }
    const auto h = held();
    std::vector<int> dist(supply.size(), -1), queue;
    if (from < 0)
        return dist;
    dist[from] = 0;
    queue.push_back(from);
    for (size_t k = 0; k < queue.size(); ++k) {
        const int n = queue[k];
        for (const int i : on[n]) {
            const auto& p = parts[i];
            const bool active = activeTerminals.contains(p.kind);
            if ((!avoid.empty() && avoid[i]) ||
                (active ? std::ranges::none_of(p.pins, [&](const Pin& q) { return q.net == n && (q.flags & in); }) : sink[n] && !outs[n]))
                continue;
            for (const auto& pin : p.pins)
                if (links(pin, i) && (active ? (pin.flags & out) != 0 : !drivenNet[pin.net]) && dist[pin.net] < 0 && pin.net != avoidNet && !h[pin.net])
                    dist[pin.net] = dist[n] + 1, queue.push_back(pin.net);
        }
    }
    if (order)
        *order = queue;
    return dist;
}

std::vector<bool> View::oscillating() const {
    const auto h = heard();
    std::vector<bool> grouped(supply.size(), false), result(supply.size(), false), varying(parts.size());
    for (size_t i = 0; i < parts.size(); ++i)
        varying[i] = parts[i].source;
    for (int start = 0; start < static_cast<int>(supply.size()); ++start) {
        if (h[start] || grouped[start] || supply[start])
            continue;
        std::vector<int> group, todo{start};
        bool drivesSomething = false, fed = false;
        for (grouped[start] = true; !todo.empty();) {
            const int n = todo.back();
            todo.pop_back();
            group.push_back(n);
            for (const int i : on[n]) {
                const auto& pins = parts[i].pins;
                const bool controlOnly = std::ranges::all_of(pins, [&](const Pin& q) { return q.net != n || (q.flags & control); });
                drivesSomething = drivesSomething || (!controlOnly && (parts[i].active || varying[i]));
                // fed from the audio by a part other than the controlled element: an envelope follower, not an oscillator
                fed = fed || (std::ranges::none_of(pins, [&](const Pin& q) { return q.net == n && (q.flags & control); }) &&
                              std::ranges::any_of(pins, [&](const Pin& q) { return links(q, i) && h[q.net]; }));
                for (const auto& q : pins)
                    if (links(q, i) && !h[q.net] && !grouped[q.net])
                        grouped[q.net] = true, todo.push_back(q.net);
            }
        }
        for (const int n : group) {
            result[n] = drivesSomething && !fed;
            for (const int i : on[n])
                varying[i] = varying[i] || drivesSomething;
        }
    }
    return result;
}

std::vector<int> View::side(const std::vector<int>& from) const {
    const auto h = heard();
    std::vector<bool> keep(parts.size(), false), seen(supply.size(), false), supplied(supply.size(), false);
    for (std::vector<int> todo = from; !todo.empty();) {
        const int n = todo.back();
        todo.pop_back();
        if (n < 0 || seen[n] || h[n])
            continue;
        seen[n] = true;
        for (const int i : on[n])
            if (parts[i].kind != "bbd" && std::ranges::none_of(parts[i].pins, [&](const Pin& q) { return links(q, i) && h[q.net]; }))
                for (keep[i] = true; const auto& q : parts[i].pins)
                    if (links(q, i))
                        todo.push_back(q.net);
    }
    std::vector<int> rails;
    for (size_t i = 0; i < parts.size(); ++i)
        for (const auto& q : parts[i].pins)
            if (keep[i] && supply[q.net] && q.net != ground)
                rails.push_back(q.net);
    while (!rails.empty()) {
        const int n = rails.back();
        rails.pop_back();
        if (supplied[n])
            continue;
        supplied[n] = true;
        for (size_t i = 0; i < parts.size(); ++i)
            if (parts[i].kind != "bbd" && std::ranges::any_of(parts[i].pins, [&](const Pin& q) { return q.net == n; }) &&
                std::ranges::all_of(parts[i].pins, [&](const Pin& q) { return supply[q.net]; }))
                for (keep[i] = true; const auto& q : parts[i].pins)
                    if (q.net != ground)
                        rails.push_back(q.net);
    }
    std::vector<int> kept;
    for (size_t i = 0; i < parts.size(); ++i)
        if (keep[i])
            kept.push_back(static_cast<int>(i));
    return kept;
}

std::string View::pinOn(int n, const std::vector<int>& among) const {
    std::string best;
    for (const int i : among)
        for (const auto& pin : parts[i].pins)
            if (pin.net == n && n >= 0 && n != ground) {
                if (parts[i].kind == "res" || parts[i].kind == "cap")
                    return parts[i].id + ":" + pin.name;
                best = best.empty() ? parts[i].id + ":" + pin.name : best;
            }
    return best;
}

std::vector<Match> find(const View& v, const Rule& rule) {
    std::vector<Match> found;
    Match m;
    std::vector<bool> used(v.parts.size(), false);
    const auto selects = [](const std::string& selector, const View::Pin& pin) {
        return selector == "@any" || (selector == "@control" && (pin.flags & control)) || (selector == "@in" && (pin.flags & in) && !(pin.flags & control)) ||
               (selector == "@out" && (pin.flags & out)) || selector == pin.name;
    };
    std::function<void(size_t, size_t)> bind = [&](size_t t, size_t k) {
        if (t == rule.terms.size()) {
            if (!rule.where || rule.where(m))
                found.push_back(m);
            return;
        }
        const auto& term = rule.terms[t];
        if (k == 0) {
            for (int i = 0; i < static_cast<int>(v.parts.size()); ++i)
                if (!used[i] && v.parts[i].circuit && (term.kinds.empty() || term.kinds.contains(v.parts[i].kind))) {
                    used[i] = true, m.parts[term.name] = i;
                    term.pins.empty() ? bind(t + 1, 0) : bind(t, 1);
                    used[i] = false, m.parts.erase(term.name);
                }
            return;
        }
        const auto& [selector, variable] = term.pins[k - 1];
        for (const auto& pin : v.parts[m.parts[term.name]].pins) {
            const auto bound = m.nets.find(variable);
            if (!selects(selector, pin) || (bound != m.nets.end() && bound->second != pin.net))
                continue;
            const bool fresh = bound == m.nets.end();
            m.nets[variable] = pin.net;
            k == term.pins.size() ? bind(t + 1, 0) : bind(t, k + 1);
            if (fresh)
                m.nets.erase(variable);
        }
    };
    bind(0, 0);
    return found;
}

}  // namespace wdf::match

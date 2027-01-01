// Lite section detection: the replaceable subcircuits of a drawing, from its nets alone.
//
// The graph joins parts by their nets, leaving out ground and the supply (rails, mains and the
// filter nodes fed from them), so stages that share a supply stay apart. Every part joins all of
// its pins, so a feedback loop is a second path and no net inside it separates input from output:
// a cut at a separator keeps every loop on one side.
//
//   power-amp  the last separator upstream of the stage driving the speaker load
//   preamp     the input up to that cut
//   dynamics   from each rectifier to the held net on a gain element's control pin, grown toward
//              the audio for as long as the audio still runs without it
//   eq         the separators bracketing every control, if only linear stages sit between
//
// Jacks, switch-gated parts and time-varying parts (BBDs, oscillators on a control pin) never join.

#include "format/Document.h"

#include <algorithm>
#include <deque>
#include <functional>
#include <map>
#include <queue>
#include <ranges>
#include <set>

namespace wdf {
namespace {

using Marks = std::vector<bool>;

bool isTube(const std::string& t) { return t == "triode" || t == "pentode"; }
bool isPassive(const std::string& t) {
    return t == "res" || t == "cap" || t == "ind" || t == "diode" || t == "varres" || t == "ctrlres" || t == "pot";
}
bool isActive(const std::string& t) {
    static const std::set<std::string> active{"triode", "pentode", "jfet", "mosfet", "bjt", "opamp", "idealopamp",
        "ca3080", "vcvs", "vca", "that2180", "dbx200", "dbx209", "rmsdet", "bbd", "ne570", "lm386"};
    return active.contains(t);
}
bool isGainElement(const std::string& t) {
    return t == "photores" || t == "vca" || t == "that2180" || t == "dbx200" || t == "ca3080" || t == "jfet" || t == "mosfet" || isTube(t);
}
bool isControlPin(const std::string& type, const std::string& pin) {
    return (type == "photores" && pin.starts_with("sense")) || (type == "vca" && pin == "control") ||
           (type == "that2180" && pin.starts_with("ec")) || (type == "ca3080" && pin == "bias") ||
           (type == "dbx200" && (pin == "pi" || pin == "ni")) || (type == "bbd" && pin == "clock") ||
           ((type == "jfet" || type == "mosfet") && pin == "gate") || (isTube(type) && pin == "grid");
}
bool isInput(const std::string& pin) {
    return pin == "grid" || pin == "base" || pin == "gate" || pin == "pos" || pin == "neg" || pin == "in" ||
           pin == "cathode" || pin == "emitter" || pin == "source";
}
bool isOutput(const std::string& type, const std::string& pin) {
    static const std::set<std::string> outputs{"plate", "cathode", "screen", "collector", "emitter", "drain", "source", "out"};
    return isActive(type) && outputs.contains(pin);
}
bool isDetector(const std::string& t) { return t == "rmsdet" || t == "dbx209"; }
bool isRectifier(const SchematicComponent& p) {
    auto pin = [&](const char* name) { return p.pins.contains(name) ? p.pins.at(name) : std::string{}; };
    return p.type == "diode" || isDetector(p.type) || (isTube(p.type) && (pin("grid") == pin("cathode") || pin("grid") == pin("plate")));
}
double ohms(const SchematicComponent& p) {
    const auto it = p.values.find(p.type == "pot" ? "totalR" : p.type == "varres" ? "maxR" : "value");
    return it == p.values.end() ? 0. : it->second;
}
double farads(const SchematicComponent& p) { return p.type == "cap" && p.values.contains("value") ? p.values.at("value") : 0.; }

struct Graph {
    const std::vector<SchematicComponent>& parts;
    std::map<std::string, int> netOf;
    std::vector<std::vector<std::pair<std::string, int>>> pins;  // per part, ground left out
    std::vector<std::vector<int>> links, partsOn;                // part -> nets it joins, net -> parts
    Marks supply, timeVarying;
    int in = -1, out = -1;

    int net(const std::string& name) const {
        const auto it = netOf.find(name);
        return it == netOf.end() ? -1 : it->second;
    }
    bool touches(int part, int n) const { return std::ranges::find(links[part], n) != links[part].end(); }
    Marks only(int n) const {
        Marks b(partsOn.size(), false);
        if (n >= 0)
            b[n] = true;
        return b;
    }

    // railPins: a net on an active part's vcc or vee pin is a supply too, even behind a small resistor and a decoupling cap the
    // filter-node rule does not accept (the Small Clone's n6 behind R32 47 ohm); the circuit matcher's view takes it, the sections keep theirs
    explicit Graph(const LiveWDFDocument& doc, bool railPins = false) : parts(doc.components), pins(parts.size()), links(parts.size()), timeVarying(parts.size(), false) {
        const std::string ground = doc.groundNode.empty() ? "0" : doc.groundNode;
        for (std::size_t i = 0; i < parts.size(); ++i)
            for (const auto& [pin, name] : parts[i].pins)
                if (!name.empty() && name != ground)
                    pins[i].emplace_back(pin, netOf.try_emplace(name, static_cast<int>(netOf.size())).first->second);
        in = net(doc.inputNet());
        out = net(doc.outputNet());
        supply.assign(netOf.size(), false);
        partsOn.resize(netOf.size());
        std::vector<std::vector<int>> on(netOf.size());
        for (int i = 0; i < static_cast<int>(parts.size()); ++i)
            for (const auto& pin : pins[i])
                on[pin.second].push_back(i);
        auto inCircuit = [&](int i) {
            const auto& t = parts[i].type;
            return t != "gnd" && t != "net_label" && t != "scope" && t != "in" && t != "out" && !parts[i].properties.contains("preampOnly");
        };
        // A DC source floating between two nets is a level shift in the signal, not a supply.
        auto isSupply = [&](int i) {
            const auto& p = parts[i];
            const auto f = p.values.find("freq");
            return p.type == "rail" || ((p.type == "src" || p.type == "isrc") &&
                   ((sourceModeOf(p) == SourceMode::DC && pins[i].size() < p.pins.size()) || (f != p.values.end() && f->second >= 45. && f->second <= 65.)));
        };
        auto passiveNet = [&](int n) {
            return n != in && n != out && std::ranges::all_of(on[n], [&](int i) { return !inCircuit(i) || (isPassive(parts[i].type) && parts[i].type != "diode"); });
        };
        // A filter node: a big cap to ground or supply, or only passives whose caps go to ground,
        // supply or (10 uF and up, a stacked reservoir) another passive node. A device's input or
        // output on it makes it a bias or timing node instead; plates, screens, collectors, drains
        // and op-amp references may sit on a supply.
        auto filterNode = [&](int n) {
            bool passive = true, held = false;
            for (const int i : on[n]) {
                if (!inCircuit(i))
                    continue;
                const auto& p = parts[i];
                const bool toSupply = std::ranges::all_of(pins[i], [&](const auto& pin) { return pin.second == n || supply[pin.second]; });
                passive = passive && isPassive(p.type) && p.type != "diode" &&
                          (p.type != "cap" || toSupply || (farads(p) >= 1e-5 && std::ranges::all_of(pins[i], [&](const auto& pin) { return passiveNet(pin.second); })));
                held = held || (farads(p) >= 1e-6 && toSupply);
                for (const auto& [pin, m] : pins[i])
                    if (m == n && (isControlPin(p.type, pin) || (isActive(p.type) && pin != "plate" && pin != "screen" && pin != "collector" &&
                                                                 pin != "drain" && pin != "pos" && pin != "vcc" && pin != "vee")))
                        return false;
            }
            return passive || held;
        };
        // Supply: rails and mains, then the filter nodes a choke or a resistor up to 47k reaches from them.
        std::queue<int> grow;
        auto join = [&](int n) {
            if (n >= 0 && n != in && n != out && !supply[n])
                supply[n] = true, grow.push(n);
        };
        for (int i = 0; i < static_cast<int>(parts.size()); ++i)
            for (const auto& [pin, n] : pins[i])
                if (isSupply(i) || (railPins && (pin == "vcc" || pin == "vee")))
                    join(n);
        for (; !grow.empty(); grow.pop())
            for (const int i : on[grow.front()]) {
                const auto& p = parts[i];
                // A follower buffering a supply node is a supply too.
                if ((p.type == "opamp" || p.type == "idealopamp") && p.pins.contains("out") && p.pins.contains("neg") &&
                    p.pins.at("out") == p.pins.at("neg") && p.pins.contains("pos") && net(p.pins.at("pos")) == grow.front())
                    join(net(p.pins.at("out")));
                if (p.type == "ind" || ((p.type == "res" || p.type == "varres") && ohms(p) <= 47e3))
                    for (const auto& pin : pins[i])
                        if (filterNode(pin.second))
                            join(pin.second);
            }
        for (int i = 0; i < static_cast<int>(parts.size()); ++i) {
            if (!inCircuit(i))
                continue;
            const auto& p = parts[i];
            for (const auto& [pin, n] : pins[i]) {
                // A bypass throw joins the jacks; the effect is what is drawn between them.
                const int common = p.type == "switch_res" && pin != "in" && p.pins.contains("in") ? net(p.pins.at("in")) : -1;
                if (supply[n] || pin == "vcc" || pin == "vee" || (common == in && n == out) || (common == out && n == in) || touches(i, n))
                    continue;
                links[i].push_back(n), partsOn[n].push_back(i);
            }
            timeVarying[i] = p.type == "bbd" || ((p.type == "src" || p.type == "isrc") && sourceModeOf(p) == SourceMode::AC && !isSupply(i));
        }
        // An oscillator: what drives a control pin while nothing from the jacks reaches it. Signal
        // enters a part by any pin but never leaves by a control pin.
        Marks heard(netOf.size(), false), grouped(netOf.size(), false);
        for (std::vector<int> stack{in, out}; !stack.empty();) {
            const int n = stack.back();
            stack.pop_back();
            if (n < 0 || heard[n])
                continue;
            heard[n] = true;
            for (const int i : partsOn[n])
                for (const auto& [pin, m] : pins[i])
                    if (!isControlPin(parts[i].type, pin) && touches(i, m))
                        stack.push_back(m);
        }
        for (int start = 0; start < static_cast<int>(netOf.size()); ++start) {
            if (heard[start] || grouped[start])
                continue;
            std::vector<int> group, todo{start};
            bool drives = false;
            for (grouped[start] = true; !todo.empty();) {
                const int n = todo.back();
                todo.pop_back();
                group.push_back(n);
                for (const int i : partsOn[n]) {
                    const bool driven = std::ranges::all_of(pins[i], [&](const auto& pin) { return pin.second != n || isControlPin(parts[i].type, pin.first); });
                    drives = drives || (!driven && (isActive(parts[i].type) || timeVarying[i]));
                    for (const int m : links[i])
                        if (!heard[m] && !grouped[m])
                            grouped[m] = true, todo.push_back(m);
                }
            }
            for (const int n : group)
                for (const int i : partsOn[n])
                    timeVarying[i] = timeVarying[i] || drives;
        }
    }

    // Parts reached from `from` without entering a blocked net or a skipped part.
    Marks reach(int from, const Marks& blocked, const Marks& skip = {}) const {
        Marks seen(partsOn.size(), false), reached(parts.size(), false);
        for (std::vector<int> stack{from}; !stack.empty();) {
            const int n = stack.back();
            stack.pop_back();
            if (n < 0 || seen[n] || blocked[n])
                continue;
            seen[n] = true;
            for (const int i : partsOn[n])
                if ((skip.empty() || !skip[i]) && !reached[i]) {
                    reached[i] = true;
                    stack.insert(stack.end(), links[i].begin(), links[i].end());
                }
        }
        return reached;
    }
    bool reachesOut(const Marks& blocked, const Marks& skip = {}) const {
        const auto audio = reach(in, blocked, skip);
        return std::ranges::any_of(partsOn[out], [&](int i) { return audio[i]; });
    }

    // Single nets every path from `in` to `to` crosses, in order from `in`.
    std::vector<int> separators(int to) const {
        std::vector<int> previous(partsOn.size(), -2), cuts;
        std::queue<int> q;
        previous[in] = -1;
        for (q.push(in); !q.empty(); q.pop())
            for (const int i : partsOn[q.front()])
                for (const int m : links[i])
                    if (previous[m] == -2)
                        previous[m] = q.front(), q.push(m);
        for (int n = previous[to]; n >= 0 && n != in; n = previous[n]) {
            const auto from = reach(in, only(n));
            if (std::ranges::none_of(partsOn[to], [&](int i) { return from[i]; }))
                cuts.insert(cuts.begin(), n);
        }
        return cuts;
    }

    ProfileSection::Port port(const std::string& role, int n, const ProfileSection& section) const {
        for (int pass = 0; pass < 2; ++pass)
            for (std::size_t i = 0; i < parts.size(); ++i)
                if (pass == 1 || std::ranges::find(section.parts, parts[i].id) != section.parts.end())
                    for (const auto& [pin, m] : pins[i])
                        if (m == n && parts[i].type != "gnd" && parts[i].type != "net_label")
                            return {role, parts[i].id, pin};
        return {role, "", ""};
    }

    // Members from the parts a section spans: never jacks or switch-gated parts, and an ungated
    // switch inside makes the section one fit per position.
    bool fill(ProfileSection& section, const Marks& spans) const {
        for (std::size_t i = 0; i < parts.size(); ++i) {
            const auto& p = parts[i];
            if (!spans[i] || p.type == "in" || p.type == "out" || p.properties.contains("enabledBy"))
                continue;
            if (timeVarying[i]) {
                section.note = "time-varying " + p.id + " inside";
                section.parts.clear();
                return false;
            }
            section.parts.push_back(p.id);
            const auto label = p.properties.find("label");
            const auto& name = label != p.properties.end() && !label->second.empty() ? label->second : p.id;
            if (p.type == "switch_res" && std::ranges::find(section.switches, name) == section.switches.end())
                section.switches.push_back(name);
        }
        return !section.parts.empty();
    }
};

ProfileSection candidate(const char* id, const char* type) {
    ProfileSection section;
    section.id = id;
    section.type = type;
    section.detected = true;
    return section;
}

void detectAmp(const LiveWDFDocument& doc, const Graph& g, std::vector<ProfileSection>& found) {
    const auto& parts = g.parts;
    const int count = static_cast<int>(parts.size());
    // A speaker: a few ohms on the output, back to ground directly, through a voice coil or a sense
    // resistor, that no active stage drives directly.
    bool speaker = false;
    for (int i = 0; i < count && !speaker; ++i) {
        if (parts[i].type != "res" || ohms(parts[i]) <= 0. || ohms(parts[i]) > 16. || !g.touches(i, g.out))
            continue;
        speaker = std::ranges::all_of(g.links[i], [&](int n) {
            return std::ranges::none_of(g.pins, [&](const auto& partPins) {
                const int j = static_cast<int>(&partPins - g.pins.data());
                return std::ranges::any_of(partPins, [&](const auto& pin) { return pin.second == n && isOutput(parts[j].type, pin.first); });
            });
        }) && (g.links[i].size() == 1 || std::ranges::any_of(g.links[i], [&](int n) {
            return n != g.out && std::ranges::any_of(g.partsOn[n], [&](int j) {
                return parts[j].type == "ind" || (parts[j].type == "res" && ohms(parts[j]) <= 16. && g.links[j].size() == 1);
            });
        }));
    }
    if (!speaker || g.in < 0)
        return;
    // The output stage: the active parts fewest hops from the speaker.
    Marks stage(parts.size(), false), seen(g.partsOn.size(), false);
    seen[g.out] = true;
    for (std::vector<int> ring{g.out}; !ring.empty() && std::ranges::none_of(stage, std::identity{});) {
        std::vector<int> next;
        for (const int n : ring)
            for (const int i : g.partsOn[n]) {
                stage[i] = isActive(parts[i].type);
                for (const int m : g.links[i])
                    if (!seen[m])
                        seen[m] = true, next.push_back(m);
            }
        ring = std::move(next);
    }
    const auto cuts = g.separators(g.out);
    auto power = candidate("power", "power-amp");
    if (const auto* tap = doc.preampTap(); tap != nullptr && std::ranges::find(cuts, g.net(tap->pins.at(tap->properties.at("preampTap")))) == cuts.end())
        power.note = "the drawn tap is no clean cut, a loop or a second path crosses it; ";
    int cut = -1;
    Marks preamp;
    for (auto it = cuts.rbegin(); it != cuts.rend() && cut < 0; ++it)
        if (auto upstream = g.reach(g.in, g.only(*it)); std::ranges::none_of(std::views::iota(0, count), [&](int i) { return stage[i] && upstream[i]; }))
            cut = *it, preamp = std::move(upstream);
    if (cut < 0) {
        power.note += "no single-net cut upstream of the output stage";
        found.push_back(power);
        return;
    }
    // Parts on the cut net alone load it, so they stay with the power amp, as does the supply.
    Marks spans(parts.size(), false);
    for (int i = 0; i < count; ++i)
        spans[i] = g.links[i].empty() ? parts[i].type != "scope" && parts[i].type != "net_label" && !parts[i].properties.contains("preampOnly") &&
                                             std::ranges::any_of(g.pins[i], [&](const auto& pin) { return g.supply[pin.second]; })
                                       : !preamp[i];
    power.lowPriority = std::ranges::none_of(std::views::iota(0, count), [&](int i) { return spans[i] && isTube(parts[i].type); });
    if (power.lowPriority)
        power.note += "solid-state power stage";
    auto pre = candidate("preamp", "preamp");
    const bool powerFound = g.fill(power, spans), preFound = powerFound && g.fill(pre, preamp);
    pre.ports.push_back(g.port("out", cut, pre));
    power.ports.push_back(pre.ports.back());
    power.ports.back().role = "in";
    if (const auto* jack = doc.terminal("in"))
        pre.ports.insert(pre.ports.begin(), {"in", jack->id, "sig"});
    found.push_back(power);
    if (preFound || !pre.note.empty())
        found.push_back(pre);
}

void detectDynamics(const Graph& g, std::vector<ProfileSection>& found) {
    const auto& parts = g.parts;
    const int count = static_cast<int>(parts.size()), nets = static_cast<int>(g.partsOn.size());
    // The audio core: active parts the signal passes through from jack to jack, entering by an input
    // and leaving by an output, once rectifiers are out (which opens every sidechain loop). Local
    // feedback lets a walk loop back, so the part must also lie on a simple path: share a
    // biconnected block with an extra edge joining the jacks (Tarjan). A sidechain never takes one.
    std::vector<std::vector<int>> ahead(nets), behind(nets), adj(nets + count + 1);
    std::vector<std::vector<std::pair<int, int>>> passes(count);
    for (int i = 0; i < count; ++i) {
        if (isRectifier(parts[i]))
            continue;
        for (const auto& [from, a] : g.pins[i])
            for (const auto& [to, b] : g.pins[i])
                if (a != b && g.touches(i, a) && g.touches(i, b) && (!isActive(parts[i].type) || (isInput(from) && isOutput(parts[i].type, to))))
                    ahead[a].push_back(b), behind[b].push_back(a), passes[i].emplace_back(a, b);
        for (const int n : g.links[i])
            adj[nets + i].push_back(n), adj[n].push_back(nets + i);
    }
    const int jacks = nets + count;
    adj[jacks] = {g.in, g.out};
    adj[g.in].push_back(jacks), adj[g.out].push_back(jacks);
    auto flood = [&](int from, const std::vector<std::vector<int>>& next) {
        Marks seen(nets, false);
        for (std::vector<int> stack{from}; !stack.empty();) {
            const int n = stack.back();
            stack.pop_back();
            if (!seen[n])
                seen[n] = true, stack.insert(stack.end(), next[n].begin(), next[n].end());
        }
        return seen;
    };
    const auto fromIn = flood(g.in, ahead), toOut = flood(g.out, behind);
    Marks core(count, false);
    std::vector<int> disc(adj.size(), 0), low(adj.size(), 0);
    std::vector<std::pair<int, int>> edges;
    int clock = 0;
    auto block = [&](auto&& self, int u, int parent) -> void {
        disc[u] = low[u] = ++clock;
        for (const int v : adj[u]) {
            if (disc[v] == 0) {
                edges.emplace_back(u, v);
                self(self, v, u);
                low[u] = std::min(low[u], low[v]);
                if (low[v] < disc[u])
                    continue;
                std::vector<int> members;
                for (bool last = false; !last; edges.pop_back()) {
                    last = edges.back() == std::pair{u, v};
                    members.push_back(edges.back().first), members.push_back(edges.back().second);
                }
                if (std::ranges::find(members, jacks) != members.end())
                    for (const int m : members)
                        if (m >= nets && m < jacks)
                            core[m - nets] = true;
            } else if (v != parent && disc[v] < disc[u]) {
                edges.emplace_back(u, v);
                low[u] = std::min(low[u], disc[v]);
            }
        }
    };
    block(block, jacks, -1);
    for (int i = 0; i < count; ++i)
        core[i] = core[i] && isActive(parts[i].type) &&
                  std::ranges::any_of(passes[i], [&](const auto& pass) { return fromIn[pass.first] && toOut[pass.second]; });
    // The control port: from each rectifier, through passives and forward through buffers, to a gain
    // element's control pin; on that path, the net nearest the pin that a cap to ground holds (or a
    // selector switch picks one for). A closed-form detector holds its own time constant.
    // Four diodes in a ring between two bias nets, neither ground, are the 33609's gain element, not a rectifier.
    std::map<int, std::vector<int>> biasOf;
    for (int a = 0; a < nets; ++a) {
        std::map<int, std::vector<int>> meets;  // net -> the diodes on the ways to it from a
        const auto from = [&](int n, auto&& take) {
            for (const int i : g.partsOn[n])
                if (parts[i].type == "diode" && g.net(parts[i].pins.at("anode")) == n && g.links[i].size() == 2)
                    take(i, g.net(parts[i].pins.at("cathode")));
        };
        from(a, [&](int i, int x) { from(x, [&](int j, int b) { meets[b].push_back(i), meets[b].push_back(j); }); });
        for (const auto& [b, ring] : meets)
            if (a != b && ring.size() == 4 && ring[0] != ring[2])
                for (const int i : ring)
                    biasOf[i] = {a, b};
    }
    auto held = [&](int n) { return std::ranges::any_of(g.partsOn[n], [&](int j) { return parts[j].type == "cap" && g.links[j].size() == 1; }); };
    std::map<int, std::vector<int>> rectifiersOf;
    std::set<int> onAudio;  // the controls whose gain element the audio passes, not a multiplier inside a sidechain
    for (int r = 0; r < count; ++r) {
        if (!isRectifier(parts[r]) || biasOf.contains(r) || g.links[r].empty() || g.timeVarying[r])
            continue;
        std::map<int, int> previous;
        std::queue<int> q;
        for (const int n : g.links[r])
            if (n != g.in && n != g.out)
                previous[n] = -1, q.push(n);
        for (; !q.empty(); q.pop())
            for (const int i : g.partsOn[q.front()]) {
                const auto& p = parts[i];
                bool forward = !isActive(p.type) && p.type != "photores" && !biasOf.contains(i);
                for (const auto& [pin, n] : g.pins[i]) {
                    if (n != q.front())
                        continue;
                    if (((isGainElement(p.type) && isControlPin(p.type, pin)) || (biasOf.contains(i) && std::ranges::find(biasOf[i], n) != biasOf[i].end())) && !g.timeVarying[i]) {
                        int control = isDetector(parts[r].type) ? n : -1;
                        for (int m = n; m >= 0 && control < 0; m = previous[m])
                            if (held(m) || std::ranges::any_of(g.partsOn[m], [&](int j) { return parts[j].type == "switch_res" && std::ranges::any_of(g.links[j], held); }))
                                control = m;
                        if (control >= 0 && (core[i] || p.type == "photores"))
                            onAudio.insert(control);
                        if (control >= 0 && std::ranges::find(rectifiersOf[control], r) == rectifiersOf[control].end())
                            rectifiersOf[control].push_back(r);
                    }
                    // a multiplier the audio does not pass is one more stage of the sidechain
                    forward = forward || (p.type == "vca" && !core[i] ? pin != "out" : isActive(p.type) && !isGainElement(p.type) && isInput(pin));
                }
                if (forward)
                    for (const auto& [pin, m] : g.pins[i])
                        if (g.touches(i, m) && (!isActive(p.type) || isOutput(p.type, pin)) && m != g.in && m != g.out && !previous.contains(m))
                            previous[m] = q.front(), q.push(m);
            }
    }
    std::vector<std::pair<int, std::vector<int>>> controls(rectifiersOf.begin(), rectifiersOf.end());
    std::ranges::stable_partition(controls, [&](const auto& c) { return onAudio.contains(c.first); });
    for (const auto& [control, rectifiers] : controls) {
        // Grow each rectifier's branch a net at a time, never into the audio core, while the audio
        // still runs from jack to jack without it (with the control net held); a diode left touching
        // the audio is a clipper. The sidechain is the union, and each growth keeps the audio running
        // without what the others took: a sidechain fed from a passive stretch of the audio path (the
        // 33609 taps the T1 secondary) is otherwise eaten from both ends.
        Marks side(count, false);
        auto blocked = g.only(control);
        for (const auto& [_, bias] : biasOf)
            for (const int n : bias)
                blocked[n] = true;
        const auto withSide = [&](Marks m) { for (int i = 0; i < count; ++i) m[i] = m[i] || side[i]; return m; };
        for (const int r : rectifiers) {
            Marks grown(count, false), tried(nets, false);
            grown[r] = true;
            if (!g.reachesOut(blocked, withSide(grown)))
                continue;
            for (std::queue<int> frontier(std::deque<int>(g.links[r].begin(), g.links[r].end())); !frontier.empty(); frontier.pop()) {
                const int n = frontier.front();
                if (tried[n] || n == control || n == g.in || n == g.out)
                    continue;
                tried[n] = true;
                auto trial = grown;
                for (const int i : g.partsOn[n])
                    trial[i] = true;
                if (std::ranges::any_of(g.partsOn[n], [&](int i) { return core[i]; }) || !g.reachesOut(blocked, withSide(trial)))
                    continue;
                grown = std::move(trial);
                for (const int i : g.partsOn[n])
                    for (const int m : g.links[i])
                        frontier.push(m);
            }
            if (isActive(parts[r].type) || std::ranges::none_of(g.links[r], [&](int n) {
                    return n != control && std::ranges::any_of(g.partsOn[n], [&](int i) { return !grown[i]; });
                }))
                for (int i = 0; i < count; ++i)
                    side[i] = side[i] || grown[i];
        }
        bool rectifies = false, slow = false, detector = false;
        for (int i = 0; i < count; ++i) {
            side[i] = side[i] || (!g.links[i].empty() && std::ranges::all_of(g.links[i], [&](int n) { return n == control; }));
            if (!side[i])
                continue;
            rectifies = rectifies || isRectifier(parts[i]);
            detector = detector || isDetector(parts[i].type);
            double r = 0.;
            for (const int n : g.links[i])
                for (const int j : g.partsOn[n])
                    r = parts[j].type == "cap" ? r : std::max(r, ohms(parts[j]));
            slow = slow || detector || farads(parts[i]) * r > 1e-3 || (g.links[i].size() == 1 && farads(parts[i]) >= 1e-7);
        }
        std::vector<int> sense;
        for (int n = 0; n < nets; ++n)
            if (n != control && std::ranges::any_of(g.partsOn[n], [&](int i) { return side[i]; }) &&
                std::ranges::any_of(g.partsOn[n], [&](int i) { return !side[i]; }))
                sense.push_back(n);
        auto dynamics = candidate("dynamics", "dynamics");
        if (sense.empty() || !rectifies || !slow || !g.reachesOut(blocked, side) || !g.fill(dynamics, side) ||
            std::ranges::any_of(found, [&](const ProfileSection& other) {
                return std::ranges::any_of(other.parts, [&](const std::string& id) { return std::ranges::find(dynamics.parts, id) != dynamics.parts.end(); });
            }))
            continue;
        for (const int n : sense)
            dynamics.ports.push_back(g.port("sense", n, dynamics));
        dynamics.ports.push_back(g.port("control", control, dynamics));
        dynamics.lowPriority = detector;
        dynamics.note = detector ? "the detector is already a closed-form part" : sense.size() > 1 ? "senses " + std::to_string(sense.size()) + " nets" : "";
        if (const auto others = std::ranges::count(found, std::string("dynamics"), &ProfileSection::type); others > 0)
            dynamics.id += std::to_string(others + 1);
        found.push_back(dynamics);
    }
}

void detectEq(const Graph& g, std::vector<ProfileSection>& found) {
    const auto& parts = g.parts;
    const int count = static_cast<int>(parts.size());
    Marks taken(count, false);
    for (const auto& section : found)
        for (const auto& id : section.parts)
            taken[std::ranges::find(parts, id, &SchematicComponent::id) - parts.begin()] = true;
    std::vector<int> controls;
    for (int i = 0; i < count; ++i) {
        const auto& p = parts[i];
        const auto internal = p.properties.find("internal");
        const bool bypass = p.type == "switch_res" && std::ranges::any_of(g.pins[i], [&](const auto& pin) { return pin.second == g.in; }) &&
                            std::ranges::any_of(g.pins[i], [&](const auto& pin) { return pin.second == g.out; });
        if ((p.type == "pot" || p.type == "varres" || p.type == "switch_res") && !g.links[i].empty() && !taken[i] && !bypass &&
            !p.properties.contains("enabledBy") && (internal == p.properties.end() || internal->second != "true"))
            controls.push_back(i);
    }
    if (controls.size() < 3 || g.in < 0 || g.out < 0)
        return;
    int first = g.in, last = g.out;
    Marks upstream(count, false), downstream(count, false);
    const auto cuts = g.separators(g.out);
    for (const int n : cuts)
        if (auto before = g.reach(g.in, g.only(n)); std::ranges::none_of(controls, [&](int i) { return before[i]; }))
            first = n, upstream = std::move(before);
    for (auto it = cuts.rbegin(); it != cuts.rend(); ++it)
        if (auto after = g.reach(g.out, g.only(*it)); std::ranges::none_of(controls, [&](int i) { return after[i]; }))
            last = *it, downstream = std::move(after);
    auto eq = candidate("eq", "eq");
    // A derived Lite needs a linear network: op-amps, and transistors only as followers (collector or
    // drain on the supply) that stay active; a transistor gain stage can saturate.
    Marks spans(count, false);
    bool reactive = false;
    for (int i = 0; i < count && eq.note.empty(); ++i) {
        spans[i] = !g.links[i].empty() && !upstream[i] && !downstream[i] && !taken[i] &&
                   std::ranges::any_of(g.links[i], [&](int n) { return n != last; });
        const auto& p = parts[i];
        const auto supplied = [&](const char* pin) { return !p.pins.contains(pin) || g.net(p.pins.at(pin)) < 0 || g.supply[g.net(p.pins.at(pin))]; };
        reactive = reactive || (spans[i] && (p.type == "cap" || p.type == "ind"));
        if (spans[i] && (p.type == "diode" || isTube(p.type) || p.type == "photores" || p.type == "vca" || p.type == "that2180" ||
                         p.type == "dbx200" || p.type == "ca3080" || isDetector(p.type) || p.type == "ne570" || p.type == "lm386" ||
                         (p.type == "bjt" && !supplied("collector")) || ((p.type == "jfet" || p.type == "mosfet") && !supplied("drain"))))
            eq.note = "not linear: " + p.id + " (" + p.type + ")";
    }
    if (eq.note.empty() && !reactive)
        eq.note = "no reactive part between the controls";
    if (eq.note.empty() && g.fill(eq, spans))
        eq.ports = {g.port("in", first, eq), g.port("out", last, eq)};
    found.push_back(eq);
}

} // namespace

std::vector<ProfileSection> LiveWDFDocument::detectedSections() const {
    // Without an input net there is nothing to detect, and a synth's graph is large.
    if (std::ranges::none_of(components, [input = inputNet()](const auto& part) { return std::ranges::any_of(part.pins, [&](const auto& pin) { return pin.second == input; }); }))
        return {};
    const Graph g(*this);
    std::vector<ProfileSection> found;
    if (g.in < 0 || g.out < 0)
        return found;
    detectAmp(*this, g, found);
    detectDynamics(g, found);
    if (std::ranges::none_of(found, [](const ProfileSection& s) { return s.type == "power-amp" && !s.parts.empty(); }))
        detectEq(g, found);
    return found;
}

std::set<std::string> LiveWDFDocument::supplyNets() const {
    const Graph g(*this, true);
    std::set<std::string> nets;
    for (const auto& [name, n] : g.netOf)
        if (g.supply[n])
            nets.insert(name);
    return nets;
}

} // namespace wdf

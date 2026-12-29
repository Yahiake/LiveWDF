#pragma once

// Directed Signal Flow Graph analysis for circuit stage partitioning.
//
// Identifies active devices (triodes, pentodes, BJTs, JFETs, MOSFETs, op-amps,
// diodes) and determines directed signal dependencies between them by
// traversing passive signal paths while strictly excluding power and DC rail
// nodes (GND, B+, VCC, etc.).
//
// Strongly Connected Components (SCCs) define co-solved stages (active devices
// with mutual feedback, such as shared-cathode pairs, long-tailed pairs,
// anti-parallel clippers, or active feedback loops).
//
// Feedforward cascades (e.g. multi-stage preamps like Mesa Mark IIC+,
// Marshall JCM800, Fender Bassman) have no directed reverse signal path;
// their SCCs are single-device stages evaluated in topological order.
//
// Cleanroom design inspired by directed flow principles in circuit analysis.

#include <algorithm>
#include <cctype>
#include <cmath>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "circuit/RootLayout.h"
#include "spice/Circuit.h"

namespace wdf {

/// An active element in the circuit graph.
struct FlowElement {
    RootKind kind = RootKind::Triode;
    int index = 0;              ///< Device index matching rootDevices_ order (0..nGroups-1)
    int compIndex = 0;          ///< Index in Circuit's component vector (e.g. tri[compIndex])
    std::string name;
    std::vector<std::string> inPins;
    std::vector<std::string> outPins;
    bool isBarrierInput = false;///< e.g. OpAmp inverting input acts as summing barrier
};

/// A partition stage: active devices that are mutually coupled (an SCC).
struct FlowStage {
    std::vector<int> devices;   ///< Indices into `FlowGraph::elements`
    bool hasFeedback = false;   ///< True if multi-device or device has self-feedback
};

/// Result of directed signal flow analysis.
struct FlowGraph {
    int numElements = 0;
    std::vector<FlowElement> elements;
    std::unordered_set<std::string> railNodes;
    std::vector<std::vector<int>> flowAdj;  ///< i -> j means i drives j
    std::vector<FlowStage> stages;          ///< Topologically ordered stages
    std::vector<int> stageOfDevice;         ///< device index -> stage index
};

namespace detail {

inline bool isRailName(const std::string& name) {
    if (name.empty())
        return false;
    if (name == "0" || name == "gnd" || name == "GND" || name == "ground")
        return true;
    std::string lower;
    lower.reserve(name.size());
    for (char c : name)
        lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    return lower == "vcc" || lower == "vdd" || lower == "vee" ||
           lower == "vss" || lower == "b+" || lower == "bplus" ||
           lower == "rail" || lower.rfind("rail_", 0) == 0;
}

inline std::unordered_set<std::string> findRailNodes(const Circuit& c) {
    std::unordered_set<std::string> rails;
    rails.insert("0");
    rails.insert("gnd");
    rails.insert("GND");
    rails.insert("ground");

    auto isGroundNode = [&](const std::string& name) {
        return name == "0" || name == "gnd" || name == "GND" || name == "ground";
    };

    // Any node with explicit rail naming
    for (const auto& s : c.src) {
        if (isRailName(s.a)) rails.insert(s.a);
        if (isRailName(s.b)) rails.insert(s.b);
        // DC voltage sources referenced to ground define rail potentials
        if (isGroundNode(s.b)) {
            if (std::abs(s.dc) > 1e-6)
                rails.insert(s.a);
        } else if (isGroundNode(s.a)) {
            if (std::abs(s.dc) > 1e-6)
                rails.insert(s.b);
        }
    }
    for (const auto& r : c.res) {
        if (isRailName(r.a)) rails.insert(r.a);
        if (isRailName(r.b)) rails.insert(r.b);
    }
    for (const auto& cap : c.cap) {
        if (isRailName(cap.a)) rails.insert(cap.a);
        if (isRailName(cap.b)) rails.insert(cap.b);
    }

    // Iteratively discover decoupled power supply rails:
    // A node with a large bypass capacitor (C >= 0.5 uF) to ground or a rail,
    // AND connected to an active rail via a resistor or DC supply,
    // is an AC virtual ground / power supply rail.
    bool changed = true;
    while (changed) {
        changed = false;
        for (const auto& s : c.src) {
            if (std::abs(s.dc) > 1e-6) {
                if (rails.count(s.b) && !rails.count(s.a)) {
                    rails.insert(s.a);
                    changed = true;
                } else if (rails.count(s.a) && !rails.count(s.b)) {
                    rails.insert(s.b);
                    changed = true;
                }
            }
        }
        for (const auto& cap : c.cap) {
            if (cap.value < 0.5e-6) continue;
            std::string node;
            if (isGroundNode(cap.b) || rails.count(cap.b)) node = cap.a;
            else if (isGroundNode(cap.a) || rails.count(cap.a)) node = cap.b;
            if (node.empty() || rails.count(node) > 0) continue;

            for (const auto& r : c.res) {
                if ((r.a == node && rails.count(r.b)) ||
                    (r.b == node && rails.count(r.a))) {
                    rails.insert(node);
                    changed = true;
                    break;
                }
            }
        }
    }

    return rails;
}

}  // namespace detail

/// For each device, in `RootLayout` order, the part of the circuit it is left in once every open throw is cut.
/// Ground and nodes held by a source connect nothing.
inline std::vector<int> partsBehindOpenThrows(const Circuit& c) {
    std::unordered_map<std::string, int> ids;
    std::vector<int> part;
    std::unordered_set<std::string> held{kGroundName};
    for (const auto& s : c.src)
        if (s.a == kGroundName || s.b == kGroundName)
            held.insert({s.a, s.b});
    const auto find = [&](int i) { while (part[i] != i) i = part[i] = part[part[i]]; return i; };
    const auto at = [&](const std::string& node) {
        const auto [it, fresh] = ids.try_emplace(node, static_cast<int>(part.size()));
        if (fresh) part.push_back(it->second);
        return it->second;
    };
    const auto join = [&](const auto& nodes) {
        int first = -1;
        for (const auto& n : nodes)
            if (const std::string node(n); !held.contains(node)) {
                const int i = find(at(node));
                part[i] = first = first < 0 ? i : find(first);
            }
        return first;
    };
    using Pair = std::array<std::string_view, 2>;
    for (const auto& e : c.res)
        if (e.value < kOpenThrowOhms) join(Pair{e.a, e.b});
    for (const auto& e : c.cap) join(Pair{e.a, e.b});
    for (const auto& e : c.isrc) join(Pair{e.a, e.b});
    for (const auto& e : c.src) join(Pair{e.a, e.b});
    for (const auto& e : c.vcvs) join(std::array<std::string_view, 4>{e.outA, e.outB, e.inA, e.inB});
    for (const auto& e : c.ind) join(Pair{e.a, e.b});
    for (const auto& m : c.mutual) {
        std::vector<std::string_view> nodes;
        for (const auto& e : c.ind)
            if (std::ranges::find(m.indNames, e.name) != m.indNames.end()) nodes.insert(nodes.end(), {e.a, e.b});
        join(nodes);
    }
    std::vector<int> device;
    RootDevices::forEach([&]<class D>(D) {
        for (const auto& e : c.of<D>()) device.push_back(join(D::nodes(e)));
    });
    for (int& d : device)
        if (d >= 0) d = find(d);
    return device;
}

/// Analyze the directed signal flow of a Circuit.
/// Matches the exact device order of `RootLayout` / `EngineCore::rootDevices_`.
inline FlowGraph analyzeSignalFlow(const Circuit& c) {
    FlowGraph fg;
    fg.railNodes = detail::findRailNodes(c);

    auto isRail = [&](const std::string& node) -> bool {
        return fg.railNodes.count(node) > 0 || detail::isRailName(node);
    };

    // 1. Collect active elements in the order established by buildRootLayout.
    int elementIdx = 0;
    int kind = 0;
    RootDevices::forEach([&]<class D>(D) {
        const auto& list = c.of<D>();
        for (int i = 0; i < static_cast<int>(list.size()); ++i) {
            const auto& e = list[static_cast<size_t>(i)];
            auto pins = D::flow(e, isRail);
            FlowElement el;
            el.kind = static_cast<RootKind>(kind);
            el.index = elementIdx++;
            el.compIndex = i;
            el.name = e.name.empty() ? (std::string(D::prefix) + std::to_string(i)) : e.name;
            el.inPins = std::move(pins.in);
            el.outPins = std::move(pins.out);
            el.isBarrierInput = pins.barrierInput;
            fg.elements.push_back(std::move(el));
        }
        ++kind;
    });

    fg.numElements = elementIdx;
    fg.flowAdj.assign(static_cast<size_t>(fg.numElements), {});

    if (fg.numElements == 0)
        return fg;

    // 2. Build passive signal adjacency graph:
    // Exclude all rail nodes so power supply rails never leak reverse signal paths.
    std::unordered_map<std::string, std::vector<std::string>> passiveAdj;
    auto addPassiveEdge = [&](const std::string& u, const std::string& v) {
        if (u.empty() || v.empty() || u == v)
            return;
        if (isRail(u) || isRail(v))
            return;
        passiveAdj[u].push_back(v);
        passiveAdj[v].push_back(u);
    };

    for (const auto& r : c.res) addPassiveEdge(r.a, r.b);
    for (const auto& cap : c.cap) addPassiveEdge(cap.a, cap.b);
    for (const auto& ind : c.ind) addPassiveEdge(ind.a, ind.b);
    for (const auto& vr : c.varRes) addPassiveEdge(vr.a, vr.b);
    for (const auto& pot : c.pots) {
        addPassiveEdge(pot.n1, pot.wiper);
        addPassiveEdge(pot.wiper, pot.n2);
        addPassiveEdge(pot.n1, pot.n2);
    }
    // Coupled inductors / transformers:
    for (const auto& m : c.mutual) {
        std::vector<std::pair<std::string, std::string>> indPorts;
        for (const auto& iname : m.indNames) {
            for (const auto& ind : c.ind) {
                if (ind.name == iname) {
                    indPorts.push_back({ind.a, ind.b});
                    break;
                }
            }
        }
        for (size_t p1 = 0; p1 < indPorts.size(); ++p1) {
            for (size_t p2 = p1 + 1; p2 < indPorts.size(); ++p2) {
                addPassiveEdge(indPorts[p1].first, indPorts[p2].first);
                addPassiveEdge(indPorts[p1].first, indPorts[p2].second);
                addPassiveEdge(indPorts[p1].second, indPorts[p2].first);
                addPassiveEdge(indPorts[p1].second, indPorts[p2].second);
            }
        }
    }

    // 3. For each active element i, find which active elements j are reachable:
    for (int i = 0; i < fg.numElements; ++i) {
        const auto& elemI = fg.elements[static_cast<size_t>(i)];

        // Output nodes of OTHER active amplifying elements are blocked (prevents traversing
        // backwards through an active output into an upstream stage).
        // Diodes and controlled resistors are non-unilateral passive junctions;
        // they must never block signal propagation through the passive network.
        // Barrier inputs (op-amp inverting inputs) of other elements are also blocked.
        std::unordered_set<std::string> blocked;
        // Output nodes of other active amplifying elements are barriers:
        for (int j = 0; j < fg.numElements; ++j) {
            if (i == j)
                continue;
            const auto& elemJ = fg.elements[static_cast<size_t>(j)];
            if (elemJ.kind == RootKind::Diode || elemJ.kind == RootKind::ControlledRes)
                continue;
            for (const auto& outPin : elemJ.outPins) {
                if (!isRail(outPin))
                    blocked.insert(outPin);
            }
        }
        // Barrier inputs of ALL active elements (op-amp inputs, grids, gates)
        // are high-impedance inputs. Signal enters them, but does not conduct
        // backwards through them into preceding stages.
        for (int j = 0; j < fg.numElements; ++j) {
            const auto& elemJ = fg.elements[static_cast<size_t>(j)];
            if (elemJ.isBarrierInput) {
                for (const auto& inPin : elemJ.inPins) {
                    if (!isRail(inPin))
                        blocked.insert(inPin);
                }
            }
        }
        // VCVS buffer outputs are also unilateral barriers:
        for (const auto& v : c.vcvs) {
            if (!isRail(v.outA))
                blocked.insert(v.outA);
        }

        // BFS from element i's output pins
        std::unordered_set<std::string> visited;
        std::queue<std::string> q;

        for (const auto& outPin : elemI.outPins) {
            if (!isRail(outPin) && !visited.count(outPin)) {
                visited.insert(outPin);
                q.push(outPin);
            }
        }

        while (!q.empty()) {
            std::string curr = q.front();
            q.pop();

            // Forward traversal across linear VCVS buffers:
            for (const auto& v : c.vcvs) {
                if (curr == v.inA || (!isRail(v.inB) && curr == v.inB)) {
                    if (!isRail(v.outA) && !visited.count(v.outA)) {
                        visited.insert(v.outA);
                        q.push(v.outA);
                    }
                }
            }

            auto it = passiveAdj.find(curr);
            if (it == passiveAdj.end())
                continue;

            for (const auto& next : it->second) {
                if (visited.count(next))
                    continue;
                visited.insert(next);
                // Do not expand through blocked nodes
                if (blocked.count(next))
                    continue;
                q.push(next);
            }
        }

        // Check which other elements j receive signal from element i
        for (int j = 0; j < fg.numElements; ++j) {
            if (i == j)
                continue;
            const auto& elemJ = fg.elements[static_cast<size_t>(j)];

            // Direct terminal sharing outside rails (e.g. shared cathode)
            bool sharedTerminal = false;
            for (const auto& pI : elemI.outPins) {
                if (isRail(pI)) continue;
                for (const auto& pJ : elemJ.outPins) {
                    if (!isRail(pJ) && pI == pJ) {
                        sharedTerminal = true;
                        break;
                    }
                }
                if (sharedTerminal) break;
            }
            // A diode or controlled resistor reaching an output through parts loads it the same way (a clipper on a drain).
            if ((elemI.kind == RootKind::Diode || elemI.kind == RootKind::ControlledRes) &&
                std::ranges::any_of(elemJ.outPins, [&](const std::string& p) { return !isRail(p) && visited.count(p); }))
                sharedTerminal = true;

            if (sharedTerminal) {
                fg.flowAdj[static_cast<size_t>(i)].push_back(j);
                continue;
            }

            // Path through passive network to element j's input
            bool inputReached = false;
            for (const auto& inPin : elemJ.inPins) {
                if (visited.count(inPin)) {
                    inputReached = true;
                    break;
                }
            }
            if (inputReached) {
                fg.flowAdj[static_cast<size_t>(i)].push_back(j);
            }
        }
    }

    // 4. Tarjan's Strongly Connected Components (SCC) algorithm:
    int n = fg.numElements;
    int indexCounter = 0;
    std::vector<int> index(static_cast<size_t>(n), -1);
    std::vector<int> lowlink(static_cast<size_t>(n), -1);
    std::vector<bool> onStack(static_cast<size_t>(n), false);
    std::vector<int> stack;
    std::vector<std::vector<int>> sccs;

    auto strongConnect = [&](auto& self, int u) -> void {
        index[static_cast<size_t>(u)] = indexCounter;
        lowlink[static_cast<size_t>(u)] = indexCounter;
        ++indexCounter;
        stack.push_back(u);
        onStack[static_cast<size_t>(u)] = true;

        for (int v : fg.flowAdj[static_cast<size_t>(u)]) {
            if (index[static_cast<size_t>(v)] == -1) {
                self(self, v);
                lowlink[static_cast<size_t>(u)] =
                    std::min(lowlink[static_cast<size_t>(u)], lowlink[static_cast<size_t>(v)]);
            } else if (onStack[static_cast<size_t>(v)]) {
                lowlink[static_cast<size_t>(u)] =
                    std::min(lowlink[static_cast<size_t>(u)], index[static_cast<size_t>(v)]);
            }
        }

        if (lowlink[static_cast<size_t>(u)] == index[static_cast<size_t>(u)]) {
            std::vector<int> scc;
            for (;;) {
                int w = stack.back();
                stack.pop_back();
                onStack[static_cast<size_t>(w)] = false;
                scc.push_back(w);
                if (w == u)
                    break;
            }
            sccs.push_back(std::move(scc));
        }
    };

    for (int u = 0; u < n; ++u) {
        if (index[static_cast<size_t>(u)] == -1)
            strongConnect(strongConnect, u);
    }

    // 5. Build stage DAG of SCCs and topologically sort:
    int numSccs = static_cast<int>(sccs.size());
    std::vector<int> sccOf(static_cast<size_t>(n), -1);
    for (int s = 0; s < numSccs; ++s) {
        for (int dev : sccs[static_cast<size_t>(s)])
            sccOf[static_cast<size_t>(dev)] = s;
    }

    std::vector<std::vector<int>> dagAdj(static_cast<size_t>(numSccs));
    std::vector<int> inDegree(static_cast<size_t>(numSccs), 0);

    for (int u = 0; u < n; ++u) {
        int su = sccOf[static_cast<size_t>(u)];
        for (int v : fg.flowAdj[static_cast<size_t>(u)]) {
            int sv = sccOf[static_cast<size_t>(v)];
            if (su != sv) {
                // Edge su -> sv (su drives sv)
                if (std::find(dagAdj[static_cast<size_t>(su)].begin(),
                              dagAdj[static_cast<size_t>(su)].end(), sv) ==
                    dagAdj[static_cast<size_t>(su)].end()) {
                    dagAdj[static_cast<size_t>(su)].push_back(sv);
                    ++inDegree[static_cast<size_t>(sv)];
                }
            }
        }
    }

    // Kahn's algorithm for topological sort:
    std::queue<int> topoQ;
    for (int s = 0; s < numSccs; ++s) {
        if (inDegree[static_cast<size_t>(s)] == 0)
            topoQ.push(s);
    }

    std::vector<int> topoOrder;
    while (!topoQ.empty()) {
        int u = topoQ.front();
        topoQ.pop();
        topoOrder.push_back(u);

        for (int v : dagAdj[static_cast<size_t>(u)]) {
            if (--inDegree[static_cast<size_t>(v)] == 0)
                topoQ.push(v);
        }
    }

    // In case of disconnected or tie DAG, ensure all SCCs are included
    if (static_cast<int>(topoOrder.size()) < numSccs) {
        for (int s = 0; s < numSccs; ++s) {
            if (std::find(topoOrder.begin(), topoOrder.end(), s) == topoOrder.end())
                topoOrder.push_back(s);
        }
    }

    fg.stages.resize(static_cast<size_t>(numSccs));
    fg.stageOfDevice.assign(static_cast<size_t>(n), -1);

    for (size_t sIdx = 0; sIdx < topoOrder.size(); ++sIdx) {
        int originalScc = topoOrder[sIdx];
        FlowStage stage;
        stage.devices = std::move(sccs[static_cast<size_t>(originalScc)]);
        // Sort devices within stage for deterministic order
        std::sort(stage.devices.begin(), stage.devices.end());
        stage.hasFeedback = (stage.devices.size() > 1);
        for (int dev : stage.devices)
            fg.stageOfDevice[static_cast<size_t>(dev)] = static_cast<int>(sIdx);
        fg.stages[sIdx] = std::move(stage);
    }

    return fg;
}

}  // namespace wdf

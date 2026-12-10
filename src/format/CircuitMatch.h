#pragma once

// Structures found in a circuit by rules, not walks. A rule is a list of typed part terms whose terminals bind net variables
// shared across terms (SubGemini's subcircuit match), plus a `where` hook for what shape alone cannot say, such as reachability
// (TableGen's predicates). The matcher backtracks over the terms and returns every set of captures. A rewrite is the same rule
// with a result built from the captures (MLIR's declarative rewrites). Prior art: ~/Documents/livewdf-design/research/
// circuit-pattern-matching-2026-12-10.md. The matcher and the relations see the circuit only through View; view() is the one
// adapter that knows part kinds and what their terminals do.
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace wdf {
struct LiveWDFDocument;
}

namespace wdf::match {

// What a terminal does: signal enters (in) or leaves (out) by it, a control pin the audio never leaves by, a voltage output
// (drives), a current output (current), a supply pin (rail)
enum Flag { in = 1, out = 2, control = 4, drives = 8, current = 16, rail = 32 };

struct View {
    struct Pin {
        std::string name;
        int flags = 0, net = -1;
    };
    struct Part {
        std::string id, kind, label;
        std::vector<Pin> pins;
        std::map<std::string, double> values;
        bool circuit = true, active = false, source = false, user = false;  // source: a time-varying source
    };
    std::vector<Part> parts;
    std::vector<std::vector<int>> on;  // net -> circuit parts with a pin on it
    std::vector<bool> supply;          // rails, ground and the filter nodes fed from them
    int in = -1, out = -1, ground = -1;

    bool links(const Pin& pin, int part) const { return parts[part].circuit && !supply[pin.net] && !(pin.flags & rail); }
    // a net with 1 uF or more to ground or supply: a bias or reference node, it carries no signal on
    std::vector<bool> held() const;
    // nets the jacks reach, never leaving a part by a control pin, never through a held net
    std::vector<bool> heard() const;
    // distance of each net the signal reaches from `from` (-1: not), an active part only from an input to an output terminal,
    // a passive both ways but never into a driven or held net nor out of an input-only one; `order` gets the nets in reach order
    std::vector<int> reach(int from, const std::vector<bool>& avoidParts = {}, int avoidNet = -1, std::vector<int>* order = nullptr) const;
    // nets of the unheard groups that drive something and are not fed from the audio: the oscillators
    std::vector<bool> oscillating() const;
    // the unheard side from these nets: parts touching no heard net, and the supply network they hang on
    std::vector<int> side(const std::vector<int>& nets) const;
    // "part:pin" on the net, from the given parts in order, a resistor or capacitor first
    std::string pinOn(int net, const std::vector<int>& among) const;
    int part(const std::string& id) const;
    int net(int part, const std::string& pin) const;
};

View view(const LiveWDFDocument& document);

// A part of one of the kinds whose terminals bind net variables: a terminal by name, "@control" / "@in" / "@out" by what it
// does, "@any" any of them.
struct Term {
    std::string name;
    std::set<std::string> kinds;
    std::vector<std::pair<std::string, std::string>> pins;
};
struct Match {
    std::map<std::string, int> parts, nets;
};
struct Rule {
    std::vector<Term> terms;
    std::function<bool(const Match&)> where = {};
};
std::vector<Match> find(const View& view, const Rule& rule);

}  // namespace wdf::match

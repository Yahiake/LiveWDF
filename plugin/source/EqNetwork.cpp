#include "EqNetwork.h"

#include "format/Json.h"
#include "wdf/Engine.h"

#include <algorithm>
#include <numbers>

namespace livewdf {
namespace {

using wdf::json::Value;

const char* taperName(wdf::PotTaper taper) {
    return taper == wdf::PotTaper::Log ? "Log" : taper == wdf::PotTaper::RevLog ? "RevLog" : taper == wdf::PotTaper::W ? "W" : "Linear";
}

} // namespace

std::optional<EqNetwork> EqNetwork::of(const wdf::Circuit& circuit, const std::vector<double>& sources, size_t input, int output, std::string& error) try {
    const auto folded = wdf::foldDiodeStacks(circuit); // as an engine numbers its controls
    size_t others = folded.isrc.size() + folded.bucketBrigades.size() + folded.rmsDetectors.size()
        + folded.dbx200Biases.size();
    wdf::RootDevices::forEach([&]<class D>(D) { others += std::is_same_v<D, wdf::OpAmpDevice> ? 0 : folded.of<D>().size(); });
    if (others > 0 || folded.hasClassABOutputs()) {
        error = "a part's small signal is not in the network";
        return std::nullopt;
    }
    const auto compiled = wdf::compile(folded, sources);
    const auto port = [&](const wdf::Port& from) { return Port{from.a, from.b, wdf::evalOff(from.off, sources.data()), from.off[input + 1]}; };
    EqNetwork network;
    network.nodes_ = compiled.N;
    network.output_ = output;
    const auto take = [&](std::vector<Part>& to, const auto& ports, const auto& parts) {
        for (size_t i = 0; i < ports.size(); ++i)
            to.push_back({parts[i].name, port(ports[i].first), ports[i].second});
    };
    take(network.resistors_, compiled.res, folded.res);
    take(network.capacitors_, compiled.cap, folded.cap);
    take(network.inductors_, compiled.ind, folded.ind);
    for (const auto& source : compiled.vcvs) {
        auto out = port(source.outPort);
        const auto in = port(source.inPort);
        out.offset -= source.gain * in.offset;
        out.input -= source.gain * in.input;
        network.sources_.push_back({source.name, out, in.a, in.b, source.gain, source.ro});
    }
    for (const auto& group : compiled.mutual) {
        std::vector<double> henries;
        for (const int i : group.indIndices)
            henries.push_back(compiled.ind[static_cast<size_t>(i)].second);
        const auto conductance = (group.L.empty() ? wdf::CoupledInductorMatrices(henries, group.k, .5) : wdf::CoupledInductorMatrices(group.L, .5)).G; // the inverse at half a hertz
        for (size_t i = 0; i < henries.size(); ++i)
            for (size_t j = 0; j < henries.size(); ++j)
                if (i == j) network.inductors_[static_cast<size_t>(group.indIndices[i])].value = 1. / conductance[i][i];
                else network.couplings_.push_back({group.indIndices[i], group.indIndices[j], conductance[i][j]});
    }
    for (const auto& opAmp : compiled.of<wdf::OpAmpDevice>()) {
        const auto& m = opAmp.model;
        const auto out = port(opAmp.port[0]), positive = port(opAmp.port[1]), negative = port(opAmp.port[2]);
        if (out.a < 0) {
            error = opAmp.name + " drives a supply";
            return std::nullopt;
        }
        network.opAmps_.push_back({opAmp.name, out.a, {positive.a, negative.a, positive.offset - negative.offset, positive.input - negative.input},
                                   m.openLoopGain, m.audioGainBandwidth(), m.outputImpedance, m.railLow(), m.railHigh()});
    }
    network.pots_ = folded.pots;
    network.varRes_ = folded.varRes;
    return network;
} catch (const std::exception& e) {
    error = e.what();
    return std::nullopt;
}

bool EqNetwork::sameTapers(const wdf::Circuit& circuit) const {
    const auto same = [](const auto& a, const auto& b) { return a.taper == b.taper; };
    return std::ranges::equal(pots_, circuit.pots, same) && std::ranges::equal(varRes_, circuit.varRes, same);
}

std::optional<EqNetwork> EqNetwork::load(const std::string& json) {
    Value root;
    std::string error;
    if (!Value::parse(json, root, error) || root["kind"].asString() != "eq-network")
        return std::nullopt;
    EqNetwork network;
    network.fingerprint = root["fingerprint"].asString();
    network.nodes_ = root["nodes"].asInt();
    network.output_ = root["output"].asInt(-1);
    bool valid = network.output_ >= 0 && network.output_ < network.nodes_;
    const auto port = [&](const Value& from) {
        const Port to{from["a"].asInt(-1), from["b"].asInt(-1), from["offset"].asDouble(), from["input"].asDouble()};
        valid &= std::max(to.a, to.b) < network.nodes_ && std::min(to.a, to.b) >= -1;
        return to;
    };
    for (auto [to, key] : {std::pair{&network.resistors_, "resistors"}, {&network.capacitors_, "capacitors"}, {&network.inductors_, "inductors"}})
        for (const auto& part : root[key].arrVal) {
            to->push_back({part["name"].asString(), port(part), part["value"].asDouble()});
            valid &= to->back().value > 0.;
        }
    for (const auto& part : root["op_amps"].arrVal) {
        network.opAmps_.push_back({part["name"].asString(), part["out"].asInt(-1), port(part), part["gain"].asDouble(), part["bandwidth"].asDouble(),
                                   part["ohms"].asDouble(), part["low"].asDouble(), part["high"].asDouble()});
        const auto& opAmp = network.opAmps_.back();
        valid &= opAmp.out >= 0 && opAmp.out < network.nodes_ && opAmp.gain >= 1. && opAmp.ohms > 0.;
    }
    for (const auto& part : root["sources"].arrVal) {
        network.sources_.push_back({part["name"].asString(), port(part), part["positive"].asInt(-1), part["negative"].asInt(-1), part["gain"].asDouble(), part["ohms"].asDouble()});
        const auto& source = network.sources_.back();
        valid &= std::max(source.positive, source.negative) < network.nodes_ && std::min(source.positive, source.negative) >= -1 && source.ohms > 0.;
    }
    for (const auto& pair : root["couplings"].arrVal) {
        network.couplings_.push_back({pair["from"].asInt(-1), pair["to"].asInt(-1), pair["per_henry"].asDouble()});
        const auto& coupling = network.couplings_.back();
        valid &= std::min(coupling.from, coupling.to) >= 0 && std::max(coupling.from, coupling.to) < static_cast<int>(network.inductors_.size());
    }
    for (const auto& part : root["pots"].arrVal) {
        auto& pot = network.pots_.emplace_back();
        pot.name = part["name"].asString();
        pot.totalResistance = part["ohms"].asDouble();
        pot.taper = wdf::potTaperNamed(part["taper"].asString());
        pot.taperMid = part["taper_mid"].asDouble();
        pot.tapAt = part["tap_at"].asDouble();
        pot.tap = part["tap_at"].isNumber() ? "tap" : "";
    }
    for (const auto& part : root["rheostats"].arrVal) {
        auto& rheostat = network.varRes_.emplace_back();
        rheostat.name = part["name"].asString();
        rheostat.maxResistance = part["ohms"].asDouble();
        rheostat.taper = wdf::potTaperNamed(part["taper"].asString());
        rheostat.taperMid = part["taper_mid"].asDouble();
    }
    return valid ? std::optional(std::move(network)) : std::nullopt;
}

// One part a line, so a changed circuit reads as such in a diff.
std::string EqNetwork::json() const {
    std::string text = "{\n  \"kind\": \"eq-network\",\n  \"fingerprint\": \"" + fingerprint + "\",\n  \"nodes\": " + std::to_string(nodes_)
        + ",\n  \"output\": " + std::to_string(output_);
    const auto list = [&](const char* key, const auto& parts, const auto& write) {
        text += std::string(",\n  \"") + key + "\": [";
        for (size_t i = 0; i < parts.size(); ++i) {
            Value line(wdf::json::Type::Object);
            if constexpr (requires { parts[i].name; }) line["name"] = parts[i].name;
            write(parts[i], line);
            auto part = line.serialize(0);
            std::erase(part, '\n');
            text += (i ? ",\n    " : "\n    ") + part;
        }
        text += "\n  ]";
    };
    const auto port = [](const Port& from, Value& line) {
        line["a"] = from.a;
        line["b"] = from.b;
        if (from.offset != 0.) line["offset"] = from.offset;
        if (from.input != 0.) line["input"] = from.input;
    };
    const auto part = [&](const Part& from, Value& line) {
        port(from.port, line);
        line["value"] = from.value;
    };
    list("resistors", resistors_, part);
    list("capacitors", capacitors_, part);
    list("inductors", inductors_, part);
    list("op_amps", opAmps_, [&](const OpAmp& from, Value& line) {
        port(from.pins, line);
        line["out"] = from.out;
        line["gain"] = from.gain;
        line["bandwidth"] = from.bandwidth;
        line["ohms"] = from.ohms;
        line["low"] = from.low;
        line["high"] = from.high;
    });
    if (!sources_.empty()) list("sources", sources_, [&](const Source& from, Value& line) {
        port(from.out, line);
        line["positive"] = from.positive;
        line["negative"] = from.negative;
        line["gain"] = from.gain;
        line["ohms"] = from.ohms;
    });
    if (!couplings_.empty()) list("couplings", couplings_, [](const Coupling& from, Value& line) {
        line["from"] = from.from;
        line["to"] = from.to;
        line["per_henry"] = from.perHenry;
    });
    const auto law = [](double ohms, const auto& from, Value& line) {
        line["ohms"] = ohms;
        line["taper"] = taperName(from.taper);
        line["taper_mid"] = from.taperMid;
    };
    list("pots", pots_, [&](const wdf::Pot& from, Value& line) {
        law(from.totalResistance, from, line);
        if (!from.tap.empty()) line["tap_at"] = from.tapAt;
    });
    list("rheostats", varRes_, [&](const wdf::VarRes& from, Value& line) { law(from.maxResistance, from, line); });
    return text + "\n}\n";
}

std::optional<LinearStep> EqNetwork::at(double rate, const Moves& pots, const Moves& varRes, const Moves& resistors, std::string& error) const {
    std::vector<double> ohms;
    for (const auto& part : resistors_)
        ohms.push_back(part.value);
    const auto named = [&](const std::string& name) -> double& {
        return ohms.at(static_cast<size_t>(std::ranges::find(resistors_, name, &Part::name) - resistors_.begin()));
    };
    for (const auto& [index, position] : pots) {
        auto pot = pots_.at(static_cast<size_t>(index));
        pot.position = position;
        const auto segments = pot.segments();
        for (int k = 0; k < pot.segmentCount(); ++k)
            named(pot.segmentName(k)) = segments[static_cast<size_t>(k)];
    }
    for (const auto& [index, position] : varRes) {
        const auto& r = varRes_.at(static_cast<size_t>(index));
        named(r.name) = wdf::VarRes::resistance(r.maxResistance, position, r.taper, r.taperMid);
    }
    for (const auto& [index, value] : resistors)
        ohms.at(static_cast<size_t>(index)) = value;

    // A state's wave stands behind its conductance and an op-amp's pole behind its output's, so every column but the
    // input's drives one port. At DC the one column holds what the supplies drive.
    const size_t caps = capacitors_.size(), poles = caps + inductors_.size(), n = poles + opAmps_.size(), nodes = static_cast<size_t>(nodes_);
    const auto lag = [&](const OpAmp& opAmp) { return std::min(1., 2. * std::numbers::pi * opAmp.bandwidth / opAmp.gain / rate); };
    const auto solve = [&](bool dc) -> std::optional<wdf::Dense> {
        const size_t input = dc ? 0 : n;
        wdf::Dense y(nodes, std::vector<double>(nodes)), x(nodes, std::vector<double>(input + 1));
        std::vector<wdf::ElemPort> joined;
        const auto entry = [&](wdf::Dense& m, int row, size_t column, double value) {
            if (row >= 0) m[static_cast<size_t>(row)][column] += value;
        };
        const auto conduct = [&](int a, int b, int to, double g) { // from a to b, by the volts at `to`
            if (to >= 0) entry(y, a, static_cast<size_t>(to), g), entry(y, b, static_cast<size_t>(to), -g);
        };
        const auto drive = [&](const Port& port, size_t column, double amps) { entry(x, port.a, column, amps), entry(x, port.b, column, -amps); };
        const auto join = [&](const Port& port, double g) {
            joined.push_back({port.a, port.b, g});
            conduct(port.a, port.b, port.a, g);
            conduct(port.a, port.b, port.b, -g);
            drive(port, input, -g * (dc ? port.offset : port.input));
        };
        for (size_t i = 0; i < ohms.size(); ++i)
            join(resistors_[i].port, 1. / ohms[i]);
        for (size_t i = 0; i < caps && !dc; ++i) {
            const double g = 2. * capacitors_[i].value * rate;
            join(capacitors_[i].port, g);
            drive(capacitors_[i].port, i, g);
        }
        for (size_t i = caps; i < poles; ++i) {
            const auto& [name, port, henries] = inductors_[i - caps];
            const double g = dc ? 1. / wdf::kIndDcR : 1. / (2. * henries * rate);
            join(port, g);
            if (!dc) drive(port, i, -g);
        }
        for (const auto& [from, to, perHenry] : couplings_) {
            if (dc)
                break;
            const auto &driven = inductors_[static_cast<size_t>(from)].port, &by = inductors_[static_cast<size_t>(to)].port;
            const double g = perHenry / (2. * rate);
            conduct(driven.a, driven.b, by.a, g);
            conduct(driven.a, driven.b, by.b, -g);
            drive(driven, caps + static_cast<size_t>(to), -g);
            drive(driven, input, -g * by.input);
        }
        for (const auto& source : sources_) {
            join(source.out, 1. / source.ohms);
            conduct(source.out.a, source.out.b, source.positive, -source.gain / source.ohms);
            conduct(source.out.a, source.out.b, source.negative, source.gain / source.ohms);
        }
        for (size_t i = poles; i < n; ++i) {
            const auto& opAmp = opAmps_[i - poles];
            const Port out{opAmp.out};
            const double g = 1. / opAmp.ohms, keep = 1. / (1. + lag(opAmp)), gain = dc ? opAmp.gain : lag(opAmp) * keep * opAmp.gain;
            join(out, g);
            conduct(out.a, -1, opAmp.pins.a, -gain * g);
            conduct(out.a, -1, opAmp.pins.b, gain * g);
            drive(out, input, gain * g * (dc ? opAmp.pins.offset : opAmp.pins.input));
            if (!dc) drive(out, i, keep * g);
        }
        for (const int node : wdf::floatingNodes(joined, nodes_))
            conduct(node, -1, node, 1e-12);
        return wdf::solveInPlace(y, x) ? std::optional(std::move(x)) : std::nullopt;
    };
    const auto bias = solve(true), small = solve(false);
    if (!bias || !small) {
        error = "the network has no solution at these settings";
        return std::nullopt;
    }
    const auto across = [](const wdf::Dense& volts, const Port& port, size_t column) {
        return (port.a >= 0 ? volts[static_cast<size_t>(port.a)][column] : 0.) - (port.b >= 0 ? volts[static_cast<size_t>(port.b)][column] : 0.);
    };
    LinearStep step{n, std::vector<double>((n + 1) * (n + 1)), (*bias)[static_cast<size_t>(output_)][0], {}};
    for (const auto& opAmp : opAmps_) {
        const double pole = opAmp.gain * (across(*bias, opAmp.pins, 0) + opAmp.pins.offset);
        if (pole <= opAmp.low || pole >= opAmp.high) {
            error = opAmp.name + " rests on its rail";
            return std::nullopt;
        }
        step.rails.push_back({opAmp.name, opAmp.low - pole, opAmp.high - pole});
    }
    for (size_t column = 0; column <= n; ++column) {
        const auto volts = [&](const Port& port) { return across(*small, port, column) + (column == n ? port.input : 0.); };
        const auto row = [&](size_t r) -> double& { return step.jacobian[r * (n + 1) + column]; };
        for (size_t i = 0; i < caps; ++i)
            row(i) = 2. * volts(capacitors_[i].port) - (i == column ? 1. : 0.);
        for (size_t i = caps; i < poles; ++i)
            row(i) = 2. * volts(inductors_[i - caps].port) + (i == column ? 1. : 0.);
        for (size_t i = poles; i < n; ++i) {
            const auto& opAmp = opAmps_[i - poles];
            row(i) = (lag(opAmp) * opAmp.gain * volts(opAmp.pins) + (i == column ? 1. : 0.)) / (1. + lag(opAmp));
        }
        row(n) = (*small)[static_cast<size_t>(output_)][column];
    }
    return step;
}

} // namespace livewdf

// Exports a LiveWDF circuit's Full engine to the GP-50 control CPU's float kernel (full.h), checks the kernel against
// the desktop engine at the Preview stop on the guitar DI, and prints one cost-table row.
//
//   livewdf_gp50_full_export <schematic.livewdf> <DI.wav> [--preamp] [--header out.h] [--probe out.h] [--max-null-db dB]
//                            [--render out.f32] [--block-iterations N]
//
// The row is: device,K,currents,ports,states,nodes,devices,iterations per sample,worst iterations per block,misses,
// null dB at recorded level,null dB at +12 dB; or the device, its structure and why it cannot export. --render writes
// the kernel's output for the DI at recorded level in full-scale samples, as the desktop renders it; all of it with at
// most N Newton steps in a block of 64.
#include "format/LiveWDFFile.h"
#include "format/MainsSupply.h"
#include "format/PortImpedance.h"
#include "wdf/Engine.h"

#include "full.h"
#include <functional>
// The host's first plan pass finds the window of each law's table the playing reaches.
static std::map<const void*, std::pair<float, float>> planRange;
#define PLAN_RANGE static void plan_range(const struct PlanLaw *l, float x) { \
    auto& r = planRange.try_emplace(l, x, x).first->second; r.first = std::min(r.first, x); r.second = std::max(r.second, x); }
#include "plan.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

struct Unsupported : std::runtime_error {
    using std::runtime_error::runtime_error;
};

using Row = std::vector<double>;

void add(Row& target, const Row& term, double gain)
{
    for (size_t i = 0; i < term.size(); ++i) target[i] += gain * term[i];
}

struct Export {
    std::vector<float> open, z, out, next, v0, current0, unknown0;
    std::vector<double> voc0, port0;
    std::vector<std::vector<double>> openDev; // the open rows in double, over [1, input, states]
    std::vector<Row> nextDev;                  // the next states, then the output, in double, as next and out
    std::vector<FullDevice> devices;
    FullModel model{};
    int K = 0, nodes = 0;
    std::string parts;

    void link()
    {
        model.open = open.data();
        model.z = z.data();
        model.out = out.data();
        model.next = next.data();
        model.device = devices.data();
        model.v0 = v0.data();
        model.current0 = current0.data();
        model.unknown0 = unknown0.data();
    }
};

float narrow(double value)
{
    const float f = static_cast<float>(value);
    if (!std::isfinite(f)) throw std::runtime_error("coefficient out of float range");
    return f;
}

// Rows over [1, input, states] (and the conducting currents), composed as EmitRecurrence composes them.
Export compose(const wdf::Engine& e, int input, const std::string& outputNet, double tolerance, bool allPorts = false)
{
    const auto& c = e.compiled();
    std::map<std::string, int> count;
    for (const auto& d : e.rootLayout().devices) ++count[std::array{"triode", "diode", "ctrlres", "pentode", "jfet",
                                                                    "mosfet", "bjt", "opamp"}[static_cast<int>(d.kind)]];
    Export x;
    for (const auto& [kind, n] : count) x.parts += (x.parts.empty() ? "" : " ") + std::to_string(n) + " " + kind;
    x.K = e.rootCount();
    x.nodes = e.nodeCount();
    if (e.currentSourceCount() || !c.photoSensePorts.empty() || !c.vcaSensePorts.empty() || !c.otaSensePorts.empty() ||
        !c.dbx200BiasPorts.empty() || !c.bucketBrigades.empty() || !c.rmsDetectors.empty() || e.hasAdjustedLiveTransfer())
        throw Unsupported("time-varying sources or controlled parts");

    const int ns = e.sourceCount(), nx = e.capCount() + e.inductorCount(), K = e.rootCount();
    const int sourceBase = 1 + nx, currentBase = sourceBase + ns;
    const Row zero(currentBase + K, 0.);
    const auto offset = [&](const wdf::AffineOffset& a) {
        Row row = zero;
        row[0] = a.c0;
        for (auto [source, factor] : a.coef) row[sourceBase + source] += factor;
        return row;
    };
    const auto stateIndex = [&](int p) { return e.capOf()[p] >= 0 ? e.capOf()[p] : e.capCount() + e.indOf()[p]; };
    std::vector<Row> nodes(e.nodeCount(), zero);
    const auto& live = e.liveElementPorts();
    for (size_t j = 0; j < live.size(); ++j) {
        const int p = live[j];
        Row wave = zero;
        add(wave, offset(e.elementOffsets()[p]), -1.);
        if (e.capOf()[p] >= 0 || e.indOf()[p] >= 0) wave[1 + stateIndex(p)] = e.capOf()[p] >= 0 ? 1. : -1.;
        for (size_t n = 0; n < nodes.size(); ++n) add(nodes[n], wave, e.Xe()[n * live.size() + j]);
    }
    const auto across = [&](int a, int b, Row row) {
        if (a >= 0) add(row, nodes.at(a), 1.);
        if (b >= 0) add(row, nodes.at(b), -1.);
        return row;
    };

    // Which root ports the laws read, and which carry current.
    std::vector<int> reads, conducts;
    std::map<int, int> readRow, currentCol;
    const auto read = [&](int port) {
        if (!readRow.count(port)) { readRow[port] = static_cast<int>(reads.size()); reads.push_back(port); }
        return static_cast<unsigned char>(readRow[port]);
    };
    const auto conduct = [&](int port) {
        if (!currentCol.count(port)) { currentCol[port] = static_cast<int>(conducts.size()); conducts.push_back(port); }
        return static_cast<unsigned char>(currentCol[port]);
    };
    // The plan reads and drives every root port, in the engine's order.
    for (int port = 0; allPorts && port < e.rootCount(); ++port) {
        read(port);
        conduct(port);
    }
    std::vector<std::pair<int, double>> series;
    size_t amps = 0;
    for (const auto& d : e.rootLayout().devices) {
        const int o = d.portBase;
        FullDevice f{};
        switch (d.kind) {
        case wdf::RootKind::Diode: {
            const auto& m = c.diode.at(d.compIndex).second;
            if (m.stack || m.perveance > 0.0) throw Unsupported("diode stack or vacuum diode");
            const auto& reverse = m.breakdownLaw ? *m.breakdownLaw : m;
            f = {FULL_DIODE, 0, {read(o)}, {conduct(o)},
                 {narrow(m.isat), narrow(1.0 / m.nvt), narrow(m.inv_rp),
                  m.bv > 0.0 ? narrow(m.breakdownV - m.rs * m.breakdownI) : -1e30f, narrow(m.breakdownI),
                  narrow(reverse.isat), narrow(1.0 / reverse.nvt)}};
            series.emplace_back(o, m.rs);
            break;
        }
        case wdf::RootKind::Bjt: {
            const auto& cb = c.bjt.at(d.compIndex);
            const auto& m = cb.model;
            if (!cb.validModel) throw Unsupported("invalid transistor card");
            f = {FULL_BJT, static_cast<unsigned char>(m.pnp ? FULL_FLIP : 0), {read(o), read(o + 1)},
                 {conduct(o), conduct(o + 1)},
                 {narrow(m.Is), narrow(m.Bf), narrow(m.Br), narrow(1.0 / m.nfVt), narrow(1.0 / m.nrVt),
                  narrow(1.0 / m.alphaR), narrow(m.Vaf > 0.0 ? 1.0 / m.Vaf : 0.0), narrow(m.Var > 0.0 ? 1.0 / m.Var : 0.0),
                  narrow(m.Ise), narrow(1.0 / (m.Ne * m.Vt)), narrow(m.Ikf)}};
            break;
        }
        case wdf::RootKind::Jfet: {
            const auto& p = c.jfet.at(d.compIndex).model.p;
            f = {FULL_JFET, static_cast<unsigned char>(p.pChannel ? FULL_FLIP : 0), {read(o), read(o + 1)}, {conduct(o)},
                 {narrow(p.Is0), narrow(p.Vp), narrow(p.lambda)}};
            break;
        }
        case wdf::RootKind::Triode: {
            const auto& m = c.tri.at(d.compIndex).model;
            f = {FULL_TRIODE, static_cast<unsigned char>(m.gridConducts ? FULL_GRID : 0), {read(o), read(o + 2)},
                 {conduct(o), m.gridConducts ? conduct(o + 2) : static_cast<unsigned char>(0)},
                 {narrow(m.p.kP2), narrow(m.p.kPg), narrow(m.cg), narrow(m.c0)}};
            break;
        }
        case wdf::RootKind::OpAmp: {
            const auto& m = e.opAmpModel(d.compIndex);
            if (m.softRails || e.isOpAmpRailSagEnabled(d.compIndex) || (m.hasClassABOutput() && m.outputResistanceEmbedded))
                throw Unsupported("op-amp soft rails, rail sag or an embedded class-AB output");
            const double a = std::clamp(wdf::OpAmpEngineLaw::alpha(m, e.fs()), 0., 1.);
            const double slew = wdf::OpAmpEngineLaw::maxDv(m, e.fs());
            const int flags = (std::isfinite(slew) ? FULL_SLEW : 0) | (m.hasClassABOutput() ? FULL_CLASS_AB : 0);
            // The rails, the source offset and the error at rest are filled in once the resting point is known.
            f = {FULL_AMP, static_cast<unsigned char>(flags), {read(o), read(o + 1), read(o + 2)}, {conduct(o)},
                 {narrow(1. / (1. + a)), narrow(a * m.openLoopGain / (1. + a)), narrow(1. / m.outputImpedance),
                  narrow(m.outputVoltageWeight()), 0.f, 0.f, narrow(std::isfinite(slew) ? slew : 0.),
                  narrow(m.outputCurrentLimit), narrow(m.outputJunctionIs), static_cast<float>(d.compIndex)}};
            amps = std::max<size_t>(amps, d.compIndex + 1);
            break;
        }
        default:
            throw Unsupported(d.kind == wdf::RootKind::Pentode ? "pentode law not ported" :
                              d.kind == wdf::RootKind::Mosfet ? "MOSFET law not ported" : "controlled resistor");
        }
        x.devices.push_back(f);
    }
    const int P = static_cast<int>(reads.size()), N = static_cast<int>(conducts.size());
    if (nx > FULL_MAX_STATES || P > FULL_MAX_PORTS || N > FULL_MAX_CURRENTS || amps > FULL_MAX_AMPS)
        throw Unsupported("larger than the kernel's scratch");

    if (e.dcValues().at(input) != 0.0) throw Unsupported("audio input with a DC offset");
    std::vector<Row> openRows;
    for (int port : reads) {
        const auto& rp = e.rootPorts()[port];
        openRows.push_back(across(rp[0], rp[1], offset(e.rootOffsets()[port])));
        for (int k = 0; k < N; ++k) {
            double z = e.rootImpedance()[static_cast<size_t>(port) * K + conducts[k]];
            for (auto [diode, rs] : series)
                if (diode == port && conducts[k] == port) z += rs;
            x.z.push_back(narrow(z));
        }
    }
    for (size_t n = 0; n < nodes.size(); ++n)
        for (int col : e.rootLayout().nodeCol) nodes[n][currentBase + col] = -e.Xr()[n * K + col];
    const auto& [representative, potential] = e.compiled().info.at(outputNet);
    Row outRow = representative.empty() ? zero : nodes.at(e.nodeIndex(representative));
    outRow[0] += potential[0];
    for (int s = 0; s < ns; ++s) outRow[sourceBase + s] += potential[1 + s];
    std::vector<Row> next(nx, zero);
    for (int p = 0; p < e.elementCount(); ++p) {
        if (e.capOf()[p] < 0 && e.indOf()[p] < 0) continue;
        const int j = stateIndex(p);
        next[j][1 + j] = e.capOf()[p] >= 0 ? -1. : 1.;
        add(next[j], across(e.elementPortA()[p], e.elementPortB()[p], offset(e.elementOffsets()[p])), 2.);
    }

    // The kernel runs on deviations from the resting point: a quiet signal is then not lost in float rounding of
    // bias voltages that cancel. Each row's constant is what is left of it at rest.
    Row rest = zero;
    rest[0] = 1.;
    std::vector<double> state0(e.capacitorStates());
    state0.insert(state0.end(), e.inductorStates().begin(), e.inductorStates().end());
    for (int k = 0; k < nx; ++k) rest[1 + k] = state0[k];
    for (int s = 0; s < ns; ++s) rest[sourceBase + s] = e.dcValues()[s];
    std::vector<double> current0;
    for (int port : conducts) current0.push_back(rest[currentBase + port] = e.rootCurrents()[port]);
    const auto at = [&](const Row& row) {
        double sum = 0.;
        for (size_t k = 0; k < row.size(); ++k) sum += row[k] * rest[k];
        return sum;
    };
    const auto narrowRow = [&](const Row& row, double constant, bool currents) {
        std::vector<float> r(2 + nx + (currents ? N : 0));
        r[0] = narrow(constant);
        r[1] = narrow(row[sourceBase + input]);
        for (int k = 0; k < nx; ++k) r[2 + k] = narrow(row[1 + k]);
        if (currents)
            for (int k = 0; k < N; ++k) r[2 + nx + k] = narrow(row[currentBase + conducts[k]]);
        return r;
    };
    std::vector<double> v0;
    for (int p = 0; p < P; ++p) {
        double v = at(openRows[p]);
        x.voc0.push_back(v);
        std::vector<double> dev(2 + nx);
        dev[1] = openRows[p][sourceBase + input];
        for (int k = 0; k < nx; ++k) dev[2 + k] = openRows[p][1 + k];
        x.openDev.push_back(dev);
        for (int k = 0; k < N; ++k) v -= x.z[p * N + k] * current0[k];
        x.port0.push_back(v);
        v0.push_back(v);
        const auto r = narrowRow(openRows[p], 0., false);
        x.open.insert(x.open.end(), r.begin(), r.end());
        x.v0.push_back(narrow(v));
    }
    x.out = narrowRow(outRow, at(outRow), true);
    for (int j = 0; j < nx; ++j) {
        const auto r = narrowRow(next[j], at(next[j]) - state0[j], true);
        x.next.insert(x.next.end(), r.begin(), r.end());
    }
    const auto wideRow = [&](const Row& row, double constant) {
        Row r(2 + nx + N);
        r[0] = constant;
        r[1] = row[sourceBase + input];
        for (int k = 0; k < nx; ++k) r[2 + k] = row[1 + k];
        for (int k = 0; k < N; ++k) r[2 + nx + k] = row[currentBase + conducts[k]];
        return r;
    };
    for (int j = 0; j < nx; ++j) x.nextDev.push_back(wideRow(next[j], at(next[j]) - state0[j]));
    x.nextDev.push_back(wideRow(outRow, at(outRow)));
    for (double i : current0) x.current0.push_back(narrow(i));
    x.unknown0.assign(x.current0.size(), 0.f);
    for (auto& f : x.devices) {
        if (f.kind != FULL_AMP) continue;
        const auto& amp = e.opAmpModel(static_cast<size_t>(f.c[9]));
        const double pole = e.opAmpPole(static_cast<size_t>(f.c[9])), weight = amp.outputVoltageWeight();
        const double diff = v0[f.port[1]] - v0[f.port[2]];
        f.c[4] = narrow(amp.railLow() - pole);
        f.c[5] = narrow(amp.railHigh() - pole);
        f.c[10] = narrow(double(f.c[0]) * pole + double(f.c[1]) * diff - pole);
        f.c[11] = narrow(weight * v0[f.port[0]] - pole);
        if (f.flags & FULL_CLASS_AB) {
            double slope;
            x.unknown0[f.col[0]] = narrow(amp.classABVoltageError(current0[f.col[0]], slope));
        }
    }
    for (auto& f : x.devices) {
        const double p = (f.flags & FULL_FLIP) ? -1. : 1.;
        if (f.kind == FULL_TRIODE) f.c[4] = narrow(v0[f.port[0]] + double(f.c[2]) * v0[f.port[1]] + double(f.c[3]));
        if (f.kind == FULL_DIODE) x.unknown0[f.col[0]] = narrow(v0[f.port[0]]);
        if (f.kind == FULL_BJT) {
            x.unknown0[f.col[0]] = narrow(p * v0[f.port[1]]);
            x.unknown0[f.col[1]] = narrow(p * (v0[f.port[1]] - v0[f.port[0]]));
        }
    }
    x.model.states = static_cast<unsigned short>(nx);
    x.model.ports = static_cast<unsigned short>(P);
    x.model.currents = static_cast<unsigned short>(N);
    x.model.devices = static_cast<unsigned short>(x.devices.size());
    x.model.amps = static_cast<unsigned short>(amps);
    x.model.tolerance = narrow(tolerance);
    for (auto* v : {&x.v0, &x.current0, &x.unknown0, &x.next})
        if (v->empty()) v->push_back(0.f);
    x.link();
    return x;
}

// The engine as the plugin's Preview prepares it (tests/regression/render_circuit.cpp prepareFast), its plan in reach.
struct Preview : wdf::Engine {
    Preview(const wdf::Circuit& circuit, size_t input, const wdf::LiveWDFDocument& doc) : Engine(circuit, 44100.0)
    {
        const int output = nodeIndex(doc.outputNet());
        wdf::Engine peer(circuit, 44100.0);
        peer.prepareLiveControls();
        peer.prepareMixedAffineReduction(input);
        prepareMixedAffineReduction(input);
        LiveTransferSetup setup(circuit), peerSetup(circuit);
        const bool planOnly = !hasAdjustedLiveTransfer();
        if (!captureLiveTransferSetup(setup, planOnly) || !peer.captureLiveTransferSetup(peerSetup, planOnly))
            throw std::runtime_error("cannot capture the Preview preparation");
        setup.build(input, !planOnly);
        peerSetup.build(input, !planOnly);
        setup.screenCircuitPlan(peerSetup, input, output);
        setup.prepareCompiledPreview(input, output, true, doc.previewPeakVolts(), doc.allowPreviewInputPad);
        if (!installLiveTransferSetup(setup)) throw std::runtime_error("cannot install the Preview preparation");
        useCircuitPlan(true);
        useCompiledOptical(true);
        useLoadedJunctionPreview(true);
        useTriodePreview(true);
        useSlowLag(true);
        usePlainBjts(true);
    }
    const wdf::LoadedJunctionPlan& plan() const { return loadedJunction_; }
    const wdf::LoadedJunctionPlan& railed() const { return railedJunction_; }
    const std::vector<double>& rootVoltages() const { return vv_; }
    double maxDv(size_t amp) const { return opAmpMaxDv_[amp]; }
    const wdf::OpAmpModel& amp(size_t i) const { return opAmps_[i]; }
    const wdf::BjtModel& bjt(size_t i) const { return bjts_[i]; }
};

struct PlanExport {
    const Export* rows = nullptr;
    std::vector<PlanLaw> laws;
    std::vector<std::vector<float>> tables;
    std::vector<float> buffer, mutual, gate, senseRows, probeRows, nextRows, seedRows, v0, pole0, rail, slew, gate0, reverseV0, reverseI0;
    std::vector<PlanEntry> reverse;
    std::vector<PlanPole> linearPoles;
    std::vector<FullDevice> fets, reverseLaws;
    std::vector<const std::vector<double>*> lookups;
    PlanModel model{};
    std::string kind;

    void link(const PlanModel* railed)
    {
        for (size_t i = 0; i < laws.size(); ++i)
            if (!tables[i].empty()) laws[i].table = tables[i].data();
        model = {static_cast<unsigned short>(rows->model.states), static_cast<unsigned short>(rows->model.ports),
                 static_cast<unsigned short>(laws.size()), static_cast<unsigned short>(rows->model.amps),
                 static_cast<unsigned short>(reverse.size()), static_cast<unsigned short>(linearPoles.size()),
                 static_cast<unsigned short>(buffer.size() / 2), laws.data(),
                 mutual.data(), gate.data(), nullptr, nullptr, nullptr, senseRows.data(), probeRows.data(), nextRows.data(),
                 seedRows.empty() ? nullptr : seedRows.data(), reverse.data(), reverseLaws.data(), reverseV0.data(), reverseI0.data(), fets.data(), v0.data(),
                 pole0.data(), rail.data(), gate0.data(), slew.data(), buffer.data(), linearPoles.data(), railed};
    }

    // Each law's table over [lo, hi] volts of its drive, as deviations from its unknown at rest.
    void window(size_t i, double lo, double hi)
    {
        const auto& lookup = *lookups[i];
        const int first = std::clamp(static_cast<int>(std::floor((lo + 32.0) * 512.0)), 0, static_cast<int>(lookup.size()) - 2);
        const int last = std::clamp(static_cast<int>(std::ceil((hi + 32.0) * 512.0)) + 1, first + 1, static_cast<int>(lookup.size()) - 1);
        tables[i].clear();
        for (int b = first; b <= last; ++b) tables[i].push_back(narrow(lookup[b] - double(laws[i].q0)));
        laws[i].base = first;
        laws[i].bins = static_cast<int>(tables[i].size());
    }
};

FullDevice diodeLaw(const wdf::DiodeModel& m)
{
    if (m.stack || m.perveance > 0.0) throw Unsupported("diode stack or vacuum diode");
    const auto& reverse = m.breakdownLaw ? *m.breakdownLaw : m;
    return {FULL_DIODE, 0, {0}, {0},
            {narrow(m.isat), narrow(1.0 / m.nvt), narrow(m.inv_rp), m.bv > 0.0 ? narrow(m.breakdownV - m.rs * m.breakdownI) : -1e30f,
             narrow(m.breakdownI), narrow(reverse.isat), narrow(1.0 / reverse.nvt)}};
}

// The loaded-junction plan Preview plays (EngineLoadedJunction.cpp), at the engine's resting point.
PlanExport composePlan(const Preview& e, const wdf::Engine& plain, const wdf::LoadedJunctionPlan& p, const Export& rows,
                       bool seeded)
{
    if (!p.strings.empty() || !p.reverseCutoffs.empty() || p.fullJunctions)
        throw Unsupported("diode strings, cutoff guards, or full junction laws");
    PlanExport x;
    x.rows = &rows;
    const int k = e.rootCount(), m = static_cast<int>(p.laws.size()), affine = static_cast<int>(p.affineRows.size());
    if (k > FULL_MAX_PORTS || m > FULL_MAX_CURRENTS) throw Unsupported("larger than the plan's scratch");
    const auto& vv = e.rootVoltages();
    const auto& ii = e.rootCurrents();
    const auto& voc0 = rows.voc0;
    std::vector<double> pole0(rows.model.amps);
    for (size_t a = 0; a < pole0.size(); ++a) pole0[a] = e.opAmpPole(a);
    // Rest: the open voltages the laws see, and each law's unknown as the engine seeds it.
    std::vector<double> src(affine, 0.0), open0(k), q0(m);
    for (const auto& s : p.affineStamps) src[s.row] += s.value * voc0[s.col];
    for (const auto& pole : p.linearPoles) src[pole.affineRow] += pole.currentGain * pole.historyGain * pole0[pole.device];
    for (int i = 0; i < k; ++i) {
        open0[i] = voc0[i] + p.offset[i];
        for (int j = 0; j < affine; ++j) open0[i] -= p.affineColumns[j * k + i] * src[j];
    }
    const auto sense = [](const wdf::LoadedJunctionPlan::Term& t, const auto& v) {
        return t.gain * (v[t.port] - (t.negativePort < 0 ? 0.0 : v[t.negativePort]));
    };
    for (int i = 0; i < m; ++i) {
        const auto& law = p.laws[i];
        if (law.photo >= 0) throw Unsupported("a lamp law");
        if (law.pole >= 0) q0[i] = pole0[law.pole];
        else if (law.fet >= 0) {
            const auto& f = p.fets[law.fet];
            q0[i] = 1000.0 * (ii[f.port] - f.offset - f.conductance * vv[f.port] - f.transconductance * vv[f.port + 1]);
        } else if (law.bjt >= 0) {
            const auto& b = e.bjt(law.bjt);
            q0[i] = 1000.0 * b.Is * std::expm1(sense(law.sense, vv) / (law.forward ? b.nfVt : b.nrVt));
        } else
            q0[i] = 1000.0 * (ii[law.sense.port] - (law.oppositePort >= 0 ? ii[law.oppositePort] : 0.0));
    }
    const auto& compiled = plain.compiled();
    for (int i = 0; i < m; ++i) {
        const auto& law = p.laws[i];
        PlanLaw l{};
        l.kind = law.pole >= 0 ? PLAN_POLE : law.fet >= 0 ? PLAN_FET : law.bjt >= 0 ? PLAN_BJT : PLAN_TABLE;
        l.port = static_cast<unsigned char>(law.sense.port);
        l.negative = static_cast<unsigned char>(law.sense.negativePort < 0 ? 0xff : law.sense.negativePort);
        l.amp = static_cast<unsigned char>(std::max(law.pole, 0));
        l.diode = law.diode >= 0;
        l.opposite = static_cast<unsigned char>(law.oppositePort < 0 ? 0xff : law.oppositePort);
        if (law.bjt >= 0) {
            const auto& b = e.bjt(law.bjt);
            l.seed[0] = narrow(1000.0 * b.Is);
            l.seed[1] = narrow(1.0 / (law.forward ? b.nfVt : b.nrVt));
        }
        l.gain = narrow(law.sense.gain);
        l.inverse_pole = narrow(law.inversePole);
        l.resistance = narrow(law.resistance);
        double rest = sense(law.sense, open0) + (law.pole >= 0 ? law.inversePole * pole0[law.pole] : 0.0);
        for (int j = 0; j < m; ++j) rest += p.mutual[i * m + j] * q0[j];
        l.rest = narrow(rest);
        l.q0 = narrow(q0[i]);
        FullDevice fet{};
        if (law.fet >= 0) {
            const auto& f = p.fets[law.fet];
            const auto& jp = compiled.jfet.at(f.device).model.p;
            fet = {FULL_JFET, static_cast<unsigned char>(jp.pChannel ? FULL_FLIP : 0), {0, 1}, {0},
                   {narrow(jp.Is0), narrow(jp.Vp), narrow(jp.lambda)}};
            l.fet_port = static_cast<unsigned char>(f.port);
            l.fet[0] = narrow(f.conductance);
            l.fet[1] = narrow(f.transconductance);
            l.fet[2] = narrow(f.offset);
        }
        x.fets.push_back(fet);
        x.laws.push_back(l);
        x.tables.emplace_back();
        x.lookups.push_back(&law.lookup);
        if (l.kind == PLAN_TABLE || l.kind == PLAN_BJT) x.window(i, -32.0, 32.0);
        if (law.opposite >= 0) {
            x.reverse.push_back({static_cast<unsigned char>(law.oppositePort), static_cast<unsigned char>(law.sense.port), 0.f});
            x.reverseLaws.push_back(diodeLaw(compiled.diode.at(law.opposite).second));
            x.reverseV0.push_back(narrow(-vv[law.sense.port]));
            float u = x.reverseV0.back(), i0, g[2][2];
            full_device_currents(&x.reverseLaws.back(), &u, &i0, g);
            x.reverseI0.push_back(i0);
        }
    }
    for (double v : p.mutual) x.mutual.push_back(narrow(v));
    for (int i = 0; i < m; ++i)
        for (int j = 0; j < m; ++j)
            x.gate.push_back(p.laws[i].fet >= 0 ? narrow(p.voltageMap[(p.fets[p.laws[i].fet].port + 1) * m + j]) : 0.f);
    for (const auto& pole : p.linearPoles)
        x.linearPoles.push_back({static_cast<unsigned char>(pole.port), static_cast<unsigned char>(pole.device),
                                 narrow(pole.sourceGain), narrow(pole.historyGain)});
    // Compose in double over the operand z = [1, input, states | amp sources | unknowns | opposite diodes' currents]
    // (deviations): open = Voc - C'(stamps Voc + poles), voltages = open + V q, currents = L voltages + poles + injected.
    const int S = rows.model.states, amps = rows.model.amps, W0 = 2 + S + amps, W1 = W0 + m, R = static_cast<int>(x.reverse.size()),
              Z = W1 + R;
    std::vector<double> sx(size_t(affine) * (2 + S), 0.0), sp(size_t(affine) * std::max(amps, 1), 0.0);
    for (const auto& st : p.affineStamps)
        for (int c = 0; c < 2 + S; ++c) sx[st.row * (2 + S) + c] += st.value * rows.openDev[st.col][c];
    for (const auto& pole : p.linearPoles) sp[pole.affineRow * amps + pole.device] += pole.currentGain * pole.historyGain;
    std::vector<Row> voltage(k, Row(Z, 0.0)), current(k, Row(Z, 0.0));
    for (int i = 0; i < k; ++i) {
        for (int c = 0; c < 2 + S; ++c) voltage[i][c] = rows.openDev[i][c];
        for (int j = 0; j < affine; ++j) {
            const double col = p.affineColumns[j * k + i];
            for (int c = 0; c < 2 + S; ++c) voltage[i][c] -= col * sx[j * (2 + S) + c];
            for (int a = 0; a < amps; ++a) voltage[i][2 + S + a] -= col * sp[j * amps + a];
        }
    }
    const auto open = voltage;
    for (int i = 0; i < k; ++i) {
        double rest = open0[i];
        for (int j = 0; j < m; ++j) {
            voltage[i][W0 + j] = p.voltageMap[i * m + j];
            rest += p.voltageMap[i * m + j] * q0[j];
        }
        voltage[i][0] = rest - vv[i];
    }
    std::vector<double> iv(p.constant);
    for (const auto& st : p.linear) {
        iv[st.row] += st.value * (voltage[st.col][0] + vv[st.col]);
        for (int c = 1; c < Z; ++c) current[st.row][c] += st.value * voltage[st.col][c];
    }
    for (const auto& pole : p.linearPoles) {
        iv[pole.port] += pole.currentGain * pole.historyGain * pole0[pole.device];
        current[pole.port][2 + S + pole.device] += pole.currentGain * pole.historyGain;
    }
    for (const auto& st : p.injection) {
        iv[st.row] += st.value * q0[st.col];
        current[st.row][W0 + st.col] += st.value;
    }
    for (int r = 0; r < R; ++r) {
        std::fill(current[x.reverse[r].row].begin(), current[x.reverse[r].row].end(), 0.0);
        iv[x.reverse[r].row] = x.reverseI0[r];
        iv[x.reverse[r].col] += x.reverseI0[r];
        current[x.reverse[r].row][W1 + r] = 1.0;
        current[x.reverse[r].col][W1 + r] += 1.0;
    }
    for (int i = 0; i < k; ++i) current[i][0] = iv[i] - ii[i];
    // What the plan reads: each law's drive (a pole's own source included), then each FET law's gate, over [..W0);
    // the folded poles' input differences and the opposite diodes' voltages, over [..W1); the next states and the
    // output, the port currents composed in, over all of z.
    const auto emit = [&](std::vector<float>& to, const Row& row, int width) {
        for (int c = 0; c < width; ++c) to.push_back(narrow(row[c]));
    };
    for (int i = 0; i < 2 * m; ++i) {
        const auto& law = p.laws[i % m];
        Row row(W0, 0.0);
        if (i < m) {
            for (int c = 0; c < W0; ++c)
                row[c] = law.sense.gain * (open[law.sense.port][c] - (law.sense.negativePort < 0 ? 0.0 : open[law.sense.negativePort][c]));
            if (law.pole >= 0) row[2 + S + law.pole] += law.inversePole;
        } else if (law.fet >= 0)
            row = Row(open[p.fets[law.fet].port + 1].begin(), open[p.fets[law.fet].port + 1].begin() + W0);
        emit(x.senseRows, row, W0);
    }
    for (const auto& pole : p.linearPoles) {
        Row row(W1);
        for (int c = 0; c < W1; ++c) row[c] = voltage[pole.port + 1][c] - voltage[pole.port + 2][c];
        emit(x.probeRows, row, W1);
    }
    for (const auto& rv : x.reverse) emit(x.probeRows, voltage[rv.col], W1);
    for (const auto& b : p.buffers) {
        const double sign = e.bjt(b.device).pnp ? -1.0 : 1.0;
        Row base = voltage[b.port + 1], bc(W1);
        for (int c = 0; c < W1; ++c) bc[c] = base[c] - voltage[b.port][c];
        emit(x.probeRows, base, W1);
        emit(x.probeRows, bc, W1);
        x.buffer.push_back(narrow(sign));
        x.buffer.push_back(narrow(.15 - sign * (vv[b.port + 1] - vv[b.port])));
    }
    for (const auto& next : rows.nextDev) {
        Row row(Z, 0.0);
        for (int c = 0; c < 2 + S; ++c) row[c] = next[c];
        for (int port = 0; port < k; ++port)
            for (int c = 0; c < Z; ++c) row[c] += next[2 + S + port] * current[port][c];
        emit(x.nextRows, row, Z);
    }
    if (seeded)
        for (const auto* rowsOf : {&voltage, &current})
            for (const auto& row : *rowsOf) emit(x.seedRows, row, Z);
    // A FET's gate at rest, less what the open rows and the unknowns add.
    for (int i = 0; i < m; ++i) {
        double g = 0.0;
        if (p.laws[i].fet >= 0) {
            const int port = p.fets[p.laws[i].fet].port + 1;
            g = open0[port];
            for (int j = 0; j < m; ++j) g += p.voltageMap[port * m + j] * q0[j];
        }
        x.gate0.push_back(narrow(g));
    }
    for (int a = 0; a < amps; ++a) {
        x.pole0.push_back(narrow(pole0[a]));
        x.rail.push_back(narrow(e.amp(a).railLow()));
        x.rail.push_back(narrow(e.amp(a).railHigh()));
        x.slew.push_back(narrow(e.maxDv(a)));
    }
    for (int i = 0; i < k; ++i) x.v0.push_back(narrow(vv[i]));
    for (auto* v : {&x.pole0, &x.rail, &x.slew, &x.reverseV0, &x.reverseI0, &x.buffer})
        if (v->empty()) v->push_back(0.f);
    return x;
}

template <typename T>
void array(std::ostream& out, const char* type, const char* name, const std::vector<T>& values)
{
    out << "static const " << type << ' ' << name << "[] = {";
    for (size_t k = 0; k < values.size(); ++k) out << (k % 8 ? " " : "\n    ") << std::hexfloat << values[k] << "f,";
    out << "\n};\n";
}

// One function computing rows x operand, holding only the nonzero terms.
void rowsFunction(std::ostream& out, const char* name, const std::vector<float>& rows, size_t count, size_t width,
                  bool scalar)
{
    out << "static inline " << (scalar ? "float " : "void ") << name << "(const float *x" << (scalar ? "" : ", float *o")
        << ")\n{\n";
    for (size_t r = 0; r < count; ++r) {
        out << (scalar ? "    return " : "    o[" + std::to_string(r) + "] = ");
        bool any = false;
        for (size_t k = 0; k < width; ++k)
            if (rows[r * width + k] != 0.f) {
                out << (any ? " + " : "") << std::hexfloat << rows[r * width + k] << "f * x[" << std::dec << k << ']';
                any = true;
            }
        out << (any ? "" : "0.0f") << ";\n";
    }
    out << "}\n";
}

void writeHeader(std::ostream& out, const Export& x, const std::string& name, const wdf::LiveWDFDocument& doc)
{
    const auto& m = x.model;
    out << "/* Generated by export_full from the LiveWDF " << name << " schematic at 44.1 kHz. */\n"
        << "#define FULL_EXACT\n#define FULL_MAX_STATES " << m.states << "\n#define FULL_MAX_PORTS " << m.ports
        << "\n#define FULL_MAX_CURRENTS " << m.currents << "\n#define FULL_MAX_AMPS " << m.amps
        << "\n#define FULL_MAX_DEVICES " << m.devices << '\n';
    const size_t width = 2 + m.states;
    rowsFunction(out, "full_open_rows", x.open, m.ports, width, false);
    rowsFunction(out, "full_z_rows", x.z, m.ports, m.currents, false);
    rowsFunction(out, "full_next_rows", x.next, m.states, width + m.currents, false);
    rowsFunction(out, "full_out_row", x.out, 1, width + m.currents, true);
    out << "#include \"full.h\"\n";
    array(out, "float", "full_open", x.open);
    array(out, "float", "full_z", x.z);
    array(out, "float", "full_out", x.out);
    array(out, "float", "full_next", x.next);
    array(out, "float", "full_v0", x.v0);
    array(out, "float", "full_current0", x.current0);
    array(out, "float", "full_unknown0", x.unknown0);
    out << "static const struct FullDevice full_devices[] = {\n";
    for (const auto& d : x.devices) {
        out << "    {" << int(d.kind) << ", " << int(d.flags) << ", {" << int(d.port[0]) << ", " << int(d.port[1]) << ", "
            << int(d.port[2]) << "}, {" << int(d.col[0]) << ", " << int(d.col[1]) << "}, {";
        for (float c : d.c) out << std::hexfloat << c << "f, ";
        out << "}},\n";
    }
    out << "};\nstatic const struct FullModel full_model = {" << std::dec << m.states << ", " << m.ports << ", "
        << m.currents << ", " << m.devices << ", " << m.amps << ",\n    full_open, full_z, full_out, full_next, full_devices, "
        << "full_v0, full_current0, full_unknown0, " << std::hexfloat << narrow(doc.inputVoltsPerFullScale()) << "f, "
        << narrow(doc.outputFullScaleVolts()) << "f, " << m.tolerance << "f};\n";
}

std::vector<float> readWav16(const std::string& path)
{
    std::ifstream in(path, std::ios::binary);
    char riff[12], chunk[8];
    if (!in.read(riff, 12)) throw std::runtime_error("cannot read " + path);
    while (in.read(chunk, 8)) {
        uint32_t n;
        std::memcpy(&n, chunk + 4, 4);
        if (std::memcmp(chunk, "data", 4)) { in.seekg(n + (n & 1u), std::ios::cur); continue; }
        std::vector<int16_t> pcm(n / 2);
        in.read(reinterpret_cast<char*>(pcm.data()), static_cast<std::streamsize>(pcm.size() * 2));
        std::vector<float> x(pcm.size());
        for (size_t i = 0; i < x.size(); ++i) x[i] = pcm[i] / 32768.f;
        return x;
    }
    throw std::runtime_error("no PCM data in " + path);
}

void render(const std::string& path, const Export& x, const std::vector<float>& di, float volts, float outVolts, unsigned budget)
{
    FullState s;
    full_reset(&x.model, &s);
    std::vector<float> out(di.size());
    for (size_t n = 0; n < di.size(); ++n) {
        if (n % 64 == 0) s.budget = budget;
        out[n] = full_step(&x.model, &s, di[n] * volts) / outVolts;
    }
    std::ofstream(path, std::ios::binary | std::ios::trunc).write(reinterpret_cast<const char*>(out.data()),
                                                                  static_cast<std::streamsize>(out.size() * sizeof(float)));
}

struct Parity {
    double nullDb = 0, iterations = 0;
    unsigned worstBlockIterations = 0, misses = 0, worstBlock = 0, medianBlock = 0;
    std::vector<FullState> blockStart;
};

Parity parity(const wdf::Circuit& circuit, const Export& x, int input, const std::string& outputNet, double tolerance,
              const std::vector<float>& di, float volts, unsigned budget)
{
    wdf::Engine reference(circuit, 44100.0);
    auto sources = reference.dcValues();
    const auto& [net, potential] = reference.compiled().info.at(outputNet);
    const int outIndex = net.empty() ? -1 : reference.nodeIndex(net);
    FullState s;
    full_reset(&x.model, &s);
    Parity r;
    double error = 0, signal = 0;
    std::vector<unsigned> blocks;
    unsigned before = 0;
    for (size_t n = 0; n < di.size(); ++n) {
        if (n % 64 == 0) {
            s.budget = budget;
            r.blockStart.push_back(s);
            if (n) blocks.push_back(s.iterations - before);
            before = s.iterations;
        }
        const float in = di[n] * volts;
        sources[input] = in;
        const auto& nodes = reference.step(sources, wdf::Engine::kDefaultMaxIterations, tolerance);
        double expected = potential[0] + (outIndex >= 0 ? nodes[outIndex] : 0.0);
        for (size_t k = 0; k < sources.size(); ++k) expected += potential[k + 1] * sources[k];
        const double d = full_step(&x.model, &s, in) - expected;
        if (!std::isfinite(d)) throw std::runtime_error("non-finite kernel output");
        error += d * d;
        signal += expected * expected;
    }
    r.nullDb = 10 * std::log10(error / signal);
    r.iterations = double(s.iterations) / di.size();
    r.misses = s.misses;
    r.worstBlock = static_cast<unsigned>(std::max_element(blocks.begin(), blocks.end()) - blocks.begin());
    r.worstBlockIterations = blocks[r.worstBlock];
    auto sorted = blocks;
    std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
    r.medianBlock = static_cast<unsigned>(std::find(blocks.begin(), blocks.end(), sorted[sorted.size() / 2]) - blocks.begin());
    return r;
}

// Two blocks for the Andes count, the second the one measured, with the kernel state the host had before them.
void writeProbe(std::ostream& out, const Export& x, const Parity& p, const std::vector<float>& di, float volts)
{
    for (auto [name, block] : {std::pair{"worst", p.worstBlock}, std::pair{"median", p.medianBlock}}) {
        const unsigned first = std::max(block, 1u) - 1;
        const FullState& s = p.blockStart.at(first);
        std::vector<float> in(di.begin() + first * 64, di.begin() + first * 64 + 128), x0(s.x, s.x + 2 + x.model.states),
            unknown(s.unknown, s.unknown + std::max<int>(1, x.model.currents)), poles(s.pole, s.pole + std::max<int>(1, x.model.amps));
        for (float& v : in) v *= volts;
        array(out, "float", (std::string("probe_input_") + name).c_str(), in);
        array(out, "float", (std::string("probe_x_") + name).c_str(), x0);
        array(out, "float", (std::string("probe_unknown_") + name).c_str(), unknown);
        array(out, "float", (std::string("probe_pole_") + name).c_str(), poles);
    }
}
}

template <typename T, typename F>
void records(std::ostream& out, const char* type, const std::string& name, const std::vector<T>& values, F fields)
{
    out << "static const " << type << ' ' << name << "[] = {\n";
    for (const auto& v : values) {
        out << "    {";
        fields(v);
        out << "},\n";
    }
    if (values.empty()) out << "    {0},\n";
    out << "};\n";
}

void writePlanArrays(std::ostream& out, const PlanExport& x, const std::string& p, const std::string& railed)
{
    const auto& m = x.model;
    for (size_t i = 0; i < x.tables.size(); ++i)
        if (!x.tables[i].empty()) array(out, "float", (p + "table_" + std::to_string(i)).c_str(), x.tables[i]);
    size_t i = 0;
    records(out, "struct PlanLaw", p + "laws", x.laws, [&](const PlanLaw& l) {
        out << std::dec << int(l.kind) << ", " << int(l.port) << ", " << int(l.negative) << ", " << int(l.amp) << ", "
            << int(l.fet_port) << ", " << int(l.diode) << ", " << int(l.opposite) << ", " << std::hexfloat << l.gain << "f, "
            << l.inverse_pole << "f, " << l.resistance << "f, " << l.rest << "f, " << l.q0 << "f, "
            << (x.tables[i].empty() ? std::string("0") : p + "table_" + std::to_string(i)) << ", " << std::dec << l.base
            << ", " << l.bins << ", {" << std::hexfloat << l.fet[0] << "f, " << l.fet[1] << "f, " << l.fet[2] << "f}, {"
            << l.seed[0] << "f, " << l.seed[1] << "f}";
        ++i;
    });
    records(out, "struct PlanEntry", p + "reverse", x.reverse, [&](const PlanEntry& e) {
        out << std::dec << int(e.row) << ", " << int(e.col) << ", " << std::hexfloat << e.value << 'f';
    });
    records(out, "struct PlanPole", p + "linear_poles", x.linearPoles, [&](const PlanPole& e) {
        out << std::dec << int(e.port) << ", " << int(e.amp) << ", " << std::hexfloat << e.source << "f, " << e.history << 'f';
    });
    const auto devices = [&](const char* n, const std::vector<FullDevice>& v) {
        records(out, "struct FullDevice", p + n, v, [&](const FullDevice& d) {
            out << std::dec << int(d.kind) << ", " << int(d.flags) << ", {" << int(d.port[0]) << ", " << int(d.port[1]) << ", "
                << int(d.port[2]) << "}, {" << int(d.col[0]) << ", " << int(d.col[1]) << "}, {" << std::hexfloat;
            for (float c : d.c) out << c << "f, ";
            out << '}';
        });
    };
    devices("reverse_laws", x.reverseLaws);
    devices("fets", x.fets);
    for (auto [n, v] : {std::pair{"mutual", &x.mutual}, {"gate", &x.gate}, {"reverse_v0", &x.reverseV0},
                        {"reverse_i0", &x.reverseI0}, {"v0", &x.v0}, {"pole0", &x.pole0}, {"rail", &x.rail},
                        {"gate0", &x.gate0}, {"slew", &x.slew}, {"buffer", &x.buffer}})
        array(out, "float", (p + n).c_str(), *v);
    const size_t w0 = 2u + m.states + m.amps, w1 = w0 + m.laws, z = w1 + m.opposite;
    rowsFunction(out, (p + "sense").c_str(), x.senseRows, 2u * m.laws, w0, false);
    rowsFunction(out, (p + "probe").c_str(), x.probeRows, m.linear_poles + m.opposite + 2u * m.buffers, w1, false);
    rowsFunction(out, (p + "next").c_str(), x.nextRows, m.states + 1u, z, false);
    if (!x.seedRows.empty()) array(out, "float", (p + "seed_rows").c_str(), x.seedRows);
    out << std::dec << "static const struct PlanModel " << p << "model = {" << m.states << ", " << m.ports << ", " << m.laws
        << ", " << m.amps << ", " << m.opposite << ", " << m.linear_poles << ", " << m.buffers << ",\n    " << p << "laws, " << p << "mutual, " << p
        << "gate, " << p << "sense, " << p << "probe, " << p << "next, 0, 0, 0, " << (x.seedRows.empty() ? "0" : p + "seed_rows")
        << ", ";
    for (const char* n : {"reverse", "reverse_laws", "reverse_v0", "reverse_i0", "fets", "v0", "pole0", "rail", "gate0",
                          "slew", "buffer"})
        out << p << n << ", ";
    out << p << "linear_poles, " << railed << "};\n";
}

void writePlanHeader(std::ostream& out, const std::vector<PlanExport>& plans, const std::string& name,
                     const wdf::LiveWDFDocument& doc)
{
    writeHeader(out, *plans[0].rows, name, doc);
    size_t laws = 1;
    for (const auto& x : plans) laws = std::max<size_t>(laws, x.model.laws);
    out << std::dec << "#define PLAN_EXACT\n#define PLAN_MAX_PORTS " << plans[0].model.ports << "\n#define PLAN_MAX_LAWS " << laws
        << "\n#define PLAN_PRIMARY_LAWS " << plans[0].model.laws << "u\n#define PLAN_RAILED_LAWS "
        << plans.back().model.laws << "u\n#include \"plan.h\"\n";
    if (plans.size() > 1) writePlanArrays(out, plans[1], "plan_railed_", "0");
    writePlanArrays(out, plans[0], "plan_", plans.size() > 1 ? "&plan_railed_model" : "0");
}

struct PlanParity {
    double nullDb = 0, corrections = 0;
    unsigned worstBlockCorrections = 0, misses = 0, worstBlock = 0, medianBlock = 0, railed = 0;
    std::vector<PlanState> blockStart;
};

// Against the engine as Preview prepares it, sample by sample; blocks of 64 refill the correction budget.
PlanParity planParity(const wdf::Circuit& circuit, const wdf::LiveWDFDocument& doc, const PlanExport& x, int input,
                      const std::vector<float>& di, float volts, unsigned budget)
{
    Preview reference(circuit, input, doc);
    auto sources = reference.dcValues();
    const auto& [net, potential] = reference.compiled().info.at(doc.outputNet());
    const int outIndex = net.empty() ? -1 : reference.nodeIndex(net);
    PlanState s;
    plan_reset(&x.model, &s);
    PlanParity r;
    double error = 0, signal = 0;
    std::vector<unsigned> blocks;
    unsigned before = 0;
    for (size_t n = 0; n < di.size(); ++n) {
        if (n % 64 == 0) {
            s.budget = budget;
            r.blockStart.push_back(s);
            if (n) blocks.push_back(s.corrections - before);
            before = s.corrections;
        }
        sources[input] = di[n] * volts;
        const auto& nodes = reference.step(sources, wdf::Engine::kDefaultMaxIterations, wdf::Engine::kFastLiveTolerance);
        double expected = potential[0] + (outIndex >= 0 ? nodes[outIndex] : 0.0);
        for (size_t k = 0; k < sources.size(); ++k) expected += potential[k + 1] * sources[k];
        const double d = plan_step(&x.model, &s, di[n] * volts) - expected;
        if (!std::isfinite(d)) throw std::runtime_error("non-finite plan output");
        error += d * d;
        signal += expected * expected;
    }
    r.nullDb = 10 * std::log10(error / signal);
    r.corrections = double(s.corrections) / di.size();
    r.misses = s.misses;
    r.railed = s.railed;
    r.worstBlock = static_cast<unsigned>(std::max_element(blocks.begin(), blocks.end()) - blocks.begin());
    r.worstBlockCorrections = blocks[r.worstBlock];
    auto sorted = blocks;
    std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
    r.medianBlock = static_cast<unsigned>(std::find(blocks.begin(), blocks.end(), sorted[sorted.size() / 2]) - blocks.begin());
    return r;
}

void writePlanProbe(std::ostream& out, const PlanExport& x, const PlanParity& p, const std::vector<float>& di, float volts)
{
    for (auto [name, block] : {std::pair{"worst", p.worstBlock}, std::pair{"median", p.medianBlock}}) {
        const unsigned first = std::max(block, 1u) - 1;
        const PlanState& s = p.blockStart.at(first);
        std::vector<float> in(di.begin() + first * 64, di.begin() + first * 64 + 128);
        for (float& v : in) v *= volts;
        array(out, "float", (std::string("probe_input_") + name).c_str(), in);
        array(out, "float", (std::string("probe_z_") + name).c_str(), std::vector<float>(std::begin(s.z), std::end(s.z)));
        array(out, "float", (std::string("probe_dq_") + name).c_str(), std::vector<float>(s.dq, s.dq + PLAN_MAX_LAWS));
        out << "static const unsigned probe_railed_" << name << " = " << s.railed << ";\n";
        array(out, "float", (std::string("probe_pole_") + name).c_str(), std::vector<float>(s.pole, s.pole + std::max<int>(1, x.model.amps)));
    }
}

int main(int argc, char** argv)
{
    std::cout.imbue(std::locale::classic());
    std::string name;
    try {
        if (argc < 3) throw std::runtime_error("usage: livewdf_gp50_full_export <schematic> <DI.wav> [--preamp] [--header out.h] [--probe out.h]");
        bool preamp = false, planMode = false;
        std::string header, probe, output;
        double maxNull = HUGE_VAL;
        unsigned blockIterations = ~0u;
        for (int a = 3; a < argc; ++a) {
            const std::string flag = argv[a];
            if (flag == "--preamp") preamp = true;
            else if (flag == "--plan") planMode = true;
            else if (flag == "--header" && a + 1 < argc) header = argv[++a];
            else if (flag == "--probe" && a + 1 < argc) probe = argv[++a];
            else if (flag == "--max-null-db" && a + 1 < argc) maxNull = std::stod(argv[++a]);
            else if (flag == "--render" && a + 1 < argc) output = argv[++a];
            else if (flag == "--block-iterations" && a + 1 < argc) blockIterations = static_cast<unsigned>(std::stoul(argv[++a]));
            else throw std::runtime_error("unknown option " + flag);
        }
        name = std::filesystem::path(argv[1]).stem().string() + (preamp ? " preamp" : "");
        wdf::LiveWDFDocument doc;
        std::string error;
        if (!wdf::LiveWDFDocument::loadFromFile(argv[1], doc, error)) throw std::runtime_error(error);
        if (preamp) {
            wdf::LiveWDFDocument cut;
            if (!doc.makePreampDocument(cut, error)) throw Unsupported(error);
            doc = std::move(cut);
        }
        // As the plugin builds Preview: its port fixtures, a stiff mains supply, op-amps on their linear output.
        auto circuit = wdf::circuitWithPortImpedances(doc);
        wdf::replaceMainsSupplies(circuit, doc, 44100.0, true);
        circuit.useLinearOutputs();
        const auto source = std::find_if(circuit.src.begin(), circuit.src.end(),
                                         [&](const auto& s) { return s.name == doc.inputId(); });
        if (source == circuit.src.end()) throw Unsupported("no audio input source");
        for (const auto& s : circuit.src)
            if (&s != &*source && !s.sin.empty()) throw Unsupported("oscillating source");
        const int input = static_cast<int>(source - circuit.src.begin());
        const double tolerance = doc.previewTolerance(wdf::Engine::kPreviewTolerance);
        wdf::Engine engine(circuit, 44100.0);
        if (planMode) {
            // The plan Preview publishes when it plays as the exact solver does, as LIVEWDF_PLAN_SCREEN=first fixes it.
            wdf::fixedPlanScreen = 1;
            Preview preview(circuit, input, doc);
            Export rows;
            std::vector<PlanExport> plans;
            try {
                if (!preview.hasLoadedJunctionPreview()) throw Unsupported("Preview plays no loaded-junction plan");
                rows = compose(engine, input, doc.outputNet(), tolerance, true);
                rows.link();
                const bool railed = !preview.railed().laws.empty();
                plans.push_back(composePlan(preview, engine, preview.plan(), rows, railed));
                if (railed) plans.push_back(composePlan(preview, engine, preview.railed(), rows, false));
            } catch (const Unsupported& why) {
                std::cout << '"' << name << "\"," << engine.rootCount() << ",,,," << engine.nodeCount() << ",,,,,,,\""
                          << why.what() << "\"\n";
                return 2;
            }
            const auto di = readWav16(argv[2]);
            const float volts = narrow(doc.inputVoltsPerFullScale());
            const auto link = [&] {
                if (plans.size() > 1) plans[1].link(nullptr);
                plans[0].link(plans.size() > 1 ? &plans[1].model : nullptr);
            };
            link();
            const PlanExport& x = plans[0];
            planRange.clear();
            planParity(circuit, doc, x, input, di, volts * 4.f, ~0u);
            for (auto& plan : plans)
                for (size_t i = 0; i < plan.laws.size(); ++i)
                    if (const auto at = planRange.find(&plan.laws[i]); at != planRange.end())
                        plan.window(i, at->second.first - 0.25, at->second.second + 0.25);
                    else if (!plan.tables[i].empty())
                        plan.window(i, plan.laws[i].rest - 2.0, plan.laws[i].rest + 2.0);
            link();
            const PlanParity quiet = planParity(circuit, doc, x, input, di, volts, blockIterations);
            const PlanParity hot = planParity(circuit, doc, x, input, di, volts * 4.f, blockIterations);
            size_t table = 0;
            for (const auto& plan : plans)
                for (const auto& t : plan.tables) table += t.size();
            std::cout << '"' << name << "\"," << rows.K << ',' << x.model.laws << ',' << x.model.ports << ','
                      << rows.model.states << ',' << rows.nodes << ",\"" << rows.parts << "\"," << std::fixed
                      << std::setprecision(2) << std::max(quiet.corrections, hot.corrections) << ',' << hot.worstBlockCorrections
                      << ',' << quiet.misses + hot.misses << ',' << std::setprecision(1) << quiet.nullDb << ',' << hot.nullDb
                      << ",\"plan" << (plans.size() > 1 ? " + railed" : "") << ", " << table * 4 / 1024 << " KB tables, "
                      << hot.railed << " railed\"\n";
            if (!output.empty()) {
                PlanState s;
                plan_reset(&x.model, &s);
                std::vector<float> out(di.size());
                for (size_t n = 0; n < di.size(); ++n) {
                    if (n % 64 == 0) s.budget = blockIterations;
                    out[n] = plan_step(&x.model, &s, di[n] * volts) / narrow(doc.outputFullScaleVolts());
                }
                std::ofstream(output, std::ios::binary | std::ios::trunc)
                    .write(reinterpret_cast<const char*>(out.data()), static_cast<std::streamsize>(out.size() * sizeof(float)));
            }
            if (std::max(quiet.nullDb, hot.nullDb) > maxNull) throw std::runtime_error("the plan does not null against the engine");
            for (auto [path, write] : {std::pair{header, 0}, std::pair{probe, 1}}) {
                if (path.empty()) continue;
                std::ostringstream text;
                text.imbue(std::locale::classic());
                if (write) writePlanProbe(text, x, hot, di, volts * 4.f);
                else writePlanHeader(text, plans, name, doc);
                std::ofstream(path, std::ios::binary | std::ios::trunc) << text.str();
            }
            return 0;
        }
        Export x;
        try {
            x = compose(engine, input, doc.outputNet(), tolerance);
        } catch (const Unsupported& why) {
            std::cout << '"' << name << "\"," << engine.rootCount() << ",,,," << engine.nodeCount() << ",,,,,,,\""
                      << why.what() << "\"\n";
            return 2;
        }
        const auto di = readWav16(argv[2]);
        const float volts = narrow(doc.inputVoltsPerFullScale());
        const Parity quiet = parity(circuit, x, input, doc.outputNet(), tolerance, di, volts, blockIterations);
        const Parity hot = parity(circuit, x, input, doc.outputNet(), tolerance, di, volts * 4.f, blockIterations);
        std::cout << '"' << name << "\"," << x.K << ',' << x.model.currents << ',' << x.model.ports << ',' << x.model.states
                  << ',' << x.nodes << ",\"" << x.parts << "\"," << std::fixed << std::setprecision(2)
                  << std::max(quiet.iterations, hot.iterations) << ',' << hot.worstBlockIterations << ','
                  << quiet.misses + hot.misses << ',' << std::setprecision(1) << quiet.nullDb << ',' << hot.nullDb << ",\n";
        if (!output.empty()) render(output, x, di, volts, narrow(doc.outputFullScaleVolts()), blockIterations);
        if (std::max(quiet.nullDb, hot.nullDb) > maxNull) throw std::runtime_error("the kernel does not null against the engine");
        if (!header.empty()) {
            std::ostringstream text;
            text.imbue(std::locale::classic());
            writeHeader(text, x, name, doc);
            std::ofstream(header, std::ios::binary | std::ios::trunc) << text.str();
        }
        if (!probe.empty()) {
            std::ostringstream text;
            text.imbue(std::locale::classic());
            writeProbe(text, x, hot, di, volts * 4.f);
            std::ofstream(probe, std::ios::binary | std::ios::trunc) << text.str();
        }
    } catch (const std::exception& error) {
        std::cerr << name << ": " << error.what() << '\n';
        return 1;
    }
}

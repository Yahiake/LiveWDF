// Exports a LiveWDF circuit's Full engine to the GP-50 control CPU's float kernel (full.h), checks the kernel against
// the desktop engine at the Preview stop on the guitar DI, and prints one cost-table row.
//
//   livewdf_gp50_full_export <schematic.livewdf> <DI.wav> [--preamp] [--header out.h] [--probe out.h] [--max-null-db dB]
//                            [--reference render.f32] [--block-iterations N]
//
// The row is: device,K,currents,ports,states,nodes,devices,iterations per sample,worst iterations per block,misses,
// null dB at recorded level,null dB at +12 dB,null dB against the reference (the desktop Preview Full render of the DI,
// full-scale samples), all with at most N Newton steps in a block of 64; or the device, its structure and why it cannot export.
#include "format/LiveWDFFile.h"
#include "wdf/Engine.h"

#include "full.h"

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
Export compose(const wdf::Engine& e, int input, const std::string& outputNet, double tolerance)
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
        currentCol[port] = static_cast<int>(conducts.size());
        conducts.push_back(port);
        return static_cast<unsigned char>(currentCol[port]);
    };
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
        for (int k = 0; k < N; ++k) v -= x.z[p * N + k] * current0[k];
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

std::vector<float> readF32(const std::string& path)
{
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    std::vector<float> x(static_cast<size_t>(in.tellg()) / sizeof(float));
    in.seekg(0);
    if (!in.read(reinterpret_cast<char*>(x.data()), static_cast<std::streamsize>(x.size() * sizeof(float))))
        throw std::runtime_error("cannot read " + path);
    return x;
}

double desktopNull(const Export& x, const std::vector<float>& reference, const std::vector<float>& di, float volts, float outVolts,
                   unsigned budget)
{
    if (reference.size() != di.size()) throw std::runtime_error("the reference is not a render of the DI");
    FullState s;
    full_reset(&x.model, &s);
    double error = 0, signal = 0;
    for (size_t n = 0; n < di.size(); ++n) {
        if (n % 64 == 0) s.budget = budget;
        const double d = full_step(&x.model, &s, di[n] * volts) / outVolts - reference[n];
        error += d * d;
        signal += double(reference[n]) * reference[n];
    }
    return 10 * std::log10(error / signal);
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

int main(int argc, char** argv)
{
    std::cout.imbue(std::locale::classic());
    std::string name;
    try {
        if (argc < 3) throw std::runtime_error("usage: livewdf_gp50_full_export <schematic> <DI.wav> [--preamp] [--header out.h] [--probe out.h]");
        bool preamp = false;
        std::string header, probe, reference;
        double maxNull = HUGE_VAL;
        unsigned blockIterations = ~0u;
        for (int a = 3; a < argc; ++a) {
            const std::string flag = argv[a];
            if (flag == "--preamp") preamp = true;
            else if (flag == "--header" && a + 1 < argc) header = argv[++a];
            else if (flag == "--probe" && a + 1 < argc) probe = argv[++a];
            else if (flag == "--max-null-db" && a + 1 < argc) maxNull = std::stod(argv[++a]);
            else if (flag == "--reference" && a + 1 < argc) reference = argv[++a];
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
        const auto circuit = doc.toCircuit();
        const auto source = std::find_if(circuit.src.begin(), circuit.src.end(),
                                         [&](const auto& s) { return s.name == doc.inputId(); });
        if (source == circuit.src.end()) throw Unsupported("no audio input source");
        for (const auto& s : circuit.src)
            if (&s != &*source && !s.sin.empty()) throw Unsupported("oscillating source");
        const int input = static_cast<int>(source - circuit.src.begin());
        const double tolerance = doc.previewTolerance(wdf::Engine::kPreviewTolerance);
        wdf::Engine engine(circuit, 44100.0);
        Export x;
        try {
            x = compose(engine, input, doc.outputNet(), tolerance);
        } catch (const Unsupported& why) {
            std::cout << '"' << name << "\"," << engine.rootCount() << ",,,," << engine.nodeCount() << ",,,,,,,,\""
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
                  << quiet.misses + hot.misses << ',' << std::setprecision(1) << quiet.nullDb << ',' << hot.nullDb << ',';
        if (!reference.empty()) std::cout << desktopNull(x, readF32(reference), di, volts, narrow(doc.outputFullScaleVolts()), blockIterations);
        std::cout << ",\n";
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

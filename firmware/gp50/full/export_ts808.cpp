#include "format/LiveWDFFile.h"
#include "wdf/Engine.h"

#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

constexpr int states = 6;
constexpr int currents = states + 2;
constexpr int columns = currents + 3;
constexpr int controls = 3;
constexpr int driveRow = states + 6;
constexpr int rows = driveRow + controls;
constexpr int ticks = 256;
using Row = std::array<double, columns + controls>;

struct TransferEngine : wdf::Engine {
    using wdf::Engine::Engine;
    const wdf::Dense& elementTransfer() const { return linXe_; }
};

void add(Row& dest, const Row& src, double scale)
{
    for (size_t col = 0; col < dest.size(); ++col)
        dest[col] += src[col] * scale;
}

template <typename Container>
void print(std::ostream& out, const Container& row)
{
    out << '{';
    for (auto value : row) {
        if (!std::isfinite(static_cast<float>(value)))
            throw std::runtime_error("nonfinite transfer");
        out << std::hexfloat << static_cast<float>(value) << "f,";
    }
    out << '}';
}

void generate(std::ostream& out, const wdf::LiveWDFDocument& doc)
{
    auto circuit = doc.toCircuit();
    TransferEngine engine(circuit, 44100);
    const auto& layout = engine.rootLayout();
    if (engine.capCount() != states || engine.inductorCount() || engine.currentSourceCount() ||
        layout.K != 8 || layout.devices.size() != 4 || engine.opAmpCount() != 2 ||
        circuit.diode.size() != 2 || engine.pots().size() != 2 || engine.varRes().size() != 1 ||
        doc.outputNet() != "out" || circuit.src.empty() || circuit.src.front().name != doc.inputId())
        throw std::runtime_error("expected the TS808 circuit");
    for (int i = 0; i < 4; ++i)
        if (engine.rootDeviceKind(i) != (i < 2 ? wdf::DeviceKind::Diode : wdf::DeviceKind::OpAmp) ||
            engine.rootDevicePortCount(i) != (i < 2 ? 1 : 3))
            throw std::runtime_error("unexpected TS808 root order");

    // The pair shares one voltage and injects the difference of its currents.
    const auto& diode = circuit.diode.front();
    const auto& opposite = circuit.diode.back();
    const auto card = [](const wdf::DiodeModel& d) { return std::array{d.isat, d.n, d.rs, d.rp, d.bv, d.ibv}; };
    if (diode.a != opposite.b || diode.b != opposite.a || card(diode.model) != card(opposite.model))
        throw std::runtime_error("expected identical antiparallel diodes");
    const auto& tone = engine.pots().at(0);
    const auto& level = engine.pots().at(1);
    const auto& drive = engine.varRes().front();
    if (tone.name != "POT1" || level.name != "POT2" || drive.name != "VR1" ||
        tone.taper != wdf::PotTaper::Linear || level.taper != wdf::PotTaper::Linear ||
        drive.taper != wdf::PotTaper::Linear || level.position != .5 || level.wiper != "out" ||
        level.n2 != "0")
        throw std::runtime_error("expected linear Drive, Tone and unloaded Level");
    const auto touchesWiper = [&](const auto& part) { return part.a == level.wiper || part.b == level.wiper; };
    for (auto& r : circuit.res)
        if (r.name != "POT2_1" && r.name != "POT2_2" && touchesWiper(r))
            throw std::runtime_error("loaded level wiper");
    for (auto& c : circuit.cap)
        if (touchesWiper(c))
            throw std::runtime_error("loaded level wiper");

    const auto bias = engine.capacitorStates();
    std::array<std::array<double, 5>, 2> ts808_amps{};
    for (int i = 0; i < 2; ++i) {
        const auto& amp = engine.opAmpModel(i);
        const double alpha = std::clamp(wdf::OpAmpEngineLaw::alpha(amp, engine.fs()), 0.0, 1.0);
        if (amp.softRails || amp.hasClassABOutput() || engine.isOpAmpRailSagEnabled(i) ||
            amp.outputVoltageWeight() != 1.0 ||
            wdf::OpAmpEngineLaw::maxDv(amp, engine.fs()) < amp.railHigh() - amp.railLow())
            throw std::runtime_error("expected a hard-railed resistive output with no sample slew limit");
        ts808_amps[i] = {1.0 / (1.0 + alpha), alpha * amp.openLoopGain / (1.0 + alpha),
                   amp.outputImpedance, amp.railLow(), amp.railHigh()};
    }

    // Stamp all three resistors at their maximum values. The runtime only adds
    // conductance, so each rank-one update has a positive denominator.
    const std::array names = {"VR1", "POT1_1", "POT1_2"};
    const std::array maxR = {drive.maxResistance, tone.totalResistance, tone.totalResistance};
    std::vector<std::pair<int, double>> changes;
    for (int i = 0; i < controls; ++i)
        changes.emplace_back(engine.resIndexByName(names[i]), maxR[i]);

    const std::array initialPole{engine.opAmpPole(0), engine.opAmpPole(1)};
    if (!engine.setResistancesByIndex(changes))
        throw std::runtime_error("could not compile passive base");
    const auto offset = [&](const wdf::AffineOffset& source) {
        Row row{};
        row[0] = source.c0;
        for (auto [index, gain] : source.coef)
            if (index == 0) row[states + 1] += gain;
            else row[0] += gain * engine.dcValues().at(index);
        return row;
    };

    std::vector<Row> nodes(engine.nodeCount());
    const auto& live = engine.liveElementPorts();
    constexpr std::array rootCols = {2, 5, 0};
    for (size_t i = 0; i < live.size(); ++i) {
        const int port = live[i];
        Row wave{};
        add(wave, offset(engine.elementOffsets()[port]), -1.0);
        const int cap = engine.capOf()[port];
        if (cap >= 0) {
            wave[0] += bias[cap];
            wave[1 + cap] = 1.0;
        }
        for (size_t n = 0; n < nodes.size(); ++n) {
            const double x = engine.Xe()[n * live.size() + i];
            add(nodes[n], wave, x);
        }
    }
    for (size_t n = 0; n < nodes.size(); ++n) {
        for (size_t i = 0; i < rootCols.size(); ++i)
            nodes[n][currents + i] = -engine.Xr()[n * layout.K + rootCols[i]];
        for (int k = 0; k < controls; ++k)
            // The compact Xe() drops passive resistor columns.
            nodes[n][columns + k] = engine.elementTransfer()[n][changes[k].first] * maxR[k];
    }

    const auto across = [&](int a, int b, Row row) {
        if (a >= 0) add(row, nodes.at(a), 1.0);
        if (b >= 0) add(row, nodes.at(b), -1.0);
        return row;
    };
    const auto open = [&](int port) {
        const auto [a, b] = engine.rootPorts()[port];
        return across(a, b, offset(engine.rootOffsets()[port]));
    };
    std::array<Row, rows> data{};
    data[0] = open(2);
    data[1] = open(3);
    add(data[1], open(4), -1);
    data[2] = open(5);
    data[3] = open(6);
    add(data[3], open(7), -1);
    data[4] = open(0);
    const auto& [outputNet, outputBias] = engine.compiled().info.at("out");
    data[5] = nodes.at(engine.nodeIndex(outputNet));
    data[5][0] += outputBias[0];
    for (int i = 0; i < engine.sourceCount(); ++i)
        if (i == 0) data[5][states + 1] += outputBias[1];
        else data[5][0] += outputBias[1 + i] * engine.dcValues()[i];

    for (int port = 0; port < engine.elementCount(); ++port) {
        const auto branch = across(engine.elementPortA()[port], engine.elementPortB()[port],
                                   offset(engine.elementOffsets()[port]));
        const int cap = engine.capOf()[port];
        if (cap >= 0) {
            data[6 + cap][0] = -2.0 * bias[cap];
            data[6 + cap][1 + cap] = -1.0;
            add(data[6 + cap], branch, 2.0);
        }
        for (int i = 0; i < controls; ++i)
            if (changes[i].first == port)
                data[driveRow + i] = branch;
    }

    out << "#define STATES " << states << "\n#define COLS " << columns
              << "\n#define CURRENTS " << currents << "\n#define ROWS " << rows
              << "\n#define DIODE_TICKS " << ticks << "\n";
    out << "#define TS808_INPUT_VOLTS " << std::hexfloat << doc.inputVoltsPerFullScale()
              << "\n#define TS808_OUTPUT_VOLTS " << doc.outputFullScaleVolts() << "\n";
    out << "static const float ts808_baseline[ROWS][COLS+3] = {\n";
    for (const auto& r : data) {
        print(out, r);
        out << ",\n";
    }
    out << "};\nstatic const float ts808_max_r[3] = ";
    print(out, maxR);
    out << ";\nstatic const float ts808_initial_pole[2] = ";
    print(out, initialPole);
    out << ";\nstatic const struct Amp ts808_amps[2] = {";
    for (const auto& amp : ts808_amps) {
        print(out, amp);
        out << ',';
    }
    out << "};\nstatic const float ts808_diode_lut[] = ";
    std::array<double, 2 * ticks + 1> table{};
    for (int i = 0; i <= 2 * ticks; ++i) {
        double forward, reverse, derivative;
        diode.model.eval(static_cast<double>(i) / ticks, forward, derivative);
        diode.model.eval(-static_cast<double>(i) / ticks, reverse, derivative);
        table[i] = forward - reverse;
        if (i && !(static_cast<float>(table[i]) > static_cast<float>(table[i-1])))
            throw std::runtime_error("expected a strictly increasing diode table");
    }
    print(out, table);
    out << ";\n";
}
}

int main(int argc, char** argv)
{
    try {
        wdf::LiveWDFDocument doc;
        std::string error;
        if (argc != 2 && argc != 3)
            throw std::runtime_error("usage: generate <TS808.livewdf> [output.h]");
        if (!wdf::LiveWDFDocument::loadFromFile(argv[1], doc, error))
            throw std::runtime_error(error);
        if (argc == 3) {
            std::ofstream output(argv[2]);
            generate(output, doc);
            if (!output) throw std::runtime_error("could not write the descriptor");
        } else {
            generate(std::cout, doc);
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

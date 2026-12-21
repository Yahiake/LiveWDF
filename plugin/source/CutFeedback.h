#pragma once

// LIVEWDF_CUT_FB (diag, with LIVEWDF_TWO_ENGINES): what the power half does at the cut, handed to the preamp half late.
//   A  a current source at the cut draws lowpass(i_actual - i_standin): the power half's input current (through a
//      measuring resistor in front of it) less the preamp stand-in's, at the same sample.
//   B  the power half's parts at the cut (up to the receiving grid, and that grid's junction as a diode) are copied
//      into the preamp half; the nets past them are sources set to the power half's node voltages, read late.
//   C  the preamp's held supply rails follow the power half's supply node (its swing from rest), read late.
//   D  the power half is driven from the hand-off's preamp node through the preamp's own source resistance there and the
//      real coupling cap: the preamp's open-circuit voltage, same sample (the interface's damping impedance).
//   J  with D: the power half's input current less the stand-in's, low-passed, drawn from the preamp's tap late.
//   S  the power half's supply nets carry the preamp's draw from its held rails, same sample.
// The preamp half reads what the power half published last: a block, a LIVEWDF_CUT_X chunk or one sample late.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace livewdf {

struct CutFeedback {
    static const std::string& mode() {
        static const std::string m = std::getenv("LIVEWDF_CUT_FB") ? std::getenv("LIVEWDF_CUT_FB") : "";
        return m;
    }
    static bool has(char variant) { return mode().find(variant) != std::string::npos; }
    static double env(const char* name, double fallback) {
        const char* v = std::getenv(name);
        return v ? std::atof(v) : fallback;
    }
    // Samples whose solve the engine rejected (preamp or whole amp, power half), printed at exit under any cut switch.
    static std::array<long long, 2>& rejected() {
        static struct Count {
            std::array<long long, 2> n{};
            ~Count() {
                if (std::getenv("LIVEWDF_TWO_ENGINES") || std::getenv("LIVEWDF_CUT_GAINS"))
                    std::fprintf(stderr, "cut rejected samples: preamp or whole %lld, power %lld\n", n[0], n[1]);
            }
        } count;
        return count.n;
    }
    static double coefficient(double hz, double fs) { return hz > 0. ? 1. - std::exp(-2. * M_PI * hz / fs) : 1.; }

    struct Link {
        int source = -1, node = -1;
        double restPower = 0., restPreamp = 0., offset = 0., a = 1., lp = 0., value = 0., k = 0.;
    };
    std::vector<Link> links;
    int current = -1;
    struct StandIn {
        int from = -1, to = -1;
        double ohms = 1.;
    };
    std::vector<StandIn> standIns;
    // Names in the preamp doc, resolved once its engine is built.
    std::vector<std::string> sourceNames;
    std::vector<std::array<std::string, 2>> standInNets;
    std::string tapNet;
    int measureIn = -1, measureOut = -1, tapNode = -1;
    double tapRest = 0.;
    bool joint = false;  // LIVEWDF_CUT_JLOG: the joint render logs the same nodes
    bool dim = false;
    int pNode = -1;
    std::string pNet;
    double pRest = 0., rstar = 0., sRest = 0., forwardVolts = 0.;
    struct Draw {
        int from = -1, to = -1, rail = 0;
        double ohms = 1., volts = 0.;  // from the held rail's volts through the meter to the node
        bool voltage = false;           // P: the node's voltage (volts while the preamp has no node there) ...
        double rb = 0.;                 // ... plus its source resistance times the current through the meter from it
    };
    std::vector<Draw> draws;
    std::vector<std::array<std::string, 2>> drawNets;
    std::vector<int> drawSrc;
    std::vector<double> drawRest;
    std::vector<std::vector<double>> drawLog;
    double measureOhms = 1000., currentA = 1., currentLp = 0., currentValue = 0., alpha = 1.;
    static constexpr size_t kLog = 1 << 15;
    std::vector<double> drawnByStandIn = std::vector<double>(kLog), tapByPreamp = std::vector<double>(kLog);
    size_t written = 0, read = 0;
    std::FILE* log = nullptr;
    double sumJ2 = 0., maxJ = 0., sumTap2 = 0., sumIn2 = 0., tapMean = 0., inMean = 0.;
    long long samples = 0;

    ~CutFeedback() {
        if (samples > 0)
            std::fprintf(stderr, "cutfb: samples %lld J rms %.3g max %.3g A, tap ac rms %.4g V, power in ac rms %.4g V\n", samples,
                         std::sqrt(sumJ2 / samples), maxJ, std::sqrt(sumTap2 / samples), std::sqrt(sumIn2 / samples));
        if (log)
            std::fclose(log);
    }
    static double at(const std::vector<double>& nodes, int i) { return i >= 0 ? nodes[static_cast<size_t>(i)] : 0.; }

    void beforePreamp(std::vector<double>& sources) const noexcept {
        for (const auto& l : links)
            if (l.source >= 0)
                sources[static_cast<size_t>(l.source)] = l.value;
        if (current >= 0)
            sources[static_cast<size_t>(current)] = currentValue;
    }
    double standInCurrent(const std::vector<double>& nodes) const noexcept {
        double drawn = 0.;
        for (const auto& s : standIns)
            drawn += (at(nodes, s.from) - at(nodes, s.to)) / s.ohms;
        return drawn;
    }
    void beforePower(std::vector<double>& sources) const noexcept {
        const bool aligned = read < written;
        for (size_t k = 0; k < drawSrc.size(); ++k)
            sources[static_cast<size_t>(drawSrc[k])] = aligned ? drawLog[k][read % kLog] : drawRest[k];
    }
    void afterPreamp(const std::vector<double>& nodes) noexcept {
        const double drawn = standInCurrent(nodes);
        if (dim)
            forwardVolts = at(nodes, pNode) - pRest + rstar * (drawn + (current >= 0 ? currentValue : 0.) - sRest);
        for (auto& log : drawLog)
            log[written % kLog] = 0.;
        for (const auto& d : draws)
            drawLog[static_cast<size_t>(d.rail)][written % kLog] +=
                d.voltage ? (d.to >= 0 ? at(nodes, d.to) + d.rb * (at(nodes, d.to) - at(nodes, d.from)) / d.ohms : d.volts)
                          : ((d.from >= 0 ? at(nodes, d.from) : d.volts) - at(nodes, d.to)) / d.ohms;
        const double tap = at(nodes, tapNode);
        tapByPreamp[written % kLog] = tap;
        drawnByStandIn[written++ % kLog] = drawn;
        tapMean += 1e-4 * (tap - tapMean);
        sumTap2 += (tap - tapMean) * (tap - tapMean);
    }
    void afterPower(const std::vector<double>& nodes, double in) noexcept {
        for (auto& l : links) {
            l.lp += l.a * (at(nodes, l.node) - l.lp);
            // With LIVEWDF_CUT_K the source sits behind k times the tap in the preamp half, so it carries only the late rest.
            l.value = l.restPreamp + alpha * (l.lp - l.restPower) + l.offset - l.k * (tapRest + in);
        }
        inMean += 1e-4 * (in - inMean);
        sumIn2 += (in - inMean) * (in - inMean);
        const bool aligned = read < written;
        const double standIn = aligned ? drawnByStandIn[read % kLog] : 0., tap = aligned ? tapByPreamp[read++ % kLog] : 0.;
        if (current >= 0) {
            const double drawn = ((measureIn >= 0 ? at(nodes, measureIn) : in) - at(nodes, measureOut)) / measureOhms;
            currentLp += currentA * (drawn - standIn - currentLp);
            currentValue = alpha * currentLp;
            sumJ2 += currentValue * currentValue;
            maxJ = std::max(maxJ, std::abs(currentValue));
        }
        ++samples;
        // Per sample: the preamp's tap, the power half's input, the current source, the first two late values.
        if (log) {
            const float row[] = {static_cast<float>(tap), static_cast<float>(in), static_cast<float>(currentValue),
                                 static_cast<float>(links.size() > 0 ? links[0].value : 0.),
                                 static_cast<float>(links.size() > 1 ? links[1].value : at(nodes, measureOut))};
            std::fwrite(row, sizeof row, 1, log);
        }
    }
};

} // namespace livewdf

#include "format/LiveWDFFile.h"
#include "wdf/Engine.h"

#include "ts808.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

int main(int argc, char** argv)
{
    try {
        wdf::LiveWDFDocument doc;
        std::string error;
        if (argc != 2 || !wdf::LiveWDFDocument::loadFromFile(argv[1], doc, error))
            throw std::runtime_error(argc != 2 ? "expected the TS808 schematic path" : error);
        const auto circuit = doc.toCircuit();
        struct Ts808 model;
        for (unsigned drive = 0; drive <= 100; ++drive)
            for (unsigned tone = 0; tone <= 100; ++tone) {
                ts808_set_controls(&model, drive*0.01f, tone*0.01f, 0.5f);
                for (const auto& mode : model.mode)
                    if (!std::isfinite(mode.impedance) || mode.impedance <= 0.0f)
                        throw std::runtime_error("diode load must stay monotone across the control range");
            }
        for (double amplitude : {0.1, 0.36, 1.2, 5.0}) {
            wdf::Engine reference(circuit, 44100);
            auto source = reference.dcValues();
            int output = reference.nodeIndex(doc.outputNet());
            ts808_reset(&model);
            double peak = 0, differenceEnergy = 0, signalEnergy = 0;
            for (unsigned n = 0; n < 65536; ++n) {
                if (n % 256 == 0) {
                    const unsigned position = n / 256;
                    const float drive = (position % 17) / 16.0f;
                    const float tone = ((position * 11) % 19) / 18.0f;
                    const float level = ((position * 31) % 101) / 100.0f;
                    if (!reference.setParametersByIndex({{0, tone}, {1, level}}, {{0, drive}}, {}))
                        throw std::runtime_error("reference knob update failed");
                    const auto& tonePot = circuit.pots.at(0);
                    const auto& driveRes = circuit.varRes.front();
                    ts808_set_controls(&model, wdf::taperFraction(drive, driveRes.taper, driveRes.taperMid),
                                       wdf::taperFraction(tone, tonePot.taper, tonePot.taperMid), level);
                }
                const float input = static_cast<float>(amplitude * (0.63 * std::sin(n * 0.062689377) +
                    0.29 * std::sin(n * 0.03632) + 0.08 * std::sin(n * 0.4123)));
                source[0] = input;
                const double expected = reference.step(source).at(output);
                const double actual = ts808_step(&model, input);
                const double diff = actual - expected;
                if (!std::isfinite(diff) || model.rejected != 0)
                    throw std::runtime_error("invalid or rejected embedded output");
                peak = std::max(peak, std::abs(diff));
                differenceEnergy += diff * diff;
                signalEnergy += expected * expected;
            }
            const double db = 10.0 * std::log10(differenceEnergy / signalEnergy);
            std::cout << amplitude << " V peak input: " << peak << " V error peak, " << db
                      << " dB error RMS, " << model.rail_samples << " railed samples\n";
            if (peak > 0.0001 || db > -78 || (amplitude >= 5.0 && model.rail_samples == 0))
                throw std::runtime_error("moving controls diverged from the desktop solver");
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

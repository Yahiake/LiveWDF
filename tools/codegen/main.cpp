#include "compiler/EmitRecurrence.h"
#include "compiler/EmitDelayed.h"
#include "format/LiveWDFFile.h"
#include "wdf/Engine.h"

#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string_view>

int main(int argc, char** argv) {
    if (argc < 3 || argc > 4) {
        std::cerr << "Usage: livewdf_codegen circuit.livewdf sample-rate [--external-roots | --delayed | --delayed-reverse]\n";
        return 2;
    }
    try {
        // Apple's libc++ has no floating-point from_chars.
        char* end = nullptr;
        const double rate = std::strtod(argv[2], &end);
        if (end == argv[2] || *end != '\0' || !std::isfinite(rate) || rate <= 0)
            throw std::invalid_argument("expected a positive finite sample rate");
        const std::string_view mode = argc == 4 ? argv[3] : "";
        const bool reverse = mode == "--delayed-reverse";
        const bool delayed = mode == "--delayed" || reverse;
        if (!mode.empty() && mode != "--external-roots" && !delayed)
            throw std::invalid_argument("unknown option");
        wdf::LiveWDFDocument doc;
        std::string error;
        if (!wdf::LiveWDFDocument::loadFromFile(argv[1], doc, error))
            throw std::runtime_error(error);
        const auto circuit = doc.toCircuit();
        auto source = std::find_if(circuit.src.begin(), circuit.src.end(),
                                  [&](const auto& s) { return s.name == doc.inputId(); });
        if (source == circuit.src.end()) throw std::invalid_argument("missing audio input");
        wdf::Engine engine(circuit, rate);
        std::ostringstream header;
        livewdf::compiler::emitRecurrence(header, engine, static_cast<int>(source - circuit.src.begin()),
                                      doc.outputNet(), !mode.empty());
        if (delayed) livewdf::compiler::emitDelayed(header, engine, rate, reverse);
        std::cout << header.str();
        if (!std::cout) throw std::runtime_error("failed to write generated header");
    } catch (const std::exception& error) {
        std::cerr << "livewdf_codegen: " << error.what() << '\n';
        return 1;
    }
}

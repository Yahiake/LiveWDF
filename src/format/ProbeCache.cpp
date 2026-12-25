#include "format/ProbeCache.h"

#include <algorithm>
#include <cstdlib>
#include <iomanip>
#include <sstream>

#include "EngineHash.h"
#include "format/Unit.h"
#include "spice/SpiceExport.h"
#include "wdf/Engine.h"

namespace wdf {

std::string ProbeCache::engineHash() { return LIVEWDF_ENGINE_HASH; }

std::string ProbeCache::key(const Circuit& circuit, double fs, size_t input, const std::vector<double>& settings,
                            const std::string& engine) {
    const auto word = [](char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_'; };
    std::uint64_t values = 0;
    std::istringstream netlist(spiceElements(circuit).netlist);
    for (std::string line; std::getline(netlist, line);) {
        // An element's name goes with its values: two pots that swap settings are not the same circuit.
        const auto name = std::min(line.find(' '), line.size());
        std::ostringstream numbers;
        numbers << line.substr(0, name) << ' ';
        for (const char* at = line.c_str() + name; *at;) {
            if (std::isdigit(static_cast<unsigned char>(*at))) {
                char* end = nullptr;
                numbers << std::strtod(at, &end) << ' ';
                at = end;
            } else if (word(*at)) {
                while (word(*at)) ++at;
            } else if (*at++ == '-') {
                numbers << '-';
            }
        }
        values += unit_draw::fnv1a(numbers.str());
    }
    std::ostringstream text, hex;
    text << std::setprecision(10) << engine << ' ' << route::forMode(route::Mode::previewLive) << ' ' << circuit.sheet << ' ' << values << ' ' << fs << ' '
         << (input < circuit.src.size() ? circuit.src[input].name : "");
    for (const double setting : settings)
        text << ' ' << setting;
    hex << std::hex << std::setw(16) << std::setfill('0') << unit_draw::fnv1a(text.str());
    return hex.str();
}

std::string ProbeCache::decide(const Circuit& circuit, const char* probe, double fs, size_t input,
                               const std::vector<double>& settings, const std::function<std::string()>& screen) {
    if (!circuit.probes)
        return screen();
    const auto wanted = key(circuit, fs, input, settings);
    for (const auto& entry : circuit.probes->entries())
        if (!fixedPlanScreen && entry.probe == probe && entry.key == wanted) {
            circuit.probes->add({entry});
            return entry.decision;
        }
    const auto decision = screen();
    circuit.probes->add({{probe, wanted, decision}});
    return decision;
}

void ProbeCache::add(const std::vector<Entry>& entries) {
    constexpr size_t most = 128;  // every settled knob position adds some, and a session saves them
    const std::lock_guard lock(mutex_);
    for (const auto& entry : entries) {
        std::erase_if(entries_, [&](const auto& kept) { return kept.probe == entry.probe && kept.key == entry.key; });
        entries_.push_back(entry);
    }
    if (entries_.size() > most)
        entries_.erase(entries_.begin(), entries_.end() - most);
}

std::vector<ProbeCache::Entry> ProbeCache::entries() const {
    const std::lock_guard lock(mutex_);
    return entries_;
}

} // namespace wdf

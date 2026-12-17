// Lists the factory rig presets that overload a thread of a low-end machine on Light: a third of the cost table
// machine's speed, four threads, 128-sample blocks at 48 kHz. Run from the repository root.
#include "ChainSlots.h"

#include <juce_core/juce_core.h>

#include <iostream>

int main() {
    using namespace livewdf::chain;
    constexpr double speed = 1.0 / 3.0, blockUs = 128 * 1.0e6 / 48000.0;
    constexpr std::size_t helpers = 3;
    int over = 0;
    for (const auto& entry : juce::RangedDirectoryIterator(juce::File::getCurrentWorkingDirectory().getChildFile("schematics/rigs"), false, "*.rig")) {
        const auto preset = juce::parseXML(entry.getFile());
        const auto order = preset->hasAttribute("chain_order") ? unpack(static_cast<std::uint64_t>(preset->getStringAttribute("chain_order").getLargeIntValue())) : defaultOrder;
        std::vector<std::pair<int, double>> units;
        for (const int unit : order)
            if (const auto file = unit < cabUnit ? preset->getStringAttribute(juce::String(circuitSlots[static_cast<size_t>(unit)].id) + "_file") : juce::String(); file.isNotEmpty())
                units.emplace_back(unit, worstUs(unit, file.fromLastOccurrenceOf("/", false, false).upToLastOccurrenceOf(".", false, false).toStdString()));
        const auto groups = group(units, helpers, blockUs * helperShare * speed);
        for (std::size_t i = 0; i < groups.size(); ++i)
            if (const double us = groups[i].us / speed; us > blockUs * (i + 1 < groups.size() ? helperShare : audioShare)) {
                std::cout << entry.getFile().getFileNameWithoutExtension() << ": thread " << i + 1 << " at " << static_cast<int>(us) << " us of "
                          << static_cast<int>(blockUs * (i + 1 < groups.size() ? helperShare : audioShare)) << "\n";
                ++over;
                break;
            }
    }
    std::cout << over << " presets over the low-end budget\n";
    return over > 0;
}

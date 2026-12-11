#include "../source/ChainSlots.h"

#include <juce_core/juce_core.h>

#include <map>
#include <set>

// Every device the rig offers names a Lite file that is in power-profiles or power-profiles-next.
int main() {
    using namespace livewdf::chain;
    const juce::File root(SCHEMATICS);
    std::map<juce::String, juce::StringArray> named;
    for (const auto& entry : juce::RangedDirectoryIterator(root, true, "*.livewdf")) {
        const auto sheet = juce::JSON::parse(entry.getFile());
        auto& files = named[entry.getFile().getFileNameWithoutExtension()];
        files.add(sheet["powerAmpProfile"].toString());
        if (const auto* sections = sheet["profileSections"].getArray())
            for (const auto& section : *sections)
                files.add(section["model"]["file"].toString());
    }
    const std::set<std::string_view> dsp{noiseGate, leslie, digitalEcho, tapeEcho};  // the rig's own DSP, no circuit to fit
    bool ok = true;
    for (const auto& slot : circuitSlots)
        for (const auto& option : slot.options)
            if (const juce::String name(option.name.data(), option.name.size());
                !dsp.contains(option.name) && std::ranges::none_of(named[name], [&](const juce::String& file) {
                    return file.isNotEmpty() && (root.getChildFile("power-profiles").getChildFile(file).existsAsFile()
                                                 || root.getChildFile("power-profiles-next").getChildFile(file).existsAsFile());
                }))
                ok = (std::printf("%s has no Lite file\n", name.toRawUTF8()), false);
    return ok ? 0 : 1;
}

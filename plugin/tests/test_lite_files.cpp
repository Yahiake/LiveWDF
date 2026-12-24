#include "../source/ChainSlots.h"

#include <juce_core/juce_core.h>

#include <map>
#include <set>

// Every device the rig offers names a Lite file that is in power-profiles or power-profiles-next, and playing.txt lists it
// there: an EQ plays its derived Lite and a whole-amp Lite plays only once listed, so those two may stay out.
int main() {
    using namespace livewdf::chain;
    const juce::File root(SCHEMATICS);
    const auto next = root.getChildFile("power-profiles-next");
    const auto playing = juce::StringArray::fromLines(next.getChildFile("playing.txt").loadFileAsString());
    bool ok = true;
    for (const auto& file : playing)
        if (file.isNotEmpty() && !next.getChildFile(file).existsAsFile())
            ok = (std::printf("%s is in playing.txt but not in power-profiles-next\n", file.toRawUTF8()), false);
    std::map<juce::String, juce::StringArray> named;
    for (const auto& entry : juce::RangedDirectoryIterator(root, true, "*.livewdf")) {
        const auto sheet = juce::JSON::parse(entry.getFile());
        auto& files = named[entry.getFile().getFileNameWithoutExtension()];
        files.add(sheet["powerAmpProfile"].toString());
        if (const auto* sections = sheet["profileSections"].getArray())
            for (const auto& section : *sections) {
                const auto file = section["model"]["file"].toString(), type = section["type"].toString();
                files.add(file);
                if (file.isNotEmpty() && type != "eq" && type != "amp" && !root.getChildFile("power-profiles").getChildFile(file).existsAsFile()
                    && !playing.contains(file))
                    ok = (std::printf("%s is not in playing.txt\n", file.toRawUTF8()), false);
            }
    }
    const std::set<std::string_view> dsp{noiseGate, leslie, digitalEcho, tapeEcho};  // the rig's own DSP, no circuit to fit
    for (const auto& slot : circuitSlots)
        for (const auto& option : slot.options)
            if (const juce::String name(option.name.data(), option.name.size());
                !dsp.contains(option.name) && std::ranges::none_of(named[name], [&](const juce::String& file) {
                    return file.isNotEmpty() && (root.getChildFile("power-profiles").getChildFile(file).existsAsFile()
                                                 || next.getChildFile(file).existsAsFile());
                }))
                ok = (std::printf("%s has no Lite file\n", name.toRawUTF8()), false);
    return ok ? 0 : 1;
}

#include "DevicePicture.h"
#include "FactorySchematics.h"

#include <BinaryData.h>

#include <algorithm>
#include <cmath>
#include <map>

namespace livewdf::editor::DevicePicture {
namespace {

/** A device picture shipped as `<device name>.png` among the editor's artwork, if there is one. */
juce::Image shippedPicture(const juce::String& name) {
    for (int i = 0; i < ArtworkData::namedResourceListSize; ++i) {
        const auto* resource = ArtworkData::namedResourceList[i];
        int size = 0;
        if (name + ".png" == ArtworkData::getNamedResourceOriginalFilename(resource))
            if (const auto* data = ArtworkData::getNamedResource(resource, size))
                return juce::ImageFileFormat::loadFrom(data, static_cast<size_t>(size));
    }
    return {};
}

/** The factory file of the device, whichever collection folder it is in. */
juce::File factoryFile(const juce::String& name) {
    for (const auto* folder : {"amps", "pedals_fx", "studio"})
        if (const auto file = FactorySchematics::folder().getChildFile(folder).getChildFile(name + ".livewdf"); file.existsAsFile())
            return file;
    return {};
}

int knobCount(const juce::File& file) {
    static std::map<juce::String, int> counts;
    const auto [at, added] = counts.try_emplace(file.getFullPathName());
    if (added) {
        juce::StringArray labels;
        const auto document = juce::JSON::parse(file);
        if (const auto* parts = document.getProperty("components", {}).getArray())
            for (const auto& part : *parts)
                if (const auto type = part["type"].toString(); type == "pot" || type == "varres")
                    labels.addIfNotAlreadyThere(part["properties"]["label"].toString());
        at->second = juce::jlimit(1, 8, labels.size());
    }
    return at->second;
}

}  // namespace

void draw(juce::Graphics& g, juce::Rectangle<float> area, const juce::String& deviceName) {
    static std::map<juce::String, juce::Image> pictures;
    const auto [picture, added] = pictures.try_emplace(deviceName);
    if (added)
        picture->second = shippedPicture(deviceName);
    if (picture->second.isValid())
        return g.drawImage(picture->second, area, juce::RectanglePlacement::centred);

    static std::map<juce::String, juce::File> files;
    const auto [found, looked] = files.try_emplace(deviceName);
    if (looked)
        found->second = factoryFile(deviceName);
    const auto& file = found->second;
    const auto folder = file.getParentDirectory().getFileName();
    const auto body = juce::Colour::fromHSV(static_cast<float>(std::abs(deviceName.hashCode() % 360)) / 360.0f, 0.45f, 0.7f, 1.0f);
    const auto dark = juce::Colour(0xFF182128), pale = juce::Colour(0xFFEDF3F6);
    const int knobs = knobCount(file);
    const auto knobRow = [&](juce::Rectangle<float> strip) {
        const float step = strip.getWidth() / static_cast<float>(knobs), radius = std::min(5.0f, step * 0.4f);
        for (int i = 0; i < knobs; ++i) {
            const juce::Point<float> centre{strip.getX() + step * (static_cast<float>(i) + 0.5f), strip.getCentreY()};
            const float angle = 1.2f * std::sin(static_cast<float>(i) * 2.1f);
            g.setColour(dark);
            g.fillEllipse(juce::Rectangle<float>(2.0f * radius, 2.0f * radius).withCentre(centre));
            g.setColour(pale);
            g.drawLine({centre, centre + juce::Point<float>(std::sin(angle), -std::cos(angle)) * radius}, 1.0f);
        }
    };

    if (folder == "amps") {
        constexpr const char* heads[] = {"Marshall", "Orange", "ENGL", "Mesa", "Hiwatt"};
        const bool head = std::any_of(std::begin(heads), std::end(heads),
                                      [&deviceName](const char* brand) { return deviceName.startsWith(brand); });
        auto unit = area.withSizeKeepingCentre(std::min(area.getWidth(), area.getHeight() * 1.6f), area.getHeight());
        const auto speaker = [&](juce::Rectangle<float> grille) {
            g.setColour(dark.brighter(0.15f));
            g.fillRoundedRectangle(grille, 3.0f);
            g.setColour(dark);
            g.fillEllipse(grille.withSizeKeepingCentre(grille.getHeight() * 0.7f, grille.getHeight() * 0.7f));
        };
        g.setColour(body);
        if (head) {
            auto top = unit.removeFromTop(unit.getHeight() * 0.35f);
            g.fillRoundedRectangle(top.reduced(6.0f, 0.0f), 3.0f);
            knobRow(top.reduced(10.0f, 4.0f));
            g.fillRoundedRectangle(unit.reduced(0.0f, 2.0f), 3.0f);
            speaker(unit.reduced(5.0f, 6.0f));
        } else {
            g.fillRoundedRectangle(unit, 4.0f);
            knobRow(unit.removeFromTop(unit.getHeight() * 0.28f).reduced(8.0f, 3.0f));
            speaker(unit.reduced(5.0f, 4.0f));
        }
    } else if (folder == "studio") {
        const bool compressor = deviceName.containsIgnoreCase("compress") || deviceName.contains("LA-2A") || deviceName.contains("1176");
        const auto unit = area.withSizeKeepingCentre(std::min(area.getWidth(), area.getHeight() * 3.0f),
                                                     area.getHeight() * (compressor ? 0.95f : 0.55f));
        g.setColour(body);
        g.fillRoundedRectangle(unit, 2.0f);
        g.setColour(dark);
        for (const float x : {unit.getX() + 4.0f, unit.getRight() - 4.0f})
            g.fillEllipse(juce::Rectangle<float>(4.0f, 4.0f).withCentre({x, unit.getCentreY()}));
        auto face = unit.reduced(10.0f, 4.0f);
        if (compressor) {
            const auto vu = face.removeFromLeft(face.getHeight() * 1.4f).reduced(0.0f, 2.0f);
            g.setColour(pale);
            g.fillRoundedRectangle(vu, 3.0f);
            juce::Path arc;
            arc.addCentredArc(vu.getCentreX(), vu.getBottom() - 3.0f, vu.getWidth() * 0.4f, vu.getHeight() * 0.7f, 0.0f, -0.9f, 0.9f, true);
            g.setColour(dark);
            g.strokePath(arc, juce::PathStrokeType(1.0f));
            g.drawLine(vu.getCentreX(), vu.getBottom() - 3.0f, vu.getX() + vu.getWidth() * 0.75f, vu.getY() + 4.0f, 1.5f);
        }
        knobRow(face);
    } else {
        const auto pedal = area.withSizeKeepingCentre(std::min(area.getWidth(), area.getHeight() * 1.25f), area.getHeight());
        g.setColour(body);
        g.fillRoundedRectangle(pedal, 5.0f);
        auto face = pedal.reduced(5.0f);
        knobRow(face.removeFromTop(face.getHeight() * 0.4f));
        g.setColour(dark);
        g.fillEllipse(juce::Rectangle<float>(12.0f, 12.0f).withCentre({pedal.getCentreX(), pedal.getBottom() - 12.0f}));
    }
}

}  // namespace livewdf::editor::DevicePicture

#pragma once

#include <juce_graphics/juce_graphics.h>

#include <algorithm>

namespace livewdf::glow {

// CPU is drawn as rings and chips, blue through amber to red, so it never reads as an audio level meter.
inline juce::Colour getColourCpu(float share) {
    const juce::Colour blue(0xFF5B9BD5), amber(0xFFE3B85E), red(0xFFE77870);
    if (share < .6f)
        return blue;
    if (share < .85f)
        return blue.interpolatedWith(amber, (share - .6f) / .25f);
    return amber.interpolatedWith(red, std::min(1.0f, (share - .85f) / .15f));
}

// A 270-degree ring: the arc fills to `level`, a dot sits at the `budget`, a short outer mark at the `peak`.
inline void drawCpuRing(juce::Graphics& g, juce::Rectangle<float> area, float level, float peak, float budget) {
    const auto box = area.withSizeKeepingCentre(std::min(area.getWidth(), area.getHeight()), std::min(area.getWidth(), area.getHeight()));
    const float radius = box.getWidth() * .5f - 2.0f, stroke = std::max(1.5f, radius * .3f);
    const auto centre = box.getCentre();
    constexpr float start = -2.356f, sweep = 4.712f;
    const auto angle = [&](float share) { return start + sweep * std::clamp(share, 0.0f, 1.0f); };
    const auto arc = [&](float to) {
        juce::Path path;
        path.addCentredArc(centre.x, centre.y, radius, radius, 0.0f, start, to, true);
        return path;
    };
    g.setColour(juce::Colour(0xFF2A3A46));
    g.strokePath(arc(start + sweep), juce::PathStrokeType(stroke));
    if (level > 0.0f) {
        g.setColour(getColourCpu(level));
        g.strokePath(arc(angle(level)), juce::PathStrokeType(stroke));
    }
    const auto at = [&](float share, float r) {
        return centre + juce::Point<float>(std::sin(angle(share)), -std::cos(angle(share))) * r;
    };
    if (peak > 0.0f) {
        g.setColour(juce::Colour(0xFFEDF3F6));
        g.drawLine(juce::Line<float>(at(peak, radius + stroke * .5f), at(peak, radius + stroke * .5f + 2.0f)), 1.2f);
    }
    if (budget > 0.0f) {
        g.setColour(juce::Colour(0xFFEDF3F6));
        g.fillEllipse(juce::Rectangle<float>(2.5f, 2.5f).withCentre(at(budget, radius)));
    }
}

// A small chip with pins, the sign for "this is CPU".
inline void drawChip(juce::Graphics& g, juce::Rectangle<float> area, juce::Colour colour) {
    const auto box = area.withSizeKeepingCentre(std::min(area.getWidth(), area.getHeight()), std::min(area.getWidth(), area.getHeight()));
    const auto body = box.reduced(box.getWidth() * .22f);
    g.setColour(colour);
    g.drawRoundedRectangle(body, 1.5f, 1.2f);
    for (int i = 1; i <= 3; ++i) {
        const float t = body.getY() + body.getHeight() * static_cast<float>(i) / 4.0f;
        const float s = body.getX() + body.getWidth() * static_cast<float>(i) / 4.0f;
        g.drawLine(box.getX(), t, body.getX(), t, 1.0f);
        g.drawLine(body.getRight(), t, box.getRight(), t, 1.0f);
        g.drawLine(s, box.getY(), s, body.getY(), 1.0f);
        g.drawLine(s, body.getBottom(), s, box.getBottom(), 1.0f);
    }
}

} // namespace livewdf::glow

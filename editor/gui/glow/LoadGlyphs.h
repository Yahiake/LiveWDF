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

// A circuit's cost against its budget in the owner's four bands: fits well, little headroom, only just, does not fit.
inline juce::Colour getColourBudget(float share) {
    return share > 1.0f ? juce::Colour(0xFFD0423A) : share >= .8f ? juce::Colour(0xFFD9702A)
         : share >= .6f ? juce::Colour(0xFFC9A80F) : juce::Colour(0xFF3FA45B);
}

// A 270-degree ring: the arc fills to `level`, a dot sits at the `budget`, a tick across the track at the `peak`.
inline void drawCpuRing(juce::Graphics& g, juce::Rectangle<float> area, float level, float peak, float budget) {
    const float size = std::min(area.getWidth(), area.getHeight());
    const float stroke = std::clamp(size * .12f, 1.5f, 3.0f), radius = size * .5f - stroke * .5f - .5f;
    const auto centre = area.getCentre();
    constexpr float start = -2.356f, sweep = 4.712f;
    const auto angle = [&](float share) { return start + sweep * std::clamp(share, 0.0f, 1.0f); };
    const juce::PathStrokeType pen(stroke, juce::PathStrokeType::curved, juce::PathStrokeType::rounded);
    const auto arc = [&](float to) {
        juce::Path path;
        path.addCentredArc(centre.x, centre.y, radius, radius, 0.0f, start, to, true);
        return path;
    };
    const juce::Colour light(0xFFEDF3F6);
    g.setColour(light.withAlpha(.1f));
    g.strokePath(arc(start + sweep), pen);
    if (level > 0.0f) {
        g.setColour(getColourCpu(level));
        g.strokePath(arc(angle(level)), pen);
    }
    const auto at = [&](float share, float r) {
        return centre + juce::Point<float>(std::sin(angle(share)), -std::cos(angle(share))) * r;
    };
    if (peak > 0.0f) {
        g.setColour(light.withAlpha(.85f));
        g.drawLine(juce::Line<float>(at(peak, radius - stroke * .5f), at(peak, radius + stroke * .5f)), 1.2f);
    }
    if (budget > 0.0f) {
        g.setColour(light);
        g.fillEllipse(juce::Rectangle<float>(stroke * .8f, stroke * .8f).withCentre(at(budget, radius)));
    }
}

// A thin ring around a thread's ring: the right engines it waits for, in the same colours as their load.
inline void drawRightRing(juce::Graphics& g, juce::Rectangle<float> area, float level) {
    const float size = std::min(area.getWidth(), area.getHeight()), stroke = std::max(1.0f, size * .05f), radius = size * .5f - stroke;
    juce::Path track, fill;
    track.addCentredArc(area.getCentreX(), area.getCentreY(), radius, radius, 0.0f, -2.356f, 2.356f, true);
    fill.addCentredArc(area.getCentreX(), area.getCentreY(), radius, radius, 0.0f, -2.356f, -2.356f + 4.712f * std::clamp(level, 0.0f, 1.0f), true);
    const juce::PathStrokeType pen(stroke, juce::PathStrokeType::curved, juce::PathStrokeType::rounded);
    g.setColour(juce::Colour(0xFFEDF3F6).withAlpha(.1f));
    g.strokePath(track, pen);
    g.setColour(getColourCpu(level));
    g.strokePath(fill, pen);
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

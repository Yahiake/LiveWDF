#pragma once

#include "FitRecord.h"
#include "Layout.h"

namespace livewdf::view {

/// The bare unit, what is printed on it, and its parts: whatever moves, lights or is pressed. Unit and print together are painted through
/// Painter::cached, so that a change of a value costs only the parts.
struct Layers {
    bool unit = true, print = true, parts = true;
    bool caps = true;  // of knobs and sliders in a photograph, which lie over the print; the others' are among the parts
};

/// Pictures instead of shapes. Whatever there is none of is drawn.
struct Front {
    /// The bare unit, filling Layout::extent, with its holes, jacks, unlit lamps, buttons and keys; and the same with the buttons in.
    ImageId plate{}, pushed{};
    /// A part by name and, where it is not of its standard colour, colours; `layer` is what lies over or under it: light, shadow.
    std::function<ImageId(const std::string& name, const std::vector<Colour>& colours, const std::string& layer)> part{};
    /// The plate's mean colour in a part of it, as shares of its sides.
    std::function<Colour(const Rect& share)> ground{};
    /// Of a plate that is a photograph: the look is to be drawn as this has it.
    std::optional<FitRecord> record{};
};

void draw(Painter& painter, const Look& look, const Layout& layout, Layers layers, const Front& front = {});

/// A waveform a synth prints as a picture, over a box of 1 by 1; null for any other word.
const std::vector<Point>* waveform(const std::string& name);

}  // namespace livewdf::view

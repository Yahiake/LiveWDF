#pragma once

#include "Layout.h"

namespace livewdf::view {

/// The bare unit, what is printed on it, and its parts: whatever moves, lights or is pressed. Unit and print together are painted through
/// Painter::cached, so that a change of a value costs only the parts.
struct Layers {
    bool unit = true, print = true, parts = true;
};

/// `front`, a picture of the bare unit that fills Layout::extent, stands in for every shape of the unit layer.
void draw(Painter& painter, const Look& look, const Layout& layout, Layers layers, const ImageId& front = {});

/// A waveform a synth prints as a picture, over a box of 1 by 1; null for any other word.
const std::vector<Point>* waveform(const std::string& name);

}  // namespace livewdf::view

#pragma once

#include <juce_gui_basics/juce_gui_basics.h>

namespace livewdf::editor::DevicePicture {

/// Draws the device a factory circuit models into `area`. Output blocks name their kind first:
/// "Cabinet: <impulse>", "Echo: <type>", "Reverb: <impulse>". Message thread only; cached per name and size.
void draw(juce::Graphics& g, juce::Rectangle<float> area, const juce::String& deviceName);

}  // namespace livewdf::editor::DevicePicture

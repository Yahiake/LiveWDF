#pragma once

#include <juce_gui_basics/juce_gui_basics.h>

namespace livewdf::editor::DevicePicture {

/// Draws the device a factory circuit models into `area`: its shipped picture if one exists, else a drawing.
/// Message thread only; both are cached per device.
void draw(juce::Graphics& g, juce::Rectangle<float> area, const juce::String& deviceName);

}  // namespace livewdf::editor::DevicePicture

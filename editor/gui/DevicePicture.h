#pragma once

#include <juce_gui_basics/juce_gui_basics.h>

/// In schematics/device-looks.json an item's `control` is the label of the part it shows in the device's circuit file (a
/// list when one switch moves several parts, null when the circuit lacks it), so other hosts can lay out a playable panel
/// from the same data. Playing surfaces carry their range: `keys` its MIDI notes, `steps` its count `n`.
namespace livewdf::editor::DevicePicture {

/// Draws the device a factory circuit models into `area`. Output blocks name their kind first:
/// "Cabinet: <impulse>", "Reverb: <impulse>". `amp`: the rig plays it as an amp, so a user circuit gets the amp's
/// plain look. Message thread only; cached per name and size.
void draw(juce::Graphics& g, juce::Rectangle<float> area, const juce::String& deviceName, bool amp = false);

/// The look of a device whose panel can be played, for a live view to keep and change: an own copy whose items name their
/// `control`, void for any other device. Live views set an item's position in place ("v", "on", "down", "lit", "pressed",
/// "plugged", "held"), and "idle" for a control the circuit lacks, drawn faint.
juce::var playableLook(const juce::String& deviceName);
/// Draws such a look across `area`, and only what the clip region touches.
void drawPanel(juce::Graphics& g, juce::Rectangle<float> area, const juce::var& look);
/// Where `item` of `look` lies when the look is drawn across `area`.
juce::Rectangle<float> itemBounds(juce::Rectangle<float> area, const juce::var& look, const juce::var& item);
/// Whether a switch's first option lies at its top or right, as the option names printed beside it tell; an item whose
/// lettering names none says so with `flip`.
bool runsBack(const juce::var& look, const juce::var& item, const juce::StringArray& options);
/// The MIDI note under `at` on a `keys` item drawn in `keys`, -1 beside them.
int keyAt(juce::Rectangle<float> keys, const juce::var& item, juce::Point<float> at);

/// The rig's own DSP devices carry " (DSP)" in their file names; shown names drop it for a small DSP tag.
bool isDsp(const juce::String& deviceName);
juce::String shownName(const juce::String& deviceName);
float dspTagWidth(const juce::Font& font, const juce::String& text = "DSP");
/// The tag beside text in `font`, its left edge at `x`, centred on `centreY`.
void drawDspTag(juce::Graphics& g, float x, float centreY, const juce::Font& font, const juce::String& text = "DSP",
                juce::Colour fill = juce::Colour(0xFF2A7F92));

/// A name on up to `maxLines` lines broken between words, at the largest size down to 9 that fits, so no word is ever
/// split, a DSP device's tag after its last word; what still does not fit ends in an ellipsis.
void drawName(juce::Graphics& g, const juce::String& deviceName, juce::Rectangle<float> area, float size, int maxLines,
              juce::Justification justification);

}  // namespace livewdf::editor::DevicePicture

#pragma once
// What feeds the standalone's rig: one device input on both sides, or inputs 1+2 as a stereo pair. JUCE's player copies
// a lone active input channel to every processor input, so the choice is just which device channels are open. It belongs
// to the machine and sits in the standalone's settings next to audioSetup; a device without the chosen input plays input
// 1 and the choice waits for the device to come back.

namespace juce { class StandalonePluginHolder; }

namespace livewdf::StandaloneInput {

// Opens the chosen channels whenever the audio device changes; apps with an audio input call it.
void follow(juce::StandalonePluginHolder&);
// JUCE's Audio/MIDI settings dialog with the input choice in place of its channel toggles.
void showSettings(juce::StandalonePluginHolder&);

}

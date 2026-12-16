#pragma once

#include <juce_audio_basics/juce_audio_basics.h>

namespace livewdf {

// Tightness moves the phase toward the minimum phase of the same magnitude,
// transparency moves the magnitude toward flat with the phase kept. Both are
// 0..1, the result keeps the IR's length and its loudness on a guitar amp.
juce::AudioBuffer<float> shapeCabinet(const juce::AudioBuffer<float>& ir, double sampleRate, float tightness,
                                      float transparency);

} // namespace livewdf

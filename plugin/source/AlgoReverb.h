#pragma once

#include <juce_dsp/juce_dsp.h>

#include <array>
#include <span>
#include <vector>

namespace livewdf {

/// The shape of an algorithmic reverb, as a pedal's spec gives it: input allpass chains, then a tank of modulated
/// delay lines, each with an optional allpass in its loop, mixed back by a feedback matrix and read out by taps.
struct ReverbTopology {
    struct Allpass {
        float seconds = 0.0f, gain = 0.0f;
    };
    struct Line {
        float seconds = 0.0f;
        std::array<float, 2> input{};
        /// Multiply the mod rate and depth controls; phase in turns.
        float lfoRate = 1.0f, lfoDepth = 1.0f, lfoPhase = 0.0f;
        Allpass allpass{};
    };
    /// Reads a line `seconds` back from its write point at size 1, or its damped output when negative.
    struct Tap {
        size_t line = 0;
        float seconds = -1.0f;
        std::array<float, 2> gains{};
    };
    static constexpr size_t maxLines = 16, maxDiffusers = 8;

    std::span<const Line> lines;
    /// Row-major lines x lines; empty for a Householder reflection.
    std::span<const float> feedback;
    std::span<const Tap> taps;
    std::array<std::array<Allpass, maxDiffusers>, 2> diffusers{};
    float lowCrossoverHz = 250.0f, shimmerWindowSeconds = 0.05f;

    /// A plain eight-line hall, the core's own configuration until a pedal's spec replaces it.
    static const ReverbTopology& hall() noexcept;
};

struct ReverbControls {
    float decaySeconds = 2.0f, sizeScale = 1.0f;
    float lowDecayRatio = 1.0f, highDecayRatio = 0.5f, dampHz = 5000.0f;
    /// Scales the topology's diffuser gains.
    float diffusion = 1.0f;
    float modMs = 0.3f, modHz = 0.7f;
    float lowCutHz = 60.0f, highCutHz = 9000.0f;
    /// The pitch shifter's input: the tank's output (regeneration) and the dry signal.
    float shimmer = 0.0f, shimmerInput = 0.0f;
    std::array<float, 2> shimmerSemitones{12.0f, 0.0f}, shimmerVoices{1.0f, 0.0f};
    float bloomSeconds = 0.0f;
    /// Holds the tail forever and lets nothing new in.
    bool hold = false;
};

/// Low cut and a 12 dB high cut on the wet signal, following their corner frequencies smoothly.
class WetTone {
public:
    void process(juce::dsp::AudioBlock<float>, float lowCutHz, float highCutHz, float rate) noexcept;

private:
    float lowCutHz_ = 0.0f, highCutHz_ = 0.0f;
    std::array<std::array<float, 3>, 2> state_{};
};

/// Plays a ReverbTopology. Each line's delay is swept by its own LFO so the modes never ring, and loses lows, mids and
/// highs at their own rates. Shimmer pitches into the tank's input, so regeneration climbs a step each pass; bloom
/// swells the input in after every attack.
class AlgoReverb {
public:
    /// Allocates every buffer, so build it away from the audio thread.
    AlgoReverb(double sampleRate, const ReverbTopology&);

    void setControls(const ReverbControls& controls) noexcept { target_ = controls; }
    /// Replaces mono or stereo wet with the reverb alone.
    void process(juce::dsp::AudioBlock<float> wet) noexcept;

private:
    static constexpr size_t lines = ReverbTopology::maxLines;
    struct Allpass {
        std::vector<float> buffer;
        size_t position = 0;
        float gain = 0.0f;
        float process(float x, float scale) noexcept;
    };
    enum Smoothed : size_t { lineLength = 0, gainLow = lines, gainMid = 2 * lines, gainHigh = 3 * lines,
                             dampCoefficient = 4 * lines, diffusion, modDepth, size, inputGate, shimmer, shimmerInput,
                             voice, smoothedCount = voice + 2 };

    void updateTargets(size_t frames) noexcept;
    float read(const std::vector<float>& line, float delay) const noexcept;
    float shift(float input) noexcept;

    const ReverbTopology& topology_;
    const size_t count_;
    float rate_;
    ReverbControls target_;
    std::array<std::vector<float>, lines> lines_;
    std::array<Allpass, lines> loopAllpasses_;
    std::array<std::vector<Allpass>, 2> diffusers_;
    std::vector<float> shimmerBuffer_;
    size_t lineMask_, shimmerMask_, position_ = 0, shimmerPosition_ = 0;
    std::array<float, smoothedCount> now_{}, step_{};
    bool started_ = false;
    std::array<float, lines> out_{}, lowState_{}, highState_{}, lfoCos_{}, lfoSin_{}, lfoStepCos_{}, lfoStepSin_{};
    float lowCoefficient_, envelopeRelease_, envelopeAttack_, slowAttack_ = 1.0f;
    float fastEnvelope_ = 0.0f, slowEnvelope_ = 0.0f, shimmerFeed_ = 0.0f;
    std::array<float, 2> shimmerPhase_{}, shimmerStep_{};
    WetTone tone_;
};

/// The reverb page's knobs an emulated pedal maps its own controls onto: five generic ones and its type switch, then
/// the slot's own pre-delay and level.
enum class ReverbKnob { decay, tone, mod, param1, param2, type, preDelay, mix };
inline constexpr const char* reverbKnobParams[] = {"reverb_decay", "reverb_tone", "reverb_mod", "reverb_param1",
                                                   "reverb_param2", "reverb_type", "reverb_predelay", "reverb_mix"};
using ReverbKnobValues = std::array<float, 6>;

struct ReverbMapping {
    float ReverbControls::* field = nullptr;
    float min = 0.0f, max = 1.0f;
    bool exponential = false;
};
using ReverbMappings = std::array<ReverbMapping, 5>;

struct ReverbMode {
    const char* name = nullptr;
    const ReverbTopology* topology = nullptr;
    ReverbControls base{};
    /// A factory spring the mode plays through the convolution instead: springs are physical, best captured.
    const char* impulse = nullptr;
    ReverbMappings overrides{};
};

/// An emulated reverb pedal, built from its spec: its knobs as the page shows them, and how they and its modes set the
/// core. It joins the reverb picker with an entry of the same id in OutputEffects' factory reverbs.
struct ReverbDevice {
    struct Label {
        ReverbKnob knob = ReverbKnob::decay;
        const char* text = nullptr;
    };
    const char* id;
    float tailSeconds;
    std::array<Label, 8> knobs;
    ReverbMappings mappings;
    std::array<ReverbMode, 12> modes;

    int modeCount() const noexcept;
    size_t modeIndex(float type) const noexcept;
    ReverbControls controls(const ReverbKnobValues&) const noexcept;
    static const ReverbDevice* find(juce::StringRef id) noexcept;
};

} // namespace livewdf

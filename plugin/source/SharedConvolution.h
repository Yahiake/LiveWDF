#pragma once

#include <juce_dsp/juce_dsp.h>

namespace livewdf {

/// A convolution on one background loader for the whole process, instead of JUCE's thread per convolution.
/// JUCE's queue takes one producer at a time, and a reset pushes too, so producers take turns here; the audio thread
/// only ever tries. load() finishes the impulse before it returns, so processing itself never pushes.
class SharedConvolution {
public:
    explicit SharedConvolution(int headSize = 0) : convolution_(juce::dsp::Convolution::NonUniform{headSize}, loader_->queue) {}

    void load(juce::AudioBuffer<float> response, double rate, const juce::dsp::ProcessSpec& spec) {
        using Convolution = juce::dsp::Convolution;
        {
            const juce::SpinLock::ScopedLockType turn(loader_->producer);
            convolution_.loadImpulseResponse(std::move(response), rate, Convolution::Stereo::yes, Convolution::Trim::no,
                                             Convolution::Normalise::no);
        }
        convolution_.prepare(spec);
    }

    /// False when another instance is pushing right now: try again at the next block.
    bool tryReset() noexcept {
        const juce::SpinLock::ScopedTryLockType turn(loader_->producer);
        if (turn.isLocked())
            convolution_.reset();
        return turn.isLocked();
    }

    void process(juce::dsp::AudioBlock<float> block) noexcept {
        convolution_.process(juce::dsp::ProcessContextReplacing<float>(block));
    }

    int size() const noexcept { return convolution_.getCurrentIRSize(); }

private:
    struct Loader {
        juce::SpinLock producer;
        juce::dsp::ConvolutionMessageQueue queue;
    };
    // Counted, not a static: a static's thread would be joined while the host unloads the plugin, which hangs on Windows.
    juce::SharedResourcePointer<Loader> loader_;
    juce::dsp::Convolution convolution_;
};

} // namespace livewdf

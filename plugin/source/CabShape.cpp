#include "CabShape.h"

#include <juce_dsp/juce_dsp.h>

#include <cmath>
#include <complex>
#include <vector>

namespace livewdf {

juce::AudioBuffer<float> shapeCabinet(const juce::AudioBuffer<float>& ir, float tightness, float transparency) {
    using Complex = std::complex<float>;
    const auto length = static_cast<size_t>(ir.getNumSamples());
    // 4x zero padding keeps the cepstrum from aliasing and the phase step per bin small.
    const int order = juce::jmax(4, juce::roundToInt(std::ceil(std::log2(static_cast<double>(length)))) + 2);
    const size_t size = size_t{1} << order, half = size / 2;
    juce::dsp::FFT fft(order);
    std::vector<Complex> spectrum(size), work(size), scratch(size);
    const auto transform = [&](std::vector<Complex>& data, bool inverse) {
        scratch = data;
        fft.perform(scratch.data(), data.data(), inverse);
    };
    juce::AudioBuffer<float> result(ir.getNumChannels(), ir.getNumSamples());
    result.clear();
    // This power makes equal knob turns move the energy arrival time about evenly.
    const float excessShare = std::pow(tightness, 1.5f);

    // Minimum-phase phase of a log magnitude via the folded real cepstrum.
    const auto minimumPhase = [&](const std::vector<float>& logMagnitude) {
        for (size_t k = 0; k < size; ++k) work[k] = logMagnitude[std::min(k, size - k)];
        transform(work, true);
        for (size_t n = 1; n < half; ++n) work[n] *= 2.0f;
        std::fill(work.begin() + static_cast<std::ptrdiff_t>(half + 1), work.end(), Complex{});
        transform(work, false);
        std::vector<float> phase(half + 1);
        for (size_t k = 0; k <= half; ++k) phase[k] = work[k].imag();
        return phase;
    };

    for (int channel = 0; channel < ir.getNumChannels(); ++channel) {
        const auto* source = ir.getReadPointer(channel);
        std::fill(spectrum.begin(), spectrum.end(), Complex{});
        double energy = 0.0, sum = 0.0;
        for (size_t n = 0; n < length; ++n) {
            spectrum[n] = source[n];
            energy += static_cast<double>(source[n]) * source[n];
            sum += source[n];
        }
        if (energy <= 0.0) continue;
        // Unwrap from a positive DC bin so the excess phase starts at zero.
        const float polarity = sum < 0.0 ? -1.0f : 1.0f;
        transform(spectrum, false);

        float peak = 0.0f;
        for (size_t k = 0; k <= half; ++k) peak = std::max(peak, std::abs(spectrum[k]));
        // Phase 60 dB down is noise, which a flat cab would bring up to full level.
        const float logFloor = std::log(peak * 1.0e-3f);
        std::vector<float> logMagnitude(half + 1), shaped(half + 1);
        for (size_t k = 0; k <= half; ++k) {
            logMagnitude[k] = std::log(std::max(std::abs(spectrum[k]), peak * 1.0e-5f));
            shaped[k] = (1.0f - transparency) * logMagnitude[k];
        }
        // The cab's phase is its minimum phase plus an all-pass excess phase.
        // Unwrapping that smooth all-pass bin by bin avoids unwrapping the raw
        // phase through the noisy notches. The minimum phase follows the
        // shaped magnitude, which keeps a flat cab causal.
        const auto ownMinimum = minimumPhase(logMagnitude);
        const auto targetMinimum = transparency > 0.0f ? minimumPhase(shaped) : ownMinimum;
        float excess = 0.0f;
        Complex previous{1.0f, 0.0f};
        for (size_t k = 0; k <= half; ++k) {
            const auto allPass = polarity * spectrum[k] * std::polar(1.0f, -ownMinimum[k]);
            if (k > 0 && logMagnitude[k] > logFloor) excess += std::arg(allPass * std::conj(previous));
            previous = allPass;
            shaped[k] = std::exp(shaped[k]);
            work[k] = std::polar(shaped[k], targetMinimum[k] + (1.0f - excessShare) * excess);
        }
        for (size_t k = 1; k < half; ++k) work[size - k] = std::conj(work[k]);
        // A fraction of the excess phase rings ahead of the first sample.
        // Alternating projections onto the IR's span and the target magnitude
        // make it causal with the magnitude kept close.
        for (int pass = 0;; ++pass) {
            transform(work, true);
            for (size_t n = 0; n < size; ++n) work[n] = n < length ? work[n].real() : 0.0f;
            if (pass == 40) break;
            transform(work, false);
            for (size_t k = 0; k < size; ++k) work[k] = std::polar(shaped[std::min(k, size - k)], std::arg(work[k]));
        }

        auto* out = result.getWritePointer(channel);
        double shapedEnergy = 0.0, alignment = 0.0;
        for (size_t n = 0; n < length; ++n) {
            out[n] = polarity * work[n].real();
            shapedEnergy += static_cast<double>(out[n]) * out[n];
            alignment += static_cast<double>(out[n]) * source[n];
        }
        // An excess phase near pi through the cab's band inverts it on the way
        // to minimum phase, so keep the sign that matches the original.
        const float sign = alignment < 0.0 ? -1.0f : 1.0f;
        result.applyGain(channel, 0, ir.getNumSamples(), sign * static_cast<float>(std::sqrt(energy / shapedEnergy)));
    }
    return result;
}

} // namespace livewdf

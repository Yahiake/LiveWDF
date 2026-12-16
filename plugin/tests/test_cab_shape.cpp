#include "../source/CabShape.h"

#include <juce_audio_formats/juce_audio_formats.h>
#include <juce_dsp/juce_dsp.h>

#include <complex>
#include <iostream>
#include <memory>
#include <vector>

namespace {

using Buffer = juce::AudioBuffer<float>;

std::vector<float> magnitudeDb(const Buffer& ir) {
    constexpr int order = 15;
    juce::dsp::FFT fft(order);
    std::vector<std::complex<float>> in(1 << order), out(in.size());
    for (int n = 0; n < ir.getNumSamples(); ++n) in[static_cast<size_t>(n)] = ir.getSample(0, n);
    fft.perform(in.data(), out.data(), false);
    std::vector<float> db(out.size() / 2);
    for (size_t k = 0; k < db.size(); ++k) db[k] = juce::Decibels::gainToDecibels(std::abs(out[k]), -300.0f);
    return db;
}

float firstMillisecondEnergy(const Buffer& ir) {
    float early = 0.0f, total = 0.0f;
    for (int n = 0; n < ir.getNumSamples(); ++n) {
        const float power = ir.getSample(0, n) * ir.getSample(0, n);
        total += power;
        if (n < 48) early += power;
    }
    return early / total;
}

} // namespace

int main() {
    juce::WavAudioFormat wav;
    const std::unique_ptr<juce::AudioFormatReader> reader(
        wav.createReaderFor(new juce::FileInputStream(juce::File(CAB_IR)), true));
    Buffer cab(1, static_cast<int>(reader->lengthInSamples));
    reader->read(&cab, 0, cab.getNumSamples(), 0, true, false);

    const auto tight = livewdf::shapeCabinet(cab, reader->sampleRate, 1.0f, 0.0f);
    const auto original = magnitudeDb(cab), tightDb = magnitudeDb(tight);
    const auto flatDb = magnitudeDb(livewdf::shapeCabinet(cab, reader->sampleRate, 0.0f, 1.0f));
    const float peakDb = *std::max_element(original.begin(), original.end());
    float tightError = 0.0f, flatLow = 1.0e9f, flatHigh = -1.0e9f;
    // An 84 ms IR resolves nothing below about 50 Hz.
    for (size_t k = original.size() / 480; k < original.size(); ++k) {
        if (original[k] > peakDb - 60.0f) tightError = std::max(tightError, std::abs(tightDb[k] - original[k]));
        flatLow = std::min(flatLow, flatDb[k]);
        flatHigh = std::max(flatHigh, flatDb[k]);
    }
    const bool ok = tightError < 0.1f && flatHigh - flatLow < 0.1f
                    && firstMillisecondEnergy(tight) > firstMillisecondEnergy(cab) + 0.05f;
    if (!ok)
        std::cerr << "tight error " << tightError << " dB, flat spread " << flatHigh - flatLow << " dB, first ms "
                  << firstMillisecondEnergy(cab) << " -> " << firstMillisecondEnergy(tight) << "\n";
    return ok ? 0 : 1;
}

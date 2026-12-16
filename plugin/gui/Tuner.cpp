#include "Tuner.h"
#include "Fonts.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace livewdf {

namespace {
const juce::Colour inTune{0xFF00E5FF}, needle{0xFFFFB800}, text{0xFFE2E8F0}, dim{0xFF94A3B8}, line{0xFF262E3B};
constexpr int referenceHeight = 56;
constexpr float strobePeriod = 24.0f;

juce::File referenceFile() {
    return juce::File::getSpecialLocation(juce::File::userApplicationDataDirectory).getChildFile("LiveWDF").getChildFile("tuner-a4.txt");
}
} // namespace

Tuner::Tuner(const ScopeAudioBuffer& input) : input_(input) {
    setOpaque(true);
    setWantsKeyboardFocus(true);
    const int stored = referenceFile().loadFileAsString().getIntValue();
    reference_.setRange(415.0, 466.0, 1.0);
    reference_.setValue(stored > 0 ? stored : 440, juce::dontSendNotification);
    reference_.setTextValueSuffix(" Hz");
    reference_.setTextBoxStyle(juce::Slider::TextBoxLeft, false, 80, 28);
    reference_.setTooltip("Reference pitch of A4");
    reference_.onValueChange = [this] {
        referenceFile().getParentDirectory().createDirectory();
        referenceFile().replaceWithText(juce::String(juce::roundToInt(reference_.getValue())));
    };
    addAndMakeVisible(reference_);
}

double Tuner::midi() const {
    return note_ - 12.0 * std::log2(reference_.getValue() / 440.0);
}

float Tuner::detectHz() {
    const int window = std::min(static_cast<int>(ScopeAudioBuffer::kCapacity / 2), juce::nextPowerOfTwo(juce::roundToInt(sampleRate_ / 12.0)));
    constexpr int settle = 256;
    input_.readRecent(samples_, static_cast<size_t>(window + settle));
    // Two poles at 1 kHz: the upper partials sharpen the correlation peak until the parabola below misreads it.
    const auto pole = static_cast<float>(std::exp(-juce::MathConstants<double>::twoPi * 1000.0 / sampleRate_));
    for (int pass = 0; pass < 2; ++pass)
        for (float state = 0.0f; auto& sample : samples_)
            sample = state = sample + (state - sample) * pole;
    float* x = samples_.data() + settle;
    const float mean = std::accumulate(x, x + window, 0.0f) / static_cast<float>(window);
    double energy = 0.0;
    for (int i = 0; i < window; ++i) {
        x[i] -= mean;
        energy += x[i] * x[i];
    }
    if (energy < 1.0e-7 * window)
        return 0.0f;

    // Autocorrelation by FFT, zero padded to twice the window so it does not wrap.
    const int size = 2 * window;
    if (!fft_ || fft_->getSize() != size)
        fft_ = std::make_unique<juce::dsp::FFT>(juce::roundToInt(std::log2(size)));
    correlation_.assign(static_cast<size_t>(2 * size), 0.0f);
    std::copy(x, x + window, correlation_.begin());
    fft_->performRealOnlyForwardTransform(correlation_.data(), true);
    for (size_t k = 0; k <= static_cast<size_t>(size / 2); ++k) {
        correlation_[2 * k] = correlation_[2 * k] * correlation_[2 * k] + correlation_[2 * k + 1] * correlation_[2 * k + 1];
        correlation_[2 * k + 1] = 0.0f;
    }
    fft_->performRealOnlyInverseTransform(correlation_.data());

    const int last = window / 2, shortest = static_cast<int>(sampleRate_ / 1500.0);
    float* n = correlation_.data();
    // Normalised square difference: the correlation over the energy of the overlapping parts.
    double overlap = 2.0 * energy;
    for (int tau = 0; tau <= last; ++tau) {
        n[tau] = overlap > 0.0 ? static_cast<float>(2.0 * n[tau] / overlap) : 0.0f;
        overlap -= x[tau] * x[tau] + x[window - 1 - tau] * x[window - 1 - tau];
    }
    // McLeod's pick: the first key maximum close to the highest, so a strong second harmonic is not an octave up.
    std::vector<int> peaks;
    int tau = 1, best = -1;
    while (tau < last && n[tau] > 0.0f)
        ++tau;
    for (; tau < last; ++tau) {
        if (n[tau] > 0.0f && (best < 0 || n[tau] > n[best]))
            best = tau;
        else if (n[tau] <= 0.0f && best >= 0)
            peaks.push_back(std::exchange(best, -1));
    }
    if (best >= 0 && best < last - 1)
        peaks.push_back(best);
    std::erase_if(peaks, [shortest](int peak) { return peak < shortest; });
    if (peaks.empty())
        return 0.0f;
    const float highest = n[*std::max_element(peaks.begin(), peaks.end(), [n](int a, int b) { return n[a] < n[b]; })];
    const int period = *std::find_if(peaks.begin(), peaks.end(), [n, highest](int peak) { return n[peak] >= 0.9f * highest; });
    const float before = n[period - 1], at = n[period], after = n[period + 1], curve = before - 2.0f * at + after;
    const float shift = curve < 0.0f ? 0.5f * (before - after) / curve : 0.0f;
    const float clarity = at - 0.25f * (before - after) * shift;
    return clarity < 0.8f ? 0.0f : static_cast<float>(sampleRate_ / (period + shift));
}

void Tuner::timerCallback() {
    if (const float hz = detectHz(); hz > 0.0f) {
        const double note = 69.0 + 12.0 * std::log2(hz / 440.0);
        recent_ = {recent_[1], recent_[2], note};
        recentCount_ = std::min(recentCount_ + 1, 3);
        auto sorted = recent_;
        std::sort(sorted.begin(), sorted.end());
        // A median of three drops a single octave slip; a move of over 30 cents is a new note and is shown at once.
        const double median = recentCount_ < 3 ? note : sorted[1];
        note_ = note_ < 0.0 || std::abs(median - note_) > 0.3 ? median : note_ + 0.3 * (median - note_);
        silentFrames_ = 0;
    } else if (++silentFrames_ > 20) {
        note_ = -1.0;
        recentCount_ = 0;
    }
    if (note_ >= 0.0)
        strobe_ = std::fmod(strobe_ + juce::jlimit(-10.0f, 10.0f, static_cast<float>(50.0 * (midi() - std::round(midi())))), strobePeriod);
    repaint();
}

void Tuner::paint(juce::Graphics& g) {
    g.fillAll(juce::Colour(0xFF0F1216));
    auto area = getLocalBounds().withTrimmedBottom(referenceHeight).reduced(24);
    area = area.withSizeKeepingCentre(std::min(area.getWidth(), 720), std::min(area.getHeight(), 320));
    const bool heard = note_ >= 0.0;
    const int nearest = juce::roundToInt(midi());
    const double cents = heard ? 100.0 * (midi() - nearest) : 0.0;
    const bool tuned = heard && std::abs(juce::roundToInt(cents)) <= 2;
    const auto colour = tuned ? inTune : needle;

    static constexpr const char* names[] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
    auto nameArea = area.removeFromTop(area.getHeight() / 2);
    juce::AttributedString name;
    name.setJustification(juce::Justification::centred);
    name.append(heard ? names[nearest % 12] : "--", editor::Fonts::bold(static_cast<float>(nameArea.getHeight()) * 0.8f),
                heard ? (tuned ? inTune : text) : line);
    if (heard)
        name.append(juce::String(nearest / 12 - 1), editor::Fonts::bold(static_cast<float>(nameArea.getHeight()) * 0.3f), dim);
    juce::TextLayout layout;
    layout.createLayout(name, static_cast<float>(nameArea.getWidth()));
    layout.draw(g, nameArea.toFloat());

    g.setFont(editor::Fonts::mono(15.0f));
    g.setColour(dim);
    const int shown = juce::roundToInt(cents);
    g.drawText(heard ? juce::String(440.0 * std::pow(2.0, (note_ - 69.0) / 12.0), 2) + " Hz   " + (shown > 0 ? "+" : "") + juce::String(shown) + " cents" : "Play a string",
               area.removeFromTop(28), juce::Justification::centred);

    auto meter = area.removeFromTop(64).reduced(0, 8).toFloat();
    const auto xAt = [meter](double c) { return meter.getX() + meter.getWidth() * static_cast<float>((juce::jlimit(-50.0, 50.0, c) + 50.0) / 100.0); };
    g.setColour(inTune.withAlpha(0.15f));
    g.fillRect(juce::Rectangle<float>::leftTopRightBottom(xAt(-2.0), meter.getY(), xAt(2.0), meter.getBottom()));
    for (int c = -50; c <= 50; c += 10) {
        g.setColour(c % 50 == 0 ? dim : line);
        g.fillRect(xAt(c) - 0.5f, meter.getY() + (c % 50 == 0 ? 0.0f : meter.getHeight() * 0.4f), 1.0f, meter.getHeight() * (c % 50 == 0 ? 1.0f : 0.6f));
    }
    if (heard) {
        g.setColour(colour);
        g.fillRoundedRectangle(xAt(cents) - 2.0f, meter.getY() - 4.0f, 4.0f, meter.getHeight() + 8.0f, 2.0f);
    }

    // The strobe drifts at a speed set by the cents off, so a single cent still shows as slow movement.
    const auto strobe = area.removeFromTop(28).toFloat();
    g.setColour(juce::Colour(0xFF14171C));
    g.fillRect(strobe);
    if (heard) {
        const juce::Graphics::ScopedSaveState clip(g);
        g.reduceClipRegion(strobe.toNearestInt());
        g.setColour(colour.withAlpha(0.8f));
        for (float x = strobe.getX() + strobe_ - strobePeriod; x < strobe.getRight(); x += strobePeriod)
            g.fillRect(x, strobe.getY(), strobePeriod / 2.0f, strobe.getHeight());
    }
    g.setColour(line);
    g.drawRect(strobe, 1.0f);

    g.setFont(editor::Fonts::mono(14.0f));
    g.setColour(dim);
    g.drawText("A4", reference_.getBounds().translated(-48, 0).withWidth(40), juce::Justification::centredRight);
}

void Tuner::resized() {
    reference_.setBounds(getLocalBounds().removeFromBottom(referenceHeight).withSizeKeepingCentre(180, 32));
}

bool Tuner::keyPressed(const juce::KeyPress& key) {
    if (key != juce::KeyPress::escapeKey || !onClose)
        return false;
    onClose();
    return true;
}

void Tuner::visibilityChanged() {
    if (isVisible())
        return startTimerHz(30);
    stopTimer();
    note_ = -1.0;
    recentCount_ = silentFrames_ = 0;
}

} // namespace livewdf

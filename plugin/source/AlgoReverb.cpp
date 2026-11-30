#include "AlgoReverb.h"

#include <algorithm>
#include <cmath>

namespace livewdf {
namespace {
using Block = juce::dsp::AudioBlock<float>;
using Line = ReverbTopology::Line;
using Tap = ReverbTopology::Tap;
constexpr float maxSize = 2.6f, maxModMs = 4.0f;

float onePole(float hz, float rate) noexcept { return 1.0f - std::exp(-juce::MathConstants<float>::twoPi * hz / rate); }
float smoothing(size_t frames, float rate, float seconds) noexcept {
    return 1.0f - std::exp(-static_cast<float>(frames) / (seconds * rate));
}

constexpr Line hallLines[] = {
    {0.0297f, {0.5f, 0.0f}, 1.0f, 1.0f, 0.0f / 8},   {0.0371f, {0.0f, 0.5f}, 0.83f, 1.0f, 1.0f / 8},
    {0.0411f, {0.5f, 0.0f}, 1.17f, 1.0f, 2.0f / 8},  {0.0437f, {0.0f, 0.5f}, 0.71f, 1.0f, 3.0f / 8},
    {0.0531f, {0.5f, 0.0f}, 1.29f, 1.0f, 4.0f / 8},  {0.0599f, {0.0f, 0.5f}, 0.93f, 1.0f, 5.0f / 8},
    {0.0673f, {0.5f, 0.0f}, 1.11f, 1.0f, 6.0f / 8},  {0.0731f, {0.0f, 0.5f}, 0.77f, 1.0f, 7.0f / 8},
};
constexpr Tap hallTaps[] = {
    {0, -1.0f, {0.5f, 0.5f}}, {1, -1.0f, {0.5f, -0.5f}}, {2, -1.0f, {-0.5f, 0.5f}}, {3, -1.0f, {-0.5f, -0.5f}},
    {4, -1.0f, {0.5f, 0.5f}}, {5, -1.0f, {0.5f, -0.5f}}, {6, -1.0f, {-0.5f, 0.5f}}, {7, -1.0f, {-0.5f, -0.5f}},
};
constexpr ReverbTopology hallTopology{hallLines, {}, hallTaps,
    {{{{{0.00477f, 0.6f}, {0.00359f, 0.6f}, {0.01273f, 0.6f}, {0.00931f, 0.6f}}},
      {{{0.00513f, 0.6f}, {0.00331f, 0.6f}, {0.01192f, 0.6f}, {0.00871f, 0.6f}}}}}};

// Pedals join here as their specs land.
constexpr std::array<ReverbDevice, 0> devices{};
} // namespace

const ReverbTopology& ReverbTopology::hall() noexcept { return hallTopology; }

int ReverbDevice::modeCount() const noexcept {
    return static_cast<int>(std::find_if(modes.begin(), modes.end(), [](const auto& m) { return m.name == nullptr; }) - modes.begin());
}

size_t ReverbDevice::modeIndex(float type) const noexcept {
    return static_cast<size_t>(std::clamp(static_cast<int>(std::lround(type)), 0, std::max(0, modeCount() - 1)));
}

ReverbControls ReverbDevice::controls(const ReverbKnobValues& values) const noexcept {
    const auto& chosen = modes[modeIndex(values[static_cast<size_t>(ReverbKnob::type)])];
    auto result = chosen.base;
    for (size_t i = 0; i < mappings.size(); ++i) {
        const auto& map = chosen.overrides[i].field != nullptr ? chosen.overrides[i] : mappings[i];
        const float x = std::isfinite(values[i]) ? std::clamp(values[i], 0.0f, 1.0f) : 0.5f;
        if (map.field != nullptr)
            result.*map.field = map.exponential ? map.min * std::pow(map.max / map.min, x) : std::lerp(map.min, map.max, x);
    }
    return result;
}

const ReverbDevice* ReverbDevice::find(juce::StringRef id) noexcept {
    for (const auto& device : devices)
        if (id == juce::StringRef(device.id))
            return &device;
    return nullptr;
}

void WetTone::process(Block wet, float lowCutHz, float highCutHz, float rate) noexcept {
    const float follow = lowCutHz_ > 0.0f ? smoothing(wet.getNumSamples(), rate, 0.05f) : 1.0f;
    lowCutHz_ += follow * (std::clamp(lowCutHz, 10.0f, 2000.0f) - lowCutHz_);
    highCutHz_ += follow * (std::clamp(highCutHz, 200.0f, 0.45f * rate) - highCutHz_);
    const float low = onePole(lowCutHz_, rate), high = onePole(highCutHz_, rate);
    for (size_t ch = 0; ch < std::min<size_t>(wet.getNumChannels(), state_.size()); ++ch) {
        auto& s = state_[ch];
        auto* samples = wet.getChannelPointer(ch);
        for (size_t i = 0; i < wet.getNumSamples(); ++i) {
            s[0] += low * (samples[i] - s[0]);
            s[1] += high * (samples[i] - s[0] - s[1]);
            s[2] += high * (s[1] - s[2]);
            samples[i] = s[2];
        }
    }
}

float AlgoReverb::Allpass::process(float x, float scale) noexcept {
    const float delayed = buffer[position], g = gain * scale;
    const float written = x + g * delayed;
    buffer[position] = written;
    if (++position == buffer.size())
        position = 0;
    return delayed - g * written;
}

AlgoReverb::AlgoReverb(double sampleRate, const ReverbTopology& topology)
    : topology_(topology), count_(std::min(topology.lines.size(), lines)), rate_(static_cast<float>(sampleRate)),
      lowCoefficient_(onePole(topology.lowCrossoverHz, rate_)), envelopeRelease_(1.0f - std::exp(-1.0f / (0.3f * rate_))),
      envelopeAttack_(1.0f - std::exp(-1.0f / (0.001f * rate_))) {
    const auto allpass = [this](ReverbTopology::Allpass stage) {
        return Allpass{std::vector<float>(static_cast<size_t>(std::max(1, juce::roundToInt(stage.seconds * rate_))), 0.0f), 0,
                       std::clamp(stage.gain, -0.95f, 0.95f)};
    };
    float longest = 0.0f;
    for (size_t k = 0; k < count_; ++k) {
        const auto& line = topology.lines[k];
        longest = std::max(longest, line.seconds * maxSize + 2.0f * maxModMs * 0.001f * std::max(1.0f, line.lfoDepth));
        if (line.allpass.seconds > 0.0f)
            loopAllpasses_[k] = allpass(line.allpass);
        lfoCos_[k] = std::cos(juce::MathConstants<float>::twoPi * line.lfoPhase);
        lfoSin_[k] = std::sin(juce::MathConstants<float>::twoPi * line.lfoPhase);
    }
    for (const auto& tap : topology.taps)
        longest = std::max(longest, tap.seconds * maxSize);
    const auto lineSize = static_cast<size_t>(juce::nextPowerOfTwo(static_cast<int>(longest * rate_) + 4));
    for (size_t k = 0; k < count_; ++k)
        lines_[k].assign(lineSize, 0.0f);
    lineMask_ = lineSize - 1;
    for (size_t ch = 0; ch < diffusers_.size(); ++ch)
        for (const auto& stage : topology.diffusers[ch])
            if (stage.seconds > 0.0f)
                diffusers_[ch].push_back(allpass(stage));
    shimmerBuffer_.assign(static_cast<size_t>(juce::nextPowerOfTwo(static_cast<int>(topology.shimmerWindowSeconds * rate_) + 4)), 0.0f);
    shimmerMask_ = shimmerBuffer_.size() - 1;
}

void AlgoReverb::updateTargets(size_t frames) noexcept {
    const auto& c = target_;
    std::array<float, smoothedCount> goal{};
    const float scale = std::clamp(c.sizeScale, 0.1f, maxSize), decay = std::max(c.decaySeconds, 0.05f);
    for (size_t k = 0; k < count_; ++k) {
        const auto& line = topology_.lines[k];
        const float delay = line.seconds * scale * rate_, loop = delay + line.allpass.seconds * rate_;
        const auto gain = [&](float ratio) {
            return c.hold ? 1.0f : std::pow(10.0f, -3.0f * loop / (rate_ * decay * std::max(ratio, 0.01f)));
        };
        goal[lineLength + k] = delay;
        goal[gainLow + k] = gain(c.lowDecayRatio);
        goal[gainMid + k] = gain(1.0f);
        goal[gainHigh + k] = gain(c.highDecayRatio);
    }
    goal[dampCoefficient] = onePole(std::clamp(c.dampHz, 500.0f, 0.45f * rate_), rate_);
    goal[diffusion] = std::clamp(c.diffusion, 0.0f, 1.0f);
    goal[modDepth] = std::clamp(c.modMs, 0.0f, maxModMs) * 0.001f * rate_;
    goal[size] = scale;
    goal[inputGate] = c.hold ? 0.0f : 1.0f;
    goal[shimmer] = std::clamp(c.shimmer, 0.0f, 1.0f);
    goal[shimmerInput] = std::clamp(c.shimmerInput, 0.0f, 1.0f);
    for (size_t v = 0; v < 2; ++v)
        goal[voice + v] = std::clamp(c.shimmerVoices[v], 0.0f, 1.0f);
    // Lengths glide slowly, so turning size bends the tail's pitch a little rather than tearing it.
    const float glide = smoothing(frames, rate_, 1.0f), settle = smoothing(frames, rate_, 0.05f);
    for (size_t p = 0; p < smoothedCount; ++p) {
        if (!started_)
            now_[p] = goal[p];
        step_[p] = (goal[p] - now_[p]) * (p < gainLow || p == size ? glide : settle) / static_cast<float>(frames);
    }
    started_ = true;
    for (size_t k = 0; k < count_; ++k) {
        const float w = juce::MathConstants<float>::twoPi * std::clamp(c.modHz * topology_.lines[k].lfoRate, 0.0f, 20.0f) / rate_;
        lfoStepCos_[k] = std::cos(w);
        lfoStepSin_[k] = std::sin(w);
        const float drift = 1.5f - 0.5f * (lfoCos_[k] * lfoCos_[k] + lfoSin_[k] * lfoSin_[k]);
        lfoCos_[k] *= drift;
        lfoSin_[k] *= drift;
    }
    slowAttack_ = c.bloomSeconds > 0.0f ? 1.0f - std::exp(-3.0f / (c.bloomSeconds * rate_)) : 1.0f;
    for (size_t v = 0; v < 2; ++v)
        shimmerStep_[v] = (std::exp2(std::clamp(c.shimmerSemitones[v], -24.0f, 24.0f) / 12.0f) - 1.0f)
                        / static_cast<float>(shimmerMask_ - 2);
}

float AlgoReverb::read(const std::vector<float>& line, float delay) const noexcept {
    const auto whole = static_cast<size_t>(delay);
    const float a = line[(position_ - whole) & lineMask_];
    return a + (delay - static_cast<float>(whole)) * (line[(position_ - whole - 1) & lineMask_] - a);
}

float AlgoReverb::shift(float input) noexcept {
    const size_t at = shimmerPosition_;
    shimmerBuffer_[at] = input;
    shimmerPosition_ = (at + 1) & shimmerMask_;
    const float span = static_cast<float>(shimmerMask_ - 2);
    const auto tap = [&](float phase) {
        const float delay = 1.0f + phase * span;
        const auto whole = static_cast<size_t>(delay);
        const float a = shimmerBuffer_[(at - whole) & shimmerMask_];
        return a + (delay - static_cast<float>(whole)) * (shimmerBuffer_[(at - whole - 1) & shimmerMask_] - a);
    };
    float result = 0.0f;
    for (size_t v = 0; v < 2; ++v) {
        auto& phase = shimmerPhase_[v];
        phase -= shimmerStep_[v];
        phase -= std::floor(phase);
        if (now_[voice + v] <= 0.0f)
            continue;
        // Two taps half a sweep apart, each faded out where it jumps back.
        const float s = std::sin(juce::MathConstants<float>::pi * phase), weight = s * s;
        result += now_[voice + v] * (weight * tap(phase) + (1.0f - weight) * tap(phase < 0.5f ? phase + 0.5f : phase - 0.5f));
    }
    return result;
}

void AlgoReverb::process(Block wet) noexcept {
    const size_t frames = wet.getNumSamples();
    if (frames == 0 || wet.getNumChannels() == 0)
        return;
    juce::ScopedNoDenormals noDenormals;
    updateTargets(frames);
    auto* left = wet.getChannelPointer(0);
    auto* right = wet.getNumChannels() > 1 ? wet.getChannelPointer(1) : nullptr;
    const auto& matrix = topology_.feedback;
    for (size_t i = 0; i < frames; ++i) {
        for (size_t p = 0; p < smoothedCount; ++p)
            now_[p] += step_[p];
        const float inLeft = left[i], inRight = right != nullptr ? right[i] : inLeft;
        const float level = std::abs(inLeft) + std::abs(inRight);
        fastEnvelope_ += (level > fastEnvelope_ ? envelopeAttack_ : envelopeRelease_) * (level - fastEnvelope_);
        slowEnvelope_ += (level > slowEnvelope_ ? slowAttack_ : envelopeRelease_) * (level - slowEnvelope_);
        const float gate = now_[inputGate] * (slowEnvelope_ < fastEnvelope_ ? slowEnvelope_ / fastEnvelope_ : 1.0f);
        std::array<float, 2> diffused{inLeft * gate + shimmerFeed_, inRight * gate + shimmerFeed_};
        for (size_t ch = 0; ch < 2; ++ch)
            for (auto& stage : diffusers_[ch])
                diffused[ch] = stage.process(diffused[ch], now_[diffusion]);

        float sum = 0.0f;
        for (size_t k = 0; k < count_; ++k) {
            float y = read(lines_[k], now_[lineLength + k] + now_[modDepth] * topology_.lines[k].lfoDepth * (1.0f + lfoSin_[k]));
            const float cosine = lfoCos_[k];
            lfoCos_[k] = cosine * lfoStepCos_[k] - lfoSin_[k] * lfoStepSin_[k];
            lfoSin_[k] = lfoSin_[k] * lfoStepCos_[k] + cosine * lfoStepSin_[k];
            if (!loopAllpasses_[k].buffer.empty())
                y = loopAllpasses_[k].process(y, 1.0f);
            lowState_[k] += lowCoefficient_ * (y - lowState_[k]);
            highState_[k] += now_[dampCoefficient] * (y - highState_[k]);
            out_[k] = now_[gainLow + k] * lowState_[k] + now_[gainMid + k] * (highState_[k] - lowState_[k])
                    + now_[gainHigh + k] * (y - highState_[k]);
            sum += out_[k];
        }
        float wetLeft = 0.0f, wetRight = 0.0f;
        for (const auto& tap : topology_.taps) {
            const float value = tap.seconds < 0.0f ? out_[tap.line]
                                                   : read(lines_[tap.line], std::max(1.0f, tap.seconds * rate_ * now_[size]));
            wetLeft += tap.gains[0] * value;
            wetRight += tap.gains[1] * value;
        }
        const float reflection = 2.0f / static_cast<float>(count_) * sum;
        for (size_t k = 0; k < count_; ++k) {
            float fed = out_[k] - reflection;
            if (!matrix.empty()) {
                fed = 0.0f;
                for (size_t j = 0; j < count_; ++j)
                    fed += matrix[k * count_ + j] * out_[j];
            }
            const auto& gains = topology_.lines[k].input;
            lines_[k][position_] = fed + gains[0] * diffused[0] + gains[1] * diffused[1];
        }
        const float pitched = now_[shimmer] * 0.5f * (wetLeft + wetRight) + now_[shimmerInput] * gate * 0.5f * (inLeft + inRight);
        // Clipped so a long shimmer can only saturate, never run away.
        shimmerFeed_ = now_[shimmer] + now_[shimmerInput] > 0.0f ? std::clamp(shift(pitched), -1.0f, 1.0f) : 0.0f;
        position_ = (position_ + 1) & lineMask_;
        if (right != nullptr) {
            left[i] = wetLeft;
            right[i] = wetRight;
        } else {
            left[i] = 0.5f * (wetLeft + wetRight);
        }
    }
    tone_.process(wet, target_.lowCutHz, target_.highCutHz, rate_);
}

} // namespace livewdf

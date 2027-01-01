#include "OutputEffects.h"
#include "Leslie.h"
#include "SplitReverb.h"
#include "CabShape.h"
#include "FactoryImpulseData.h"

#include <juce_audio_formats/juce_audio_formats.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace livewdf {
namespace {
using Buffer = juce::AudioBuffer<float>;
using Block = juce::dsp::AudioBlock<float>;
using Convolution = juce::dsp::Convolution;

constexpr double cabinetRate = 44100.0;
constexpr double hallSeconds = 2.5;
constexpr double earlySeconds = 0.08;
constexpr auto reverbSizeParam = "reverb_size", reverbLevelParam = "reverb_mix";

float validRoomSize(float ratio) noexcept {
    return std::isfinite(ratio) ? std::clamp(ratio, 0.5f, 1.5f) : 1.0f;
}
constexpr auto cabinetWave = "cabinet_ir_wave";
constexpr auto cabinetName = "cabinet_ir_name";
constexpr auto cabinetFactory = "cabinet_ir_factory";
constexpr auto reverbWave = "reverb_ir_wave";
constexpr auto reverbName = "reverb_ir_name";
constexpr auto reverbFactory = "reverb_ir_factory";

constexpr FactoryImpulse factoryCabinets[] = {
    {"synthetic-cab", "Studio Cab (Synthetic)", nullptr, 3.21f},
    {"air-deluxe-p12q-sm57", "Deluxe P12Q", "air-deluxe-p12q-sm57.wav", 6.50f},
    {"air-princeton-p10r-sm57", "Princeton P10R", "air-princeton-p10r-sm57.wav", 6.08f},
    {"air-twin-oxford-sm57", "Twin Oxford", "air-twin-oxford-sm57.wav", 5.97f},
    {"air-bassman-c12na-sm57", "Bassman C12NA", "air-bassman-c12na-sm57.wav", 5.40f},
    {"air-champ-g8c-or57", "Champ G8C", "air-champ-g8c-or57.wav", 5.29f},
    {"air-marshall-greenback-sm57", "Marshall Greenback", "air-marshall-greenback-sm57.wav", 5.69f},
    {"air-hiwatt-fane-f25-sm57", "Fane F25", "air-hiwatt-fane-f25-sm57.wav", 6.10f},
    {"air-v30-212-sm57", "V30 2x12", "air-v30-212-sm57.wav", 5.77f},
    {"air-g12t75-212-sm57", "G12T-75 2x12", "air-g12t75-212-sm57.wav", 6.00f},
    {"air-evh-g12-sm57", "EVH G12", "air-evh-g12-sm57.wav", 6.19f},
    {"air-mesa-recto-v30-sm57", "Mesa Rectifier V30", "air-mesa-recto-v30-sm57.wav", 5.81f},
    {"air-engl-v30-sm57", "ENGL E412 V30", "air-engl-v30-sm57.wav", 6.16f},
    {"air-orange-ppc412-sm57", "Orange PPC412", "air-orange-ppc412-sm57.wav", 5.57f},
    {"air-vox-blue-sm57", "Vox Alnico Blue", "air-vox-blue-sm57.wav", 5.30f},
    {"air-roland-jc77-sm57", "Roland JC-77", "air-roland-jc77-sm57.wav", 6.93f},
    {"air-ampeg-810-md421", "Ampeg 8x10", "air-ampeg-810-md421.wav", 17.90f},
};

// Makeup puts each reverb at unity with the dry signal, measured like the cabs' makeup: loudness on amp + cab DI renders.
constexpr FactoryImpulse factoryReverbs[] = {
    {"studio-hall", "Studio Hall", nullptr, -7.91f},
    {"plate-studio", "Studio Plate", "plate-studio.flac", 0.19f},
    {"plate-dark", "Dark Plate", "plate-dark.flac", -2.33f},
    {"spring-combo", "Combo Spring", "spring-combo.flac", 8.97f},
    {"spring-tank", "Long Tank Spring", "spring-tank.flac", 3.60f},
    {"hall-small", "Small Hall", "hall-small.flac", -0.98f},
    {"hall-concert", "Concert Hall", "hall-concert.flac", -0.81f},
    {"room-genesis-live", "Genesis 6 Live Room", "room-genesis-live.flac", 1.10f},
    {"room-maida-vale", "Maida Vale Studio 5", "room-maida-vale.flac", 2.57f},
    {"hall-jack-lyons", "Jack Lyons Concert Hall", "hall-jack-lyons.flac", -0.71f},
    {"hall-usina-del-arte", "Usina del Arte Symphony Hall", "hall-usina-del-arte.flac", 4.64f},
    {"church-st-albans", "St Albans Lady Chapel", "church-st-albans.flac", 3.03f},
    {"church-york-minster", "York Minster", "church-york-minster.flac", 1.80f},
    {"outdoor-trollers-gill", "Troller's Gill Gorge", "outdoor-trollers-gill.flac", -0.13f},
    {"outdoor-koli-forest", "Koli Forest in Winter", "outdoor-koli-forest.flac", 5.78f},
};

// Audition suggestions include alternatives where the bank lacks a capture
// of the original combo speaker or the amp is a head or preamp.
constexpr std::pair<std::string_view, const char*> cabinetSuggestions[] = {
    {"Ampeg B-15N", "air-ampeg-810-md421"},
    {"Ceriatone Molecular 100", "air-marshall-greenback-sm57"},
    {"Ampeg VH140C", "air-v30-212-sm57"},
    {"Ampeg VT-40", "air-princeton-p10r-sm57"},
    {"Diezel VH4", "air-engl-v30-sm57"},
    {"ENGL E530", "air-engl-v30-sm57"},
    {"EVH 5150 III", "air-evh-g12-sm57"},
    {"Fender Bassman", "air-bassman-c12na-sm57"},
    {"Fender Deluxe Reverb", "air-deluxe-p12q-sm57"},
    {"Fender Dual Showman", "air-twin-oxford-sm57"},
    {"Fender MH-500 Metalhead", "air-v30-212-sm57"},
    {"Fender Princeton Reverb", "air-princeton-p10r-sm57"},
    {"Fender Super Reverb", "air-bassman-c12na-sm57"},
    {"Fender Tweed Champ", "air-champ-g8c-or57"},
    {"Fender Tweed Deluxe", "air-deluxe-p12q-sm57"},
    {"Fender Twin Reverb", "air-twin-oxford-sm57"},
    {"Hiwatt DR103", "air-hiwatt-fane-f25-sm57"},
    {"Laney GH100L", "air-marshall-greenback-sm57"},
    {"Marshall 1959", "air-marshall-greenback-sm57"},
    {"Marshall 2555", "air-v30-212-sm57"},
    {"Marshall JCM800", "air-marshall-greenback-sm57"},
    {"Marshall JTM45", "air-marshall-greenback-sm57"},
    {"Marshall Major", "air-marshall-greenback-sm57"},
    {"Marshall Valvestate", "air-g12t75-212-sm57"},
    {"Matchless DC30", "air-vox-blue-sm57"},
    {"Mesa Boogie Dual Rectifier", "air-mesa-recto-v30-sm57"},
    {"Mesa Boogie Mark IIC+", "air-mesa-recto-v30-sm57"},
    {"Mesa Boogie Triple Rectifier", "air-mesa-recto-v30-sm57"},
    {"Mike Morin Preamp", "air-v30-212-sm57"},
    {"Orange OR100", "air-orange-ppc412-sm57"},
    {"Orange OR120", "air-orange-ppc412-sm57"},
    {"Orange Rockerverb 50w", "air-orange-ppc412-sm57"},
    {"Orange Thunderverb 50w", "air-orange-ppc412-sm57"},
    {"Peavey 5150", "air-v30-212-sm57"},
    {"Peavey Decade", "air-champ-g8c-or57"},
    {"Roland JC-120", "air-roland-jc77-sm57"},
    {"Soldano SLO-100", "air-v30-212-sm57"},
    {"Sunn Model T", "air-marshall-greenback-sm57"},
    {"Vox AC15", "air-vox-blue-sm57"},
    {"Vox AC30", "air-vox-blue-sm57"},
};

std::span<const char> factoryResource(std::string_view filename) {
    for (int i = 0; i < FactoryImpulseData::namedResourceListSize; ++i) {
        if (filename != FactoryImpulseData::originalFilenames[i])
            continue;
        int size = 0;
        const auto* data = FactoryImpulseData::getNamedResource(FactoryImpulseData::namedResourceList[i], size);
        if (data != nullptr && size > 0)
            return {data, static_cast<size_t>(size)};
        break;
    }
    return {};
}

Buffer cabinetImpulse() {
    // The same symmetric synthetic cabinet IR used by the GP-50 pack.
    constexpr std::array<float, 24> half = {
         0.00000000f,  0.00000535f, -0.00001630f, -0.00028957f, -0.00110638f, -0.00252006f,
        -0.00409955f, -0.00496814f, -0.00421586f, -0.00154458f,  0.00219604f,  0.00496724f,
         0.00420514f, -0.00193926f, -0.01326570f, -0.02675501f, -0.03690152f, -0.03727234f,
        -0.02287111f,  0.00755562f,  0.05024275f,  0.09683055f,  0.13652890f,  0.15936278f,
    };
    Buffer buffer(1, static_cast<int>(2 * half.size()));
    std::copy(half.begin(), half.end(), buffer.getWritePointer(0));
    std::reverse_copy(half.begin(), half.end(), buffer.getWritePointer(0, static_cast<int>(half.size())));
    return buffer;
}

// The factory cabs' makeup keeps the loudness (BS.1770, gated) of amp DI renders through the cab equal to without it.
// A user cab gets the same from the spectrum of that programme: the factory amps alone at defaults on the five DI
// fixtures in Preview, K-weighted, as each third-octave band's share of the power, bands centred on 20 Hz * 2^(b/3).
constexpr std::array<double, 31> programmeShare = {3.611e-05, 0.0001582, 0.000378, 0.000436, 0.0006258, 0.00142, 0.01851, 0.1017, 0.01309, 0.03471, 0.04677, 0.04802, 0.1372, 0.102, 0.041, 0.1043, 0.05278, 0.05849, 0.02537, 0.04953, 0.05835, 0.03195, 0.03413, 0.01144, 0.01325, 0.004646, 0.002817, 0.001896, 0.001364, 0.001461, 0.002259};

float userCabinetMakeupDb(const Buffer& ir, double rate) {
    const int length = std::min(ir.getNumSamples(), 1 << 17);
    const int order = juce::roundToInt(std::ceil(std::log2(std::max(length, 1 << 14)))) + 1;
    juce::dsp::FFT fft(order);
    const int size = 1 << order;
    std::vector<float> data(2 * static_cast<size_t>(size));
    std::array<double, programmeShare.size()> power{}, bins{};
    for (int channel = 0; channel < ir.getNumChannels(); ++channel) {
        std::fill(data.begin(), data.end(), 0.0f);
        std::copy_n(ir.getReadPointer(channel), length, data.begin());
        fft.performFrequencyOnlyForwardTransform(data.data(), true);
        for (int k = 1; k <= size / 2; ++k) {
            const auto band = std::lround(3.0 * std::log2(k * rate / size / 20.0));
            if (band < 0 || band >= static_cast<long>(power.size()))
                continue;
            power[static_cast<size_t>(band)] += static_cast<double>(data[static_cast<size_t>(k)]) * data[static_cast<size_t>(k)];
            bins[static_cast<size_t>(band)] += 1.0;
        }
    }
    double gain = 0.0;
    for (size_t band = 0; band < power.size(); ++band)
        if (bins[band] > 0.0)
            gain += programmeShare[band] * power[band] / bins[band];
    return gain > 0.0 ? static_cast<float>(-10.0 * std::log10(gain)) : 0.0f;
}

Buffer hallImpulse(double rate) {
    juce::Reverb hall;
    juce::Reverb::Parameters params;
    params.roomSize = 0.8f;
    params.damping = 0.45f;
    params.dryLevel = 0.0f;
    params.wetLevel = 0.8f;
    hall.setParameters(params);
    hall.setSampleRate(rate);
    hall.reset();

    Buffer buffer(2, juce::roundToInt(rate * hallSeconds));
    buffer.clear();
    buffer.setSample(0, 0, 1.0f);
    buffer.setSample(1, 0, 1.0f);
    hall.processStereo(buffer.getWritePointer(0), buffer.getWritePointer(1), buffer.getNumSamples());
    const int fade = juce::roundToInt(rate * 0.05);
    buffer.applyGainRamp(buffer.getNumSamples() - fade, fade, 1.0f, 0.0f);
    return buffer;
}
}

namespace {
int delaySamples(double rate, float milliseconds) noexcept {
    return std::isfinite(milliseconds) ? juce::roundToInt(rate * milliseconds * 0.001) : 0;
}

void walkRing(wdf::StateWalk& walk, Buffer& ring) {
    for (int ch = 0; ch < ring.getNumChannels(); ++ch)
        walk.move(ring.getWritePointer(ch), sizeof(float) * static_cast<size_t>(ring.getNumSamples()));
}

class Delay {
public:
    Delay(const juce::dsp::ProcessSpec& spec, float maxMs)
        : ring_(static_cast<int>(spec.numChannels), std::max(1, delaySamples(spec.sampleRate, maxMs) + 1)),
          rampLength_(std::max(1, delaySamples(spec.sampleRate, 15.0f))), tape_(spec.numChannels),
          rate_(static_cast<float>(spec.sampleRate)),
          bumpLowpass_(1.0f - std::exp(-juce::MathConstants<float>::twoPi * 100.0f / static_cast<float>(spec.sampleRate))) {}

    void reset() noexcept {
        position_ = filled_ = 0;
        std::fill(tape_.begin(), tape_.end(), std::array<float, 2>{});
    }

    // With `tape`, every pass over the head loses highs, gains a little low end and saturates, so repeats get darker.
    // Tone cuts highs on every pass from about 1.5 kHz up: noon is the tape head's own 3.5 kHz, and the digital echo is
    // clean at 1. Ping-pong feeds the input to the left and crosses the feedback, so the repeats alternate sides.
    void process(Block block, int delay, float feedback, const float* wobble = nullptr, bool tape = false, float tone = 1.0f,
                 bool pingPong = false) noexcept {
        const float cutoff = tape ? 3500.0f * std::pow(3500.0f / 1500.0f, 2.0f * tone - 1.0f) : 1500.0f * std::pow(16.0f, tone);
        const float lowpass = tape || tone < 1.0f ? 1.0f - std::exp(-juce::MathConstants<float>::twoPi * cutoff / rate_) : 1.0f;
        const int capacity = ring_.getNumSamples();
        delay = std::clamp(delay, 0, capacity - 1);
        if (filled_ == 0) {
            target_ = previous_ = delay;
            remaining_ = 0;
        } else if (delay != target_ && remaining_ == 0) {
            previous_ = target_;
            target_ = delay;
            remaining_ = rampLength_;
        }
        const auto read = [&](const float* ring, int offset, float input) {
            if (offset == 0) return input;
            if (filled_ < offset) return 0.0f;
            const int index = position_ - offset;
            return ring[index < 0 ? index + capacity : index];
        };
        for (size_t i = 0; i < block.getNumSamples(); ++i) {
            const bool moving = remaining_ != 0;
            const float fraction = 1.0f - static_cast<float>(remaining_) / static_cast<float>(rampLength_);
            const int late = wobble ? static_cast<int>(wobble[i]) : 0;
            const float lateFraction = wobble ? wobble[i] - static_cast<float>(late) : 0.0f;
            std::array<float, 2> inputs{}, repeats{};
            for (size_t ch = 0; ch < block.getNumChannels(); ++ch) {
                auto* audio = block.getChannelPointer(ch);
                auto* ring = ring_.getWritePointer(static_cast<int>(ch));
                const float input = audio[i];
                const auto tap = [&](int offset) {
                    const float early = read(ring, offset + late, input);
                    return wobble ? early + lateFraction * (read(ring, offset + late + 1, input) - early) : early;
                };
                const float newSample = tap(target_);
                float delayed = moving ? std::lerp(tap(previous_), newSample, fraction) : newSample;
                if (tape) delayed = head(tape_[ch], delayed, lowpass);
                else if (lowpass < 1.0f) delayed = tape_[ch][0] += lowpass * (delayed - tape_[ch][0]);
                ring[position_] = input + feedback * delayed;
                audio[i] = delayed;
                if (ch < 2) inputs[ch] = input, repeats[ch] = delayed;
            }
            if (pingPong) {
                ring_.setSample(0, position_, 0.5f * (inputs[0] + inputs[1]) + feedback * repeats[1]);
                ring_.setSample(1, position_, feedback * repeats[0]);
            }
            if (++position_ == capacity) position_ = 0;
            if (filled_ < capacity) ++filled_;
            if (moving) --remaining_;
        }
    }

    void walkState(wdf::StateWalk& walk) {
        walk(position_), walk(filled_), walk(previous_), walk(target_), walk(remaining_), walk(tape_);
        walkRing(walk, ring_);
    }

private:
    float head(std::array<float, 2>& state, float x, float lowpass) const noexcept {
        state[0] += lowpass * (x - state[0]);
        state[1] += bumpLowpass_ * (state[0] - state[1]);
        // A +2 dB bump below about 100 Hz, scaled to unity there so a repeat never comes back louder.
        return softClip((state[0] + 0.259f * state[1]) / 1.259f);
    }

    Buffer ring_;
    int rampLength_, position_ = 0, filled_ = 0;
    int previous_ = 0, target_ = 0, remaining_ = 0;
    std::vector<std::array<float, 2>> tape_;
    float rate_, bumpLowpass_;
};

// A short delay swept by a triangle and darkened like a bucket-brigade line, mixed with the dry signal.
class Chorus {
public:
    static constexpr float baseMs = 7.0f, sweepMs = 5.0f, echoSweepMs = 1.5f;

    explicit Chorus(const juce::dsp::ProcessSpec& spec)
        : ring_(static_cast<int>(spec.numChannels), juce::nextPowerOfTwo(delaySamples(spec.sampleRate, baseMs + sweepMs) + 2)),
          lowpassState_(spec.numChannels), rate_(static_cast<float>(spec.sampleRate)),
          lowpass_(1.0f - std::exp(-juce::MathConstants<float>::twoPi * 4000.0f / rate_)) {
        ring_.clear();
    }

    void reset() noexcept {
        if (!used_) return;
        ring_.clear();
        std::fill(lowpassState_.begin(), lowpassState_.end(), 0.0f);
        used_ = false;
    }

    // Leaves the echo's extra delay in samples for each frame in echoWobble.
    void process(Block block, float rateHz, float depth, float* echoWobble, bool mono = false) noexcept {
        used_ = true;
        const int mask = ring_.getNumSamples() - 1;
        const float base = baseMs * 0.001f * rate_, sweep = depth * sweepMs * 0.001f * rate_;
        const float echoSweep = depth * echoSweepMs * 0.001f * rate_, step = rateHz / rate_;
        for (size_t i = 0; i < block.getNumSamples(); ++i) {
            if ((phase_ += step) >= 1.0f) phase_ -= 1.0f;
            echoWobble[i] = echoSweep * std::abs(2.0f * phase_ - 1.0f);
            for (size_t ch = 0; ch < block.getNumChannels(); ++ch) {
                auto* audio = block.getChannelPointer(ch);
                auto* ring = ring_.getWritePointer(static_cast<int>(ch));
                float phase = phase_ + (mono ? 0.0f : 0.25f * static_cast<float>(ch & 3));
                if (phase >= 1.0f) phase -= 1.0f;
                const float read = static_cast<float>(position_ + mask + 1) - base - sweep * std::abs(2.0f * phase - 1.0f);
                const int index = static_cast<int>(read);
                ring[position_] = audio[i];
                const float earlier = ring[index & mask];
                const float wet = earlier + (read - static_cast<float>(index)) * (ring[(index + 1) & mask] - earlier);
                auto& state = lowpassState_[ch];
                state += lowpass_ * (wet - state);
                audio[i] = juce::MathConstants<float>::sqrt2 * 0.5f * (audio[i] + state);
            }
            position_ = (position_ + 1) & mask;
        }
    }

    void walkState(wdf::StateWalk& walk) {
        walk(phase_), walk(position_), walk(used_), walk(lowpassState_);
        walkRing(walk, ring_);
    }

private:
    Buffer ring_;
    std::vector<float> lowpassState_;
    float rate_, lowpass_, phase_ = 0.0f;
    int position_ = 0;
    bool used_ = false;
};

int retainedEarlySamples(const Buffer& room, double rate) {
    const int frames = room.getNumSamples();
    const float audible = std::max(1.e-9f, room.getMagnitude(0, frames) * 0.001f);
    int onset = frames;
    for (int ch = 0; ch < room.getNumChannels(); ++ch) {
        const auto* samples = room.getReadPointer(ch);
        const auto* first = std::find_if(samples, samples + onset,
            [audible](float sample) { return std::abs(sample) > audible; });
        onset = static_cast<int>(first - samples);
    }
    return onset + std::min(frames - onset, juce::roundToInt(earlySeconds * rate));
}

Buffer retimeTail(Buffer room, double rate, float size) {
    const int originalFrames = room.getNumSamples();
    if (size == 1.0f) return room;
    const int earlyFrames = retainedEarlySamples(room, rate);
    if (earlyFrames == originalFrames) return room;
    const int tailFrames = originalFrames - earlyFrames;
    const double framesScaled = earlyFrames + std::round(static_cast<double>(size) * tailFrames);
    if (framesScaled > std::numeric_limits<int>::max())
        throw std::length_error("Resized IR is too large");
    const int frames = static_cast<int>(framesScaled);
    Buffer result(room.getNumChannels(), frames);
    for (int ch = 0; ch < room.getNumChannels(); ++ch) {
        result.copyFrom(ch, 0, room, ch, 0, earlyFrames);
        const auto* source = room.getReadPointer(ch);
        auto* out = result.getWritePointer(ch);
        // Blend the time map into the unchanged onset over the first 10ms of
        // the tail. Reshape that tail only, with unity level near the splice.
        const int transition = std::max(1, juce::roundToInt(rate * 0.01));
        for (int i = earlyFrames; i < frames; ++i) {
            const double progress = std::min(1.0, static_cast<double>(i - earlyFrames) / transition);
            const double position = std::min(static_cast<double>(originalFrames - 1),
                earlyFrames + (i - earlyFrames) * std::lerp(1.0, 1.0 / size, progress));
            const int index = static_cast<int>(position);
            out[i] = std::lerp(source[index], source[std::min(index + 1, originalFrames - 1)],
                               static_cast<float>(position - index));
        }
    }
    return result;
}
} // namespace

struct OutputEffects::PreparedRoom {
    PreparedRoom(const juce::dsp::ProcessSpec& spec, const Impulse& room, float size, std::uint64_t revision, bool thread)
        : impulseRevision(revision) {
        auto response = room.samples.getNumSamples() > 0
            ? OutputEffects::atRate(room, spec.sampleRate) : hallImpulse(spec.sampleRate);
        response.applyGain(juce::Decibels::decibelsToGain(room.name.isEmpty() ? factoryReverbs[0].makeupDb : room.makeupDb));
        response = retimeTail(std::move(response), spec.sampleRate, size);
        frames = response.getNumSamples();
        history = static_cast<size_t>(frames) + spec.maximumBlockSize;
        reverb = std::make_unique<SplitReverb>(std::move(response), spec, thread);
    }
    const std::uint64_t impulseRevision;
    std::unique_ptr<SplitReverb> reverb;
    int frames = 0;
    size_t history = 0, drain = 0;
};

// While both lanes carry one signal, only the left is convolved. The right then plays its difference to the left, silent so
// far, so a signal that turns stereo has no gap in its history. A cab that starts on a stereo signal plays both as they are.
struct OutputEffects::Cabinet {
    void reset() noexcept {
        restart();
        inputs.clear();
    }

    void restart() noexcept {
        convolution.reset();
        started = false;
        rightDrain = 0;
    }

    // JUCE's convolution has no state to copy, so its last inputs play through it again.
    void walkState(wdf::StateWalk& walk, Buffer& scratch) {
        walk(inputAt), walk(drain);
        walkRing(walk, inputs);
        if (walk.mode != wdf::StateWalk::restore)
            return;
        restart();
        for (int left = drain > 0 ? inputs.getNumSamples() : 0, n; left > 0; left -= n) {
            n = std::min({left, inputs.getNumSamples() - inputAt, scratch.getNumSamples()});
            for (int ch = 0; ch < inputs.getNumChannels(); ++ch)
                scratch.copyFrom(ch, 0, inputs, ch, inputAt, n);
            process(Block(scratch).getSubsetChannelBlock(0, static_cast<size_t>(inputs.getNumChannels())).getSubBlock(0, static_cast<size_t>(n)));
        }
    }

    void keep(Block block) noexcept {
        const int length = inputs.getNumSamples(), frames = static_cast<int>(block.getNumSamples());
        for (int at = 0, n; length > 0 && at < frames; at += n) {
            n = std::min(frames - at, length - inputAt);
            for (int ch = 0; ch < static_cast<int>(block.getNumChannels()); ++ch)
                inputs.copyFrom(ch, inputAt, block.getChannelPointer(static_cast<size_t>(ch)) + at, n);
            inputAt = (inputAt + n) % length;
        }
    }

    void process(Block block) noexcept {
        keep(block);
        const auto play = [this](Block lanes) { convolution.process(juce::dsp::ProcessContextReplacing<float>(lanes)); };
        if (!oneResponse || block.getNumChannels() != 2)
            return play(block);
        auto left = block.getSingleChannelBlock(0), right = block.getSingleChannelBlock(1);
        const auto* samples = left.getChannelPointer(0);
        const bool equal = std::equal(samples, samples + block.getNumSamples(), right.getChannelPointer(0));
        if (!std::exchange(started, true))
            leftOnly = equal;
        if (!leftOnly)
            return play(block);
        if (equal && rightDrain == 0) {
            play(left);
            right.copyFrom(left);
            return;
        }
        rightDrain = equal ? rightDrain - std::min(rightDrain, block.getNumSamples()) : history;
        right.subtract(left);
        play(block);
        right.add(left);
    }

    Convolution convolution;
    bool oneResponse = false, leftOnly = false, started = false;
    size_t history = 0, rightDrain = 0;
    static constexpr size_t longestKept = 8192;
    Buffer inputs; // the last `history` of them, none for a longer cab
    int inputAt = 0;
    size_t drain = 0; // samples until it rings out unfed
};

struct OutputEffects::Prepared {
    Prepared(const juce::dsp::ProcessSpec& spec, const Impulse& cab, CabinetShape shape, const Impulse& room,
             float size, std::uint64_t revision, bool thread, bool withRoom)
        : sampleRate(spec.sampleRate), impulseRevision(revision), echo(spec, maxEchoDelayMs + Chorus::echoSweepMs + 1.0f), chorus(spec), preDelay(spec, maxPreDelayMs),
          scratch(3 * static_cast<int>(spec.numChannels), static_cast<int>(std::min(spec.maximumBlockSize, 256u))),
          fadeScratch(static_cast<int>(spec.numChannels), scratch.getNumSamples()),
          reverb(withRoom ? std::make_unique<PreparedRoom>(spec, room, size, revision, thread) : nullptr) {
        const auto stereo = Convolution::Stereo::yes;
        cabinetResponseRate = cab.samples.getNumSamples() > 0 ? spec.sampleRate : cabinetRate;
        auto response = cabinetResponse(cab, shape, spec.sampleRate);
        const auto* left = response.getReadPointer(0);
        cabinet.oneResponse = std::equal(left, left + response.getNumSamples(), response.getReadPointer(response.getNumChannels() - 1));
        cabinet.convolution.loadImpulseResponse(std::move(response), cabinetResponseRate,
                                                stereo, Convolution::Trim::no, Convolution::Normalise::no);
        cabinet.convolution.prepare({spec.sampleRate, static_cast<juce::uint32>(scratch.getNumSamples()), spec.numChannels});
        cabinet.history = static_cast<size_t>(cabinet.convolution.getCurrentIRSize()) + spec.maximumBlockSize;
        if (cabinet.history <= Cabinet::longestKept)
            cabinet.inputs.setSize(static_cast<int>(spec.numChannels), static_cast<int>(cabinet.history)), cabinet.inputs.clear();
    }

    int roomFrames() const noexcept { return reverb ? reverb->frames : 0; }

    void beginRoomSwap(PreparedRoom* room, bool offline) noexcept {
        fading = std::move(reverb);
        reverb.reset(room);
        fadeRemaining = offline ? 0 : std::max(1, delaySamples(sampleRate, 30.0f));
    }

    void process(Block audio, const Settings& settings, bool offline, int parts) noexcept {
        if (parts == allParts && !settings.cabinet && settings.echoLevel == 0.0f && settings.reverbLevel == 0.0f
            && cabinet.drain == 0 && (!reverb || reverb->drain == 0)) {
            echo.reset();
            preDelay.reset();
            fadeRemaining = 0;
            return;
        }
        const int echoDelay = std::max(1, delaySamples(sampleRate, std::clamp(settings.echoDelayMs, 0.0f, maxEchoDelayMs)));
        const int reverbDelay = delaySamples(sampleRate, std::clamp(settings.preDelayMs, 0.0f, maxPreDelayMs));
        // Each part has its own scratch lanes, so parts on different threads never share one.
        const size_t lanes = static_cast<size_t>(scratch.getNumChannels()) / 3, chunk = static_cast<size_t>(scratch.getNumSamples());
        for (size_t start = 0; start < audio.getNumSamples(); start += chunk) {
            const size_t frames = std::min(chunk, audio.getNumSamples() - start);
            auto block = audio.getSubBlock(start, frames);
            const auto lane = [&](size_t part) {
                return Block(scratch).getSubsetChannelBlock(part * lanes, audio.getNumChannels()).getSubBlock(0, frames);
            };
            const bool cab = parts & cabinetPart, echoing = parts & echoPart, room = parts & reverbPart;
            if (cab && settings.cabinet) {
                cabinet.process(block);
                cabinet.drain = cabinet.history;
            } else if (cab && cabinet.drain > 0) {
                auto wet = lane(0);
                wet.clear();
                cabinet.process(wet);
                cabinet.drain -= std::min(cabinet.drain, frames);
            }
            if (echoing && settings.echoLevel > 0.0f) {
                auto wet = lane(1);
                if (settings.chorus)
                    chorus.process(block, settings.chorusRate, settings.chorusDepth, echoWobble.data(), settings.monoChorus);
                else
                    chorus.reset();
                if (settings.tapeEcho)
                    tapeWobble(frames, echoDelay);
                else
                    tapeDelay = 0.0;
                wet.copyFrom(block);
                // Tape carries its whole gliding delay in the wobble, so a Time change bends the repeats instead of crossfading.
                echo.process(wet, settings.tapeEcho ? 1 : echoDelay, settings.echoFeedback,
                             settings.chorus || settings.tapeEcho ? echoWobble.data() : nullptr,
                             settings.tapeEcho, settings.echoTone, settings.pingPong && wet.getNumChannels() == 2);
                block.add(wet.multiplyBy(settings.echoLevel));
            } else if (echoing) {
                echo.reset();
                chorus.reset();
                tapeDelay = 0.0;
            }

            auto wet = lane(2);
            if (room && settings.reverbLevel > 0.0f && reverb) {
                wet.copyFrom(block);
                preDelay.process(wet, reverbDelay, 0.0f);
                if (fadeRemaining > 0) {
                    auto oldWet = Block(fadeScratch).getSubsetChannelBlock(0, wet.getNumChannels()).getSubBlock(0, frames);
                    oldWet.copyFrom(wet);
                    if (fading)
                        fading->reverb->process(oldWet, offline);
                    else
                        oldWet.clear();
                    reverb->reverb->process(wet, offline);
                    const int fadeLength = std::max(1, delaySamples(sampleRate, 30.0f));
                    for (size_t ch = 0; ch < wet.getNumChannels(); ++ch) {
                        const auto* oldSamples = oldWet.getChannelPointer(ch);
                        auto* newSamples = wet.getChannelPointer(ch);
                        for (size_t i = 0; i < frames; ++i) {
                            const float weight = static_cast<float>(std::max(0, fadeRemaining - static_cast<int>(i)))
                                               / static_cast<float>(fadeLength);
                            newSamples[i] = std::lerp(newSamples[i], oldSamples[i], weight);
                        }
                    }
                    fadeRemaining = std::max(0, fadeRemaining - static_cast<int>(frames));
                } else {
                    reverb->reverb->process(wet, offline);
                }
                block.add(wet.multiplyBy(settings.reverbLevel));
                reverb->drain = reverb->history;
            } else if (room) {
                preDelay.reset();
                fadeRemaining = 0;
                if (reverb && reverb->drain > 0) {
                    wet.clear();
                    reverb->reverb->process(wet, offline);
                    reverb->drain -= std::min(reverb->drain, frames);
                }
            }
        }
    }

    // Wow and flutter: slow and fast sines on the echo's delay, in samples, replacing the chorus's sweep. The tape
    // speed follows Time with about 200 ms of motor inertia, so repeats already on the tape bend in pitch and settle.
    void tapeWobble(size_t frames, int delay) noexcept {
        const float rate = static_cast<float>(sampleRate), wow = 0.0005f * rate, flutter = 0.00005f * rate;
        const double glide = 1.0 - std::exp(-1.0 / (0.2 * sampleRate));
        if (tapeDelay == 0.0) tapeDelay = delay;
        for (size_t i = 0; i < frames; ++i) {
            tapeDelay += glide * (delay - tapeDelay);
            if ((wowPhase += 0.5f / rate) >= 1.0f) wowPhase -= 1.0f;
            if ((flutterPhase += 6.0f / rate) >= 1.0f) flutterPhase -= 1.0f;
            echoWobble[i] = static_cast<float>(tapeDelay - 1.0)
                          + wow * (1.0f + std::sin(juce::MathConstants<float>::twoPi * wowPhase))
                          + flutter * (1.0f + std::sin(juce::MathConstants<float>::twoPi * flutterPhase));
        }
    }

    double sampleRate, cabinetResponseRate;
    const std::uint64_t impulseRevision;
    Cabinet cabinet;
    Delay echo;
    Chorus chorus;
    Delay preDelay;
    std::array<float, 256> echoWobble{};
    float wowPhase = 0.0f, flutterPhase = 0.0f;
    double tapeDelay = 0.0;
    Buffer scratch, fadeScratch;
    std::unique_ptr<PreparedRoom> reverb, fading;
    int fadeRemaining = 0;
};

OutputEffects::OutputEffects() = default;
OutputEffects::~OutputEffects() { releasePrepared(); }

void OutputEffects::prepare(const juce::dsp::ProcessSpec& spec, float reverbSize) {
    std::lock_guard lock(setupMutex_);
    releasePrepared();
    prepared_ = spec;
    spec_ = used_ ? spec : juce::dsp::ProcessSpec{};
    reverbSize_ = requestedReverbSize_ = validRoomSize(reverbSize);
    reverbSizeFailed_ = false;
    if (used_)
        active_ = std::make_unique<Prepared>(spec_, cabinet_, cabinetShape_, reverb_, reverbSize_, impulseRevision_, reverbThread, roomUsed_);
    updateTailLengths(active_ ? active_->roomFrames() : 0);
}

void OutputEffects::use(bool reverb) {
    std::lock_guard lock(setupMutex_);
    const bool firstRoom = reverb && !std::exchange(roomUsed_, true);
    if (std::exchange(used_, true) || prepared_.sampleRate <= 0.0) {
        if (firstRoom)
            publishRoom(reverbSize_);
        return;
    }
    spec_ = prepared_;
    auto next = std::make_unique<Prepared>(spec_, cabinet_, cabinetShape_, reverb_, reverbSize_, impulseRevision_, reverbThread, roomUsed_);
    updateTailLengths(next->roomFrames());
    publish(std::move(next));
}

void OutputEffects::release() {
    std::lock_guard lock(setupMutex_);
    spec_ = prepared_ = {};
    releasePrepared();
}

void OutputEffects::releasePrepared() {
    delete pending_.exchange(nullptr);
    delete pendingRoom_.exchange(nullptr);
    delete pendingCabinet_.exchange(nullptr);
    reclaim();
    active_.reset();
}

void OutputEffects::reclaim() {
    delete retired_.exchange(nullptr, std::memory_order_acq_rel);
    delete retiredRoom_.exchange(nullptr, std::memory_order_acq_rel);
    delete retiredCabinet_.exchange(nullptr, std::memory_order_acq_rel);
}

void OutputEffects::publish(std::unique_ptr<Prepared> next) {
    delete pendingRoom_.exchange(nullptr, std::memory_order_acq_rel);
    // A queued shape belongs to the impulse this one replaces.
    delete pendingCabinet_.exchange(nullptr, std::memory_order_acq_rel);
    if (next) {
        impulseRevision_ = next->impulseRevision;
        reclaim();
        delete pending_.exchange(next.release(), std::memory_order_acq_rel);
    }
}

OutputEffects::Impulse OutputEffects::decode(juce::MemoryBlock wave, const juce::String& name, bool flac) {
    if (wave.isEmpty())
        return {};
    juce::WavAudioFormat wavFormat;
    juce::FlacAudioFormat flacFormat;
    juce::AudioFormat& format = flac ? static_cast<juce::AudioFormat&>(flacFormat) : wavFormat;
    const std::unique_ptr<juce::AudioFormatReader> reader(
        format.createReaderFor(new juce::MemoryInputStream(wave, false), true));
    if (!reader || reader->numChannels < 1 || reader->numChannels > 2 || reader->lengthInSamples <= 0
        || reader->lengthInSamples > std::numeric_limits<int>::max()
        || !std::isfinite(reader->sampleRate) || reader->sampleRate <= 0.0)
        return {};
    const size_t bytesPerFrame = ((reader->bitsPerSample + 7u) / 8u) * reader->numChannels;
    if (!flac && (bytesPerFrame == 0 || static_cast<size_t>(reader->lengthInSamples) > wave.getSize() / bytesPerFrame))
        return {};
    Buffer samples(static_cast<int>(reader->numChannels), static_cast<int>(reader->lengthInSamples));
    if (!reader->read(samples.getArrayOfWritePointers(), samples.getNumChannels(), 0, samples.getNumSamples()))
        return {};
    for (int channel = 0; channel < samples.getNumChannels(); ++channel) {
        const auto* start = samples.getReadPointer(channel);
        if (!std::all_of(start, start + samples.getNumSamples(), [](float v) { return std::isfinite(v); }))
            return {};
    }
    return { std::move(wave), name, std::move(samples), reader->sampleRate };
}

std::span<const FactoryImpulse> OutputEffects::factoryImpulses(bool room) noexcept {
    return room ? std::span<const FactoryImpulse>(factoryReverbs) : std::span<const FactoryImpulse>(factoryCabinets);
}

juce::String OutputEffects::suggestedCabinet(std::string_view circuit) {
    for (const auto& [prefix, cabinet] : cabinetSuggestions)
        if (circuit.starts_with(prefix)) return cabinet;
    return {};
}

juce::String OutputEffects::factoryCredits() {
    juce::String credits;
    for (const auto* name : {"REVERB-IR-SOURCES.md"}) {
        const auto data = factoryResource(name);
        if (!data.empty())
            credits << juce::String::fromUTF8(data.data(), static_cast<int>(data.size())) << "\n\n";
    }
    return credits;
}

OutputEffects::Impulse OutputEffects::factoryImpulse(bool room, juce::StringRef id) {
    const auto entries = factoryImpulses(room);
    const auto entry = std::find_if(entries.begin(), entries.end(),
        [id](const auto& item) { return id == juce::StringRef(item.id); });
    if (entry == entries.end())
        return {};

    Impulse result;
    if (entry->file != nullptr) {
        const std::string_view file(entry->file);
        const auto data = factoryResource(file);
        if (!data.empty())
            result = decode(juce::MemoryBlock(data.data(), data.size()), entry->name, file.ends_with(".flac"));
        if (result.samples.getNumSamples() == 0)
            return {};
        result.wave.reset();
    }
    result.name = entry->name;
    result.factoryId = entry->id;
    result.makeupDb = entry->makeupDb;
    return result;
}

bool OutputEffects::selectFactoryImpulse(bool room, juce::StringRef id) {
    auto impulse = factoryImpulse(room, id);
    if (impulse.factoryId.isEmpty())
        return false;
    setImpulse(room, std::move(impulse));
    return true;
}

Buffer OutputEffects::atRate(const Impulse& impulse, double rate) {
    if (impulse.sampleRate == rate)
        return impulse.samples;
    const double ratio = impulse.sampleRate / rate;
    const double frames = std::max(1.0, std::round(impulse.samples.getNumSamples() / ratio));
    if (frames > std::numeric_limits<int>::max())
        throw std::length_error("Resampled IR is too large");
    auto original = impulse.samples;
    juce::MemoryAudioSource source(original, false);
    juce::ResamplingAudioSource resampler(&source, false, original.getNumChannels());
    resampler.setResamplingRatio(ratio);
    Buffer result(original.getNumChannels(), static_cast<int>(frames));
    resampler.prepareToPlay(result.getNumSamples(), rate);
    resampler.getNextAudioBlock({ &result, 0, result.getNumSamples() });
    // The sample sum is the FIR's DC gain. Preserve it across sample rates.
    result.applyGain(static_cast<float>(ratio));
    return result;
}

Buffer OutputEffects::cabinetResponse(const Impulse& cab, CabinetShape shape, double rate) {
    const bool hasCabinet = cab.samples.getNumSamples() > 0;
    auto response = hasCabinet ? atRate(cab, rate) : cabinetImpulse();
    if (shape != CabinetShape{})
        response = shapeCabinet(response, hasCabinet ? rate : cabinetRate, shape.tightness, shape.transparency);
    const auto makeupDb = cab.name.isEmpty() ? factoryCabinets[0].makeupDb : cab.makeupDb;
    response.applyGain(juce::Decibels::decibelsToGain(makeupDb));
    return response;
}

void OutputEffects::applyCabinetShape(float tightness, float transparency) {
    const CabinetShape shape{std::clamp(tightness, 0.0f, 1.0f), std::clamp(transparency, 0.0f, 1.0f)};
    std::lock_guard lock(setupMutex_);
    if (shape == cabinetShape_)
        return;
    cabinetShape_ = shape;
    if (spec_.sampleRate > 0.0)
        delete pendingCabinet_.exchange(new Buffer(cabinetResponse(cabinet_, shape, spec_.sampleRate)),
                                        std::memory_order_acq_rel);
}

void OutputEffects::setImpulse(bool room, Impulse impulse) {
    std::lock_guard lock(setupMutex_);
    std::unique_ptr<Prepared> next;
    if (spec_.sampleRate > 0.0)
        next = std::make_unique<Prepared>(spec_, room ? cabinet_ : impulse, cabinetShape_, room ? impulse : reverb_, reverbSize_, impulseRevision_ + 1, reverbThread, roomUsed_);
    (room ? reverb_ : cabinet_) = std::move(impulse);
    if (room) reverbSizeFailed_ = false;
    updateTailLengths(next ? next->roomFrames() : 0);
    publish(std::move(next));
}

bool OutputEffects::loadImpulse(bool room, const juce::File& path) {
    try {
        juce::MemoryBlock wave;
        if (!path.loadFileAsData(wave))
            return false;
        auto impulse = decode(std::move(wave), path.getFileName());
        if (impulse.wave.isEmpty())
            return false;
        if (!room)
            impulse.makeupDb = userCabinetMakeupDb(impulse.samples, impulse.sampleRate);
        setImpulse(room, std::move(impulse));
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

void OutputEffects::resetImpulse(bool room) { setImpulse(room, {}); }

juce::String OutputEffects::impulseName(bool room) const {
    std::lock_guard lock(setupMutex_);
    const auto& impulse = room ? reverb_ : cabinet_;
    return impulse.name.isEmpty() ? juce::String(factoryImpulses(room).front().name) : impulse.name;
}

juce::String OutputEffects::impulseId(bool room) const {
    std::lock_guard lock(setupMutex_);
    const auto& impulse = room ? reverb_ : cabinet_;
    return impulse.name.isEmpty() ? juce::String(factoryImpulses(room).front().id) : impulse.factoryId;
}

void OutputEffects::save(juce::ValueTree& state) const {
    std::lock_guard lock(setupMutex_);
    if (!cabinet_.wave.isEmpty()) {
        state.setProperty(cabinetWave, cabinet_.wave, nullptr);
        state.setProperty(cabinetName, cabinet_.name, nullptr);
    } else if (cabinet_.factoryId.isNotEmpty()) {
        state.setProperty(cabinetFactory, cabinet_.factoryId, nullptr);
    }
    if (!reverb_.wave.isEmpty()) {
        state.setProperty(reverbWave, reverb_.wave, nullptr);
        state.setProperty(reverbName, reverb_.name, nullptr);
    } else if (reverb_.factoryId.isNotEmpty()) {
        state.setProperty(reverbFactory, reverb_.factoryId, nullptr);
    }
}

void OutputEffects::restore(juce::ValueTree& state) {
    const auto read = [&state](bool room, const char* waveKey, const char* nameKey, const char* factoryKey) {
        const auto data = state[waveKey];
        const auto name = state[nameKey].toString();
        const auto factory = state[factoryKey].toString();
        auto impulse = data.getBinaryData() ? decode(*data.getBinaryData(), name) : factoryImpulse(room, factory);
        if (!room && data.getBinaryData())
            impulse.makeupDb = userCabinetMakeupDb(impulse.samples, impulse.sampleRate);
        state.removeProperty(waveKey, nullptr);
        state.removeProperty(nameKey, nullptr);
        state.removeProperty(factoryKey, nullptr);
        return impulse;
    };
    auto cabinet = read(false, cabinetWave, cabinetName, cabinetFactory);
    auto reverb = read(true, reverbWave, reverbName, reverbFactory);
    const auto param = state.getChildWithProperty("id", reverbSizeParam);
    const float size = param.isValid() ? validRoomSize(static_cast<float>(param["value"]) * 0.01f) : 1.0f;
    const auto level = state.getChildWithProperty("id", reverbLevelParam);
    std::lock_guard lock(setupMutex_);
    roomUsed_ |= static_cast<float>(level["value"]) > 0.0f;
    std::unique_ptr<Prepared> next;
    if (spec_.sampleRate > 0.0)
        next = std::make_unique<Prepared>(spec_, cabinet, cabinetShape_, reverb, size, impulseRevision_ + 1, reverbThread, roomUsed_);
    cabinet_ = std::move(cabinet);
    reverb_ = std::move(reverb);
    reverbSize_ = requestedReverbSize_ = size;
    reverbSizeFailed_ = false;
    updateTailLengths(next ? next->roomFrames() : 0);
    publish(std::move(next));
}

void OutputEffects::updateTailLengths(int roomFrames) {
    const auto millis = [](const Impulse& ir, double fallback) {
        const double value = ir.sampleRate > 0.0 ? 1000.0 * ir.samples.getNumSamples() / ir.sampleRate : fallback;
        return static_cast<unsigned>(std::min(std::ceil(value), static_cast<double>(std::numeric_limits<unsigned>::max())));
    };
    cabinetMillis_.store(millis(cabinet_, 1000.0 * 48 / cabinetRate), std::memory_order_relaxed);
    const double base = millis(reverb_, 1000.0 * hallSeconds);
    const double early = std::min(base, 1000.0 * earlySeconds);
    const double roomMs = roomFrames > 0 ? 1000.0 * roomFrames / spec_.sampleRate
                                        : early + (base - early) * reverbSize_;
    reverbMillis_.store(static_cast<unsigned>(std::min(std::ceil(roomMs),
                            static_cast<double>(std::numeric_limits<unsigned>::max()))), std::memory_order_relaxed);
}

void OutputEffects::applyReverbSize(float ratio, bool immediate) {
    ratio = validRoomSize(ratio);
    std::lock_guard lock(setupMutex_);
    if (requestedReverbSize_ != ratio) {
        requestedReverbSize_ = ratio;
        reverbSizeFailed_ = false;
        reverbSizeChangedAt_ = juce::Time::getMillisecondCounter();
    }
    if (reverbSize_ == ratio || reverbSizeFailed_
        || (!immediate && juce::Time::getMillisecondCounter() - reverbSizeChangedAt_ < 150u))
        return;
    publishRoom(ratio);
}

void OutputEffects::publishRoom(float ratio) {
    std::unique_ptr<PreparedRoom> room;
    if (roomUsed_ && spec_.sampleRate > 0.0) {
        try {
            room = std::make_unique<PreparedRoom>(spec_, reverb_, ratio, impulseRevision_, reverbThread);
        } catch (const std::exception&) {
            reverbSizeFailed_ = true;
            return;
        }
    }
    reverbSize_ = ratio;
    updateTailLengths(room ? room->frames : 0);
    delete pendingRoom_.exchange(room.release(), std::memory_order_acq_rel);
}

double OutputEffects::tailSeconds(const Settings& settings) const noexcept {
    double seconds = 0.0;
    if (settings.cabinet) seconds += cabinetMillis_.load(std::memory_order_relaxed) * 0.001;
    if (settings.echoLevel > 0.0f) {
        const double repeats = settings.echoFeedback > 0.0f
            ? 1.0 + std::ceil(std::log(1.e-6) / std::log(settings.echoFeedback)) : 1.0;
        seconds += repeats * settings.echoDelayMs * 0.001;
    }
    if (settings.reverbLevel > 0.0f)
        seconds += (reverbMillis_.load(std::memory_order_relaxed) + settings.preDelayMs) * 0.001;
    return seconds;
}

void OutputEffects::takePending() noexcept {
    // Retired objects are reclaimed away from the audio callback.
    if (retired_.load(std::memory_order_acquire) == nullptr) {
        if (auto* next = pending_.exchange(nullptr, std::memory_order_acq_rel)) {
            retired_.store(active_.release(), std::memory_order_release);
            active_.reset(next);
        }
    }
}

void OutputEffects::walkState(wdf::StateWalk& walk, bool echo) {
    if (!active_)
        return;
    auto& p = *active_;
    if (echo)
        p.echo.walkState(walk), p.chorus.walkState(walk), walk(p.wowPhase), walk(p.flutterPhase), walk(p.tapeDelay);
    else
        p.cabinet.walkState(walk, p.scratch);
}

bool OutputEffects::canSnapshot(const Settings& settings) const noexcept {
    return !active_ || ((active_->cabinet.drain == 0 || active_->cabinet.inputs.getNumSamples() > 0)
                        && (!active_->reverb || (settings.reverbLevel == 0.0f && active_->reverb->drain == 0)));
}

void OutputEffects::clear(int parts) noexcept {
    if (!active_)
        return;
    if (parts & cabinetPart)
        active_->cabinet.reset();
    if (parts & echoPart)
        active_->echo.reset(), active_->chorus.reset();
    if (parts & reverbPart) {
        if (active_->reverb)
            active_->reverb->reverb->clear();
        active_->preDelay.reset(), active_->fadeRemaining = 0;
    }
}

void OutputEffects::process(Block block, const Settings& settings, bool offline, int parts) noexcept {
    // A slot plays only its echo, so it takes its first build here.
    if (parts == allParts || (parts == echoPart && !active_))
        takePending();
    if (!active_) return;
    // Wait for a pending impulse swap, whose cabinet is already shaped.
    if ((parts & cabinetPart) && pending_.load(std::memory_order_acquire) == nullptr
        && retiredCabinet_.load(std::memory_order_acquire) == nullptr) {
        if (auto* response = pendingCabinet_.exchange(nullptr, std::memory_order_acq_rel)) {
            // The convolution crossfades to the new response itself.
            active_->cabinet.convolution.loadImpulseResponse(std::move(*response), active_->cabinetResponseRate,
                                                             Convolution::Stereo::yes, Convolution::Trim::no, Convolution::Normalise::no);
            retiredCabinet_.store(response, std::memory_order_release);
        }
    }
    if ((parts & reverbPart) && !active_->fading && active_->fadeRemaining == 0 && retiredRoom_.load(std::memory_order_acquire) == nullptr) {
        if (auto* room = pendingRoom_.exchange(nullptr, std::memory_order_acq_rel)) {
            const auto revision = active_->impulseRevision;
            if (room->impulseRevision == revision) {
                active_->beginRoomSwap(room, offline);
            } else {
                // Keep a room prepared for an impulse swap that the audio
                // thread has yet to consume. A newer request takes priority.
                PreparedRoom* empty = nullptr;
                if (room->impulseRevision < revision ||
                    !pendingRoom_.compare_exchange_strong(empty, room, std::memory_order_acq_rel))
                    retiredRoom_.store(room, std::memory_order_release);
            }
        }
    }
    active_->process(block, settings, offline, parts);
    if ((parts & reverbPart) && active_->fading && active_->fadeRemaining == 0)
        retiredRoom_.store(active_->fading.release(), std::memory_order_release);
}

} // namespace livewdf

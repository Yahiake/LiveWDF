#include "SuperSimplePowerAmp.h"

#include "format/Json.h"

#include <algorithm>
#include <cmath>

namespace livewdf {
namespace {

float number(const wdf::json::Value& value, float fallback) {
    return value.isNumber() ? static_cast<float>(value.asDouble()) : fallback;
}

float onePole(float input, float alpha, float& state) noexcept {
    alpha = std::clamp(alpha, 0.f, .99995f);
    state = alpha * state + (1.f - alpha) * input;
    return state;
}

float smoothAbs(float value) noexcept {
    return std::sqrt(value * value + 1.e-6f);
}

float sigmoid(float value) noexcept {
    if (value >= 0.f) {
        const float term = std::exp(-value);
        return 1.f / (1.f + term);
    }
    const float term = std::exp(value);
    return term / (1.f + term);
}

} // namespace

float SuperSimplePowerAmp::Biquad::process(float input) noexcept {
    const double output = b0 * input + z1;
    z1 = b1 * input - a1 * output + z2;
    z2 = b2 * input - a2 * output;
    return static_cast<float>(output);
}

void SuperSimplePowerAmp::Layer::reset() noexcept {
    for (auto& branch : history) branch.fill(0.f);
    for (auto& section : biquads) section.reset();
    previous = lowState = bias = 0.f;
}

// Linear between the points, and along the end segments beyond them.
float SuperSimplePowerAmp::Layer::shape(float input) const noexcept {
    const auto* begin = curveX.data();
    const auto i = std::clamp(static_cast<int>(std::upper_bound(begin, begin + curveCount, input) - begin), 1, curveCount - 1);
    const auto at = [&](int k) { return static_cast<size_t>(k); };
    return curveY[at(i - 1)] + (input - curveX[at(i - 1)]) * (curveY[at(i)] - curveY[at(i - 1)]) / (curveX[at(i)] - curveX[at(i - 1)]);
}

float SuperSimplePowerAmp::Layer::process(
    float input, const std::array<float, sharedControls>& shared,
    float lowInputGain, float lowAlpha) noexcept {
    float fast = input;
    if (fir) {
        fast = 0.f;
        for (int branch = 0; branch < branches; ++branch) {
            auto& h = history[static_cast<size_t>(branch)];
            for (int tap = kernelSize - 1; tap > 0; --tap)
                h[static_cast<size_t>(tap)] = h[static_cast<size_t>(tap - 1)];
            h[0] = input;
            float sum = branchBias[static_cast<size_t>(branch)];
            for (int tap = 0; tap < kernelSize; ++tap)
                sum += taps[static_cast<size_t>(branch)][static_cast<size_t>(tap)] * h[static_cast<size_t>(tap)];
            fast += sum * branchGain[static_cast<size_t>(branch)];
        }
    }

    std::array<float, layerControls> controls{};
    for (int output = 0; output < layerControls; ++output)
        for (int source = 0; source < sharedControls; ++source)
            controls[static_cast<size_t>(output)] +=
                controlMix[static_cast<size_t>(output)][static_cast<size_t>(source)] * shared[static_cast<size_t>(source)];

    float mixed = fast;
    if (biquad)
        for (int section = 0; section < biquadCount; ++section)
            mixed = biquads[static_cast<size_t>(section)].process(mixed);
    if (rail)
        return std::clamp(mixed * outputGain, railLow, railHigh);
    if (curve) {
        const float linear = mixed * outputGain, output = shape(linear + bias);
        bias += biasMix * (biasLoop * (linear - output) - bias);
        return output;
    }
    if (!clip)
        return mixed * outputGain;

    const float driveScale = std::max(.25f, 1.f + controls[0]);
    const float driven = mixed * inputGain * driveScale;
    const float spiked = driven + overshootBeta * std::max(0.f, 1.f + controls[3]) * (driven - previous);
    previous = driven;
    const float shape = std::clamp(clipShape, .25f, 8.f);
    const float threshold = std::clamp(clipGateThreshold, .1f, 1.5f)
        * std::max(.25f, 1.f + controls[1]);
    const float gate = sigmoid((smoothAbs(spiked) - threshold)
        * std::clamp(clipGateSharpness, 1.f, 12.f));
    const float dynamicShape = shape * std::max(.25f, 1.f + controls[2]
        + std::clamp(textureAmount, 0.f, 2.f) * gate);
    const float clipped = spiked / (1.f + dynamicShape * smoothAbs(spiked));
    const float restored = onePole((spiked - clipped) * lowInputGain, lowAlpha, lowState);
    return (clipped + std::clamp(postClipLowLeak, 0.f, 1.f) * restored) * outputGain;
}

std::array<float, SuperSimplePowerAmp::sharedControls>
SuperSimplePowerAmp::Control::process(float input) noexcept {
    const float magnitude = smoothAbs(input);
    std::array<float, sharedControls> shared{onePole(input * lowInputGain, lowAlpha, lowState),
                                             onePole(magnitude, fastAlpha, fastState),
                                             onePole(magnitude, slowAlpha, slowState)};
    std::ranges::copy(knobs, shared.begin() + 3);
    return shared;
}

int SuperSimplePowerAmp::knobIndex(const std::string& name) const noexcept {
    for (int index = 0; index < knobCount_; ++index)
        if (knobNames_[static_cast<size_t>(index)] == name)
            return index;
    return -1;
}

// A knob drives its control through a fitted taper, sampled at evenly spaced positions.
float SuperSimplePowerAmp::knobCurve(int index, float position) const noexcept {
    const auto& curve = knobCurves_[static_cast<size_t>(index)];
    const float scaled = std::clamp(position, 0.f, 1.f) * (curvePoints - 1);
    const int point = std::min(static_cast<int>(scaled), curvePoints - 2);
    const float frac = scaled - static_cast<float>(point);
    return curve[static_cast<size_t>(point)] + (curve[static_cast<size_t>(point + 1)] - curve[static_cast<size_t>(point)]) * frac;
}

void SuperSimplePowerAmp::setKnob(int index, float position) noexcept {
    control_.knobs[static_cast<size_t>(index)] =
        knobCurve(index, position) - knobCurve(index, knobDefaults_[static_cast<size_t>(index)]);
}

bool SuperSimplePowerAmp::load(const std::string& json) {
    wdf::json::Value root;
    std::string error;
    if (!wdf::json::Value::parse(json, root, error) || !root.isObject())
        return false;
    const int branches = root["branches"].asInt(2);
    const int kernel = root["kernel_size"].asInt(16);
    const int count = root["num_layers"].asInt(1);
    const auto& layerJson = root["layers"];
    if (branches < 1 || branches > maxBranches || kernel < 1 || kernel > maxKernel
        || count < 1 || count > maxLayers || !layerJson.isArray()
        || static_cast<int>(layerJson.arrVal.size()) != count)
        return false;

    SuperSimplePowerAmp next;
    next.layerCount_ = count;
    next.gainScale_ = number(root["gain_scale"], 1.f);
    const auto& control = root["control"];
    next.control_.lowInputGain = number(control["low_input_gain"], .3f);
    next.control_.lowAlpha = number(control["low_alpha"], .97f);
    next.control_.fastAlpha = number(control["fast_env_alpha"], .65f);
    next.control_.slowAlpha = number(control["slow_env_alpha"], .985f);
    if (const auto& knobs = root["knobs"]; knobs.isArray()) {
        if (knobs.arrVal.size() > static_cast<size_t>(maxKnobs))
            return false;
        next.knobCount_ = static_cast<int>(knobs.arrVal.size());
        for (int index = 0; index < next.knobCount_; ++index) {
            next.knobNames_[static_cast<size_t>(index)] = knobs[static_cast<size_t>(index)]["name"].asString("");
            next.knobDefaults_[static_cast<size_t>(index)] = number(knobs[static_cast<size_t>(index)]["default"], 0.f);
            const auto& curve = knobs[static_cast<size_t>(index)]["curve"];
            if (!curve.isArray() || curve.arrVal.size() != static_cast<size_t>(curvePoints))
                return false;
            for (int point = 0; point < curvePoints; ++point)
                next.knobCurves_[static_cast<size_t>(index)][static_cast<size_t>(point)] =
                    number(curve[static_cast<size_t>(point)], 0.f);
        }
    }

    for (int index = 0; index < count; ++index) {
        auto& layer = next.layers_[static_cast<size_t>(index)];
        const auto& value = layerJson[static_cast<size_t>(index)];
        const auto mode = value["layer_mode"].asString("full");
        layer.branches = branches;
        layer.kernelSize = kernel;
        layer.fir = mode == "fir" || mode == "full";
        layer.clip = mode == "clip" || mode == "full";
        layer.rail = mode == "rail";
        layer.curve = mode == "curve";
        layer.biquad = mode == "biquad" || layer.rail || layer.curve;
        if (!layer.fir && !layer.clip && !layer.biquad)
            return false;
        const auto& gains = value["branch_gain"];
        const auto& biases = value["branch_bias"];
        const auto& taps = value["fir_taps"];
        if (!gains.isArray() || !biases.isArray() || !taps.isArray())
            return false;
        for (int branch = 0; branch < branches; ++branch) {
            if (static_cast<int>(gains.arrVal.size()) <= branch
                || static_cast<int>(biases.arrVal.size()) <= branch
                || static_cast<int>(taps.arrVal.size()) <= branch
                || !taps[static_cast<size_t>(branch)].isArray()
                || static_cast<int>(taps[static_cast<size_t>(branch)].arrVal.size()) < kernel)
                return false;
            layer.branchGain[static_cast<size_t>(branch)] = number(gains[static_cast<size_t>(branch)], 0.f);
            layer.branchBias[static_cast<size_t>(branch)] = number(biases[static_cast<size_t>(branch)], 0.f);
            // The fit's taps run oldest sample first (a causal conv1d), the history here newest first.
            for (int tap = 0; tap < kernel; ++tap)
                layer.taps[static_cast<size_t>(branch)][static_cast<size_t>(tap)] =
                    number(taps[static_cast<size_t>(branch)][static_cast<size_t>(kernel - 1 - tap)], 0.f);
        }
        const auto& mixes = value["control_mix"];
        if (mixes.isArray())
            for (int output = 0; output < layerControls && output < static_cast<int>(mixes.arrVal.size()); ++output)
                for (int source = 0; source < sharedControls
                     && mixes[static_cast<size_t>(output)].isArray()
                     && source < static_cast<int>(mixes[static_cast<size_t>(output)].arrVal.size()); ++source)
                    layer.controlMix[static_cast<size_t>(output)][static_cast<size_t>(source)] =
                        number(mixes[static_cast<size_t>(output)][static_cast<size_t>(source)], 0.f);

        const auto& sections = value["biquad_sections"];
        if (layer.biquad) {
            if (!sections.isArray() || sections.arrVal.empty()
                || sections.arrVal.size() > static_cast<size_t>(maxBiquads))
                return false;
            layer.biquadCount = static_cast<int>(sections.arrVal.size());
            for (int section = 0; section < layer.biquadCount; ++section) {
                const auto& source = sections[static_cast<size_t>(section)];
                auto& target = layer.biquads[static_cast<size_t>(section)];
                target.b0 = source["b0"].asDouble(1.);
                target.b1 = source["b1"].asDouble(0.);
                target.b2 = source["b2"].asDouble(0.);
                target.a1 = source["a1"].asDouble(0.);
                target.a2 = source["a2"].asDouble(0.);
            }
        }
        layer.postClipLowLeak = number(value["post_clip_low_leak"], 0.f);
        layer.inputGain = number(value["input_gain"], 1.f);
        layer.overshootBeta = number(value["overshoot_beta"], 0.f);
        layer.outputGain = number(value["output_gain"], 1.f);
        layer.clipShape = number(value["clip_shape"], 1.f);
        layer.clipGateThreshold = number(value["clip_gate_threshold"], .55f);
        layer.clipGateSharpness = number(value["clip_gate_sharpness"], 6.f);
        layer.textureAmount = number(value["texture_amount"], 0.f);
        layer.railLow = number(value["rail_low"], 0.f);
        layer.railHigh = number(value["rail_high"], 0.f);
        const auto& curveX = value["curve_x"];
        const auto& curveY = value["curve_y"];
        if (layer.curve) {
            if (!curveX.isArray() || curveX.arrVal.size() < 2 || curveX.arrVal.size() > static_cast<size_t>(maxCurve)
                || curveY.arrVal.size() != curveX.arrVal.size())
                return false;
            layer.curveCount = static_cast<int>(curveX.arrVal.size());
            for (size_t point = 0; point < curveX.arrVal.size(); ++point) {
                layer.curveX[point] = number(curveX[point], 0.f);
                layer.curveY[point] = number(curveY[point], 0.f);
            }
        }
        layer.biasMix = number(value["bias_mix"], 0.f);
        layer.biasLoop = number(value["bias_loop"], 0.f);
    }
    next.loaded_ = true;
    *this = std::move(next);
    return true;
}

void SuperSimplePowerAmp::reset() noexcept {
    control_.reset();
    for (int index = 0; index < layerCount_; ++index)
        layers_[static_cast<size_t>(index)].reset();
}

void SuperSimplePowerAmp::process(float* samples, int frames) noexcept {
    if (!loaded_ || samples == nullptr)
        return;
    for (int frame = 0; frame < frames; ++frame) {
        float sample = samples[frame];
        const auto controls = control_.process(sample);
        for (int layer = 0; layer < layerCount_; ++layer) {
            sample = layers_[static_cast<size_t>(layer)].process(
                sample, controls, control_.lowInputGain, control_.lowAlpha);
            if (layer == tapLayer)
                tapped = sample;
        }
        samples[frame] = sample * gainScale_;
    }
}

} // namespace livewdf

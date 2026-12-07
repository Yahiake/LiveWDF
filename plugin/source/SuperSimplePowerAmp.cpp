#include "SuperSimplePowerAmp.h"

#include "format/Json.h"
#include "spice/Circuit.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <numeric>
#include <span>
#include <utility>

namespace livewdf {
namespace {

float number(const wdf::json::Value& value, float fallback) {
    return value.isNumber() ? static_cast<float>(value.asDouble()) : fallback;
}

float onePole(float input, float alpha, float maxAlpha, float& state) noexcept {
    alpha = std::clamp(alpha, 0.f, maxAlpha);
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

float curveAt(std::span<const float> curve, float position) noexcept {
    const float scaled = std::clamp(position, 0.f, 1.f) * static_cast<float>(curve.size() - 1);
    const size_t point = std::min(static_cast<size_t>(scaled), curve.size() - 2);
    const float frac = scaled - static_cast<float>(point);
    return curve[point] + (curve[point + 1] - curve[point]) * frac;
}

template <size_t Size>
int readNumbers(const wdf::json::Value& values, std::array<float, Size>& into) {
    const size_t count = values.arrVal.size();
    if (count < 2 || count > Size)
        return 0;
    for (size_t index = 0; index < count; ++index)
        into[index] = number(values[index], 0.f);
    return static_cast<int>(count);
}

} // namespace

float SuperSimplePowerAmp::Biquad::process(float input) noexcept {
    const double output = b0 * input + z1;
    z1 = b1 * input - a1 * output + z2;
    z2 = b2 * input - a2 * output;
    return static_cast<float>(output);
}

// The fit's RBJ sections at the playing rate.
void SuperSimplePowerAmp::Layer::follow(const std::array<float, knobControls>& knobs,
                                        const std::array<float, maxKnobs>& positions) noexcept {
    if (kfirKnobCount > 0) {
        auto& mixed = taps[0];
        mixed.fill(0.f);
        for (int corner = 0; corner < 1 << kfirKnobCount; ++corner) {
            float weight = 1.f;
            for (int k = 0; k < kfirKnobCount; ++k) {
                const float position = positions[static_cast<size_t>(kfirKnobs[static_cast<size_t>(k)])];
                weight *= (corner >> k & 1) != 0 ? position : 1.f - position;
            }
            for (int tap = 0; tap < kernelSize; ++tap)
                mixed[static_cast<size_t>(tap)] += weight * kfirTaps[static_cast<size_t>(corner)][static_cast<size_t>(tap)];
        }
    }
    if (clipKnob >= 0) {
        const auto at = [&](size_t curve) {
            return curveAt(std::span(clipCurves[curve]).first(static_cast<size_t>(clipPoints[curve])),
                           positions[static_cast<size_t>(clipKnob)]);
        };
        clipDrive = std::exp(at(0));
        clipShift = at(1);
        clipLevel = std::exp(at(2));
    }
    double levelDb = 0.;
    for (size_t k = 0; k < knobs.size(); ++k)
        levelDb += knobLevelDb[k] * knobs[k];
    knobLevel = static_cast<float>(std::pow(10., levelDb / 20.));
    for (int index = 0; index < biquadCount; ++index) {
        const auto& band = bands[static_cast<size_t>(index)];
        double db = band.db, octaves = 0.;
        for (size_t k = 0; k < knobs.size(); ++k) {
            db += band.knobDb[k] * knobs[k];
            octaves += band.knobOctaves[k] * knobs[k];
        }
        const double hz = std::min(std::clamp(band.hz * std::exp2(octaves), band.lowest, band.highest), .45 * rate);
        const double w = 2. * 3.141592653589793 * hz / rate, cw = std::cos(w), alpha = std::sin(w) / (2. * std::max(band.q, 1e-3));
        const double a = std::pow(10., std::clamp(db, -30., 30.) / 40.);
        std::array<double, 6> k{1. + alpha * a, -2. * cw, 1. - alpha * a, 1. + alpha / a, -2. * cw, 1. - alpha / a};
        if (band.type == "low_cut") {
            k = {(1. + cw) * .5, -(1. + cw), (1. + cw) * .5, 1. + alpha, -2. * cw, 1. - alpha};
        } else if (band.type == "low_shelf") {
            const double s = 2. * std::sqrt(a) * alpha;
            k = {a * ((a + 1.) - (a - 1.) * cw + s), 2. * a * ((a - 1.) - (a + 1.) * cw), a * ((a + 1.) - (a - 1.) * cw - s),
                 (a + 1.) + (a - 1.) * cw + s, -2. * ((a - 1.) + (a + 1.) * cw), (a + 1.) + (a - 1.) * cw - s};
        }
        auto& section = biquads[static_cast<size_t>(index)];
        section.b0 = k[0] / k[3];
        section.b1 = k[1] / k[3];
        section.b2 = k[2] / k[3];
        section.a1 = k[4] / k[3];
        section.a2 = k[5] / k[3];
    }
}

void SuperSimplePowerAmp::Layer::reset() noexcept {
    for (auto& branch : history) branch.fill(0.f);
    for (auto& section : biquads) section.reset();
    previous = lowState = sagState = 0.f;
}

float SuperSimplePowerAmp::Layer::process(
    float input, const std::array<float, sharedControls>& shared,
    float lowInputGain, float lowAlpha, float maxAlpha) noexcept {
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

    float mixed = fast;
    if (biquad)
        for (int section = 0; section < biquadCount; ++section)
            mixed = biquads[static_cast<size_t>(section)].process(mixed);
    if (rail)
        return std::clamp(mixed * outputGain, railLow, railHigh);
    if (!clip)
        return mixed * outputGain * knobLevel;

    std::array<float, layerControls> controls{};
    for (int output = 0; output < rows; ++output)
        for (int source = 0; source < columns; ++source)
            controls[static_cast<size_t>(output)] +=
                controlMix[static_cast<size_t>(output)][static_cast<size_t>(source)] * shared[static_cast<size_t>(source)];

    const float driveScale = std::max(.25f, 1.f + controls[0]);
    const float driven = mixed * inputGain * clipDrive * driveScale;
    const float slope = driven - previous;
    const float spiked = driven + overshootBeta * std::max(0.f, 1.f + controls[3]) * slope;
    previous = driven;
    const float shape = std::clamp(clipShape, .25f, 8.f);
    const float threshold = std::clamp(clipGateThreshold, .1f, 1.5f)
        * std::max(.25f, 1.f + controls[1]);
    const float rest = clipBias + clipShift;
    float bias = rest;
    if (biasEnv)
        bias += controls[4];
    if (sag)
        bias -= sagAmount * onePole(std::max(0.f, spiked), sagDecay, maxAlpha, sagState);
    float biased = spiked + bias;
    const float sharpness = std::clamp(clipGateSharpness, 1.f, 12.f);
    const float gate = sigmoid((smoothAbs(biased) - threshold) * sharpness);
    float hardness = 1.f + controls[2] + std::clamp(textureAmount, 0.f, 2.f) * gate;
    if (memory)
        hardness += hysteresis * sigmoid((smoothAbs(shared[2] + controls[5]) - threshold) * sharpness);
    const float dynamicShape = shape * std::max(.25f, hardness);
    if (edge)
        biased += edgeAmount * gate * std::tanh(edgeGain * slope);
    const float clipped = biased / (1.f + dynamicShape * smoothAbs(biased)) - rest / (1.f + dynamicShape * smoothAbs(rest));
    const float restored = onePole((spiked - clipped) * lowInputGain, lowAlpha, maxAlpha, lowState);
    return (clipped + std::clamp(postClipLowLeak, 0.f, 1.f) * restored) * outputGain * clipLevel;
}

std::array<float, SuperSimplePowerAmp::sharedControls>
SuperSimplePowerAmp::Control::process(float input) noexcept {
    const float magnitude = smoothAbs(input);
    std::array<float, sharedControls> shared{onePole(input * lowInputGain, lowAlpha, maxAlpha, lowState),
                                             onePole(magnitude, fastAlpha, maxAlpha, fastState),
                                             onePole(magnitude, slowAlpha, maxAlpha, slowState)};
    std::ranges::copy(knobs, shared.begin() + 3);
    return shared;
}

int SuperSimplePowerAmp::knobIndex(const std::string& name) const noexcept {
    for (int index = 0; index < knobCount_; ++index)
        if (knobNames_[static_cast<size_t>(index)] == name)
            return index;
    return -1;
}

// A knob drives its control through a fitted taper, sampled at evenly spaced positions. A warped fit samples it at
// (i / (points - 1))^2 instead: a log pot does most of its work near 0, more than one even segment can hold.
float SuperSimplePowerAmp::knobCurve(int index, float position) const noexcept {
    const auto points = static_cast<size_t>(knobCurveSizes_[static_cast<size_t>(index)]);
    return curveAt(std::span(knobCurves_[static_cast<size_t>(index)]).first(points),
                   knobWarp_ ? std::sqrt(std::clamp(position, 0.f, 1.f)) : position);
}

PotChange PotChange::read(const wdf::json::Value& knob) {
    PotChange change;
    if (const auto& pot = knob["pot_change"]; pot.isObject()) {
        change.taper_ = wdf::potTaperNamed(pot["taper"].asString());
        change.fittedTaper_ = wdf::potTaperNamed(pot["fitted_taper"].asString());
        change.mid_ = pot["mid"].asDouble();
        change.fittedMid_ = pot["fitted_mid"].asDouble();
        change.reversed_ = pot["reversed"].asBool();
        change.changed_ = true;
    }
    return change;
}

float PotChange::fittedPosition(float position) noexcept {
    if (changed_ && position != played_) {
        const double fraction = wdf::taperFraction(played_ = position, taper_, mid_);
        fitted_ = static_cast<float>(wdf::taperPosition(reversed_ ? 1. - fraction : fraction, fittedTaper_, fittedMid_));
    }
    return changed_ ? fitted_ : position;
}

void SuperSimplePowerAmp::setKnob(int index, float position) noexcept {
    position = potChanges_[static_cast<size_t>(index)].fittedPosition(position);
    const float value = knobCurve(index, position) - knobCurve(index, knobDefaults_[static_cast<size_t>(index)]);
    knobsMoved_ |= position != std::exchange(knobPositions_[static_cast<size_t>(index)], position);
    knobsMoved_ |= value != std::exchange(control_.knobs[static_cast<size_t>(index)], value);
    // Pairs in the fit's order (0,1), (0,2) ... (1,2) ...
    for (size_t i = 0, pair = static_cast<size_t>(knobCount_); knobPairs_ && i < static_cast<size_t>(knobCount_); ++i)
        for (size_t j = i + 1; j < static_cast<size_t>(knobCount_); ++j)
            control_.knobs[pair++] = control_.knobs[i] * control_.knobs[j];
}

bool SuperSimplePowerAmp::load(const std::string& json, double rate) {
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

    const auto built = std::make_unique<SuperSimplePowerAmp>();
    auto& next = *built;
    next.layerCount_ = count;
    next.gainScale_ = number(root["gain_scale"], 1.f);
    next.fitFullScaleVolts_ = number(root["fit_full_scale_volts"], 0.f);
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
            next.knobPositions_[static_cast<size_t>(index)] = next.knobDefaults_[static_cast<size_t>(index)];
            next.potChanges_[static_cast<size_t>(index)] = PotChange::read(knobs[static_cast<size_t>(index)]);
            next.knobCurveSizes_[static_cast<size_t>(index)] =
                readNumbers(knobs[static_cast<size_t>(index)]["curve"], next.knobCurves_[static_cast<size_t>(index)]);
            if (next.knobCurveSizes_[static_cast<size_t>(index)] == 0)
                return false;
        }
    }

    const auto has = [&](const char* feature) {
        return std::ranges::any_of(root["features"].arrVal, [&](const auto& name) { return name.asString("") == feature; });
    };
    next.knobPairs_ = has("knob_pairs");
    next.knobWarp_ = root["knob_warp"].asBool(false);
    for (const auto& knob : root["zero_knobs"].arrVal) {
        const int index = knob.asInt(-1);
        if (index < 0 || index >= next.knobCount_)
            return false;
        next.zeroKnobs_[static_cast<size_t>(index)] = next.knobsMoved_ = true;
    }
    for (int index = 0; index < count; ++index) {
        auto& layer = next.layers_[static_cast<size_t>(index)];
        layer.sag = has("sag");
        layer.biasEnv = has("bias_env");
        layer.memory = has("memory");
        layer.edge = has("edge");
        layer.rows = layer.memory ? 6 : layer.biasEnv ? 5 : 4;
        layer.columns = 3 + next.knobCount_ + (next.knobPairs_ ? next.knobCount_ * (next.knobCount_ - 1) / 2 : 0);
        const auto& value = layerJson[static_cast<size_t>(index)];
        const auto mode = value["layer_mode"].asString("full");
        layer.branches = branches;
        layer.kernelSize = kernel;
        layer.fir = mode == "fir" || mode == "full" || mode == "kfir";
        layer.clip = mode == "clip" || mode == "full";
        layer.rail = mode == "rail";
        layer.biquad = mode == "biquad" || layer.rail;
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
        if (mode == "kfir") {
            const auto& knobs = value["kfir_knobs"];
            const auto& sets = value["kfir_taps"];
            layer.kfirKnobCount = static_cast<int>(knobs.arrVal.size());
            if (branches != 1 || layer.kfirKnobCount < 1 || layer.kfirKnobCount > maxKfirKnobs
                || sets.arrVal.size() != size_t{1} << layer.kfirKnobCount)
                return false;
            for (int k = 0; k < layer.kfirKnobCount; ++k) {
                layer.kfirKnobs[static_cast<size_t>(k)] = knobs[static_cast<size_t>(k)].asInt(-1);
                if (layer.kfirKnobs[static_cast<size_t>(k)] < 0 || layer.kfirKnobs[static_cast<size_t>(k)] >= next.knobCount_)
                    return false;
            }
            for (size_t corner = 0; corner < sets.arrVal.size(); ++corner) {
                if (sets[corner].arrVal.size() != static_cast<size_t>(kernel))
                    return false;
                for (int tap = 0; tap < kernel; ++tap)
                    layer.kfirTaps[corner][static_cast<size_t>(tap)] = number(sets[corner][static_cast<size_t>(kernel - 1 - tap)], 0.f);
            }
            layer.knobbed = true;
            next.knobsMoved_ = true;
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
                auto& band = layer.bands[static_cast<size_t>(section)];
                band.type = source["type"].asString("");
                band.hz = source["freq_hz"].asDouble(1000.);
                band.db = source["gain_db"].asDouble(0.);
                band.q = source["q"].asDouble(.707);
                band.lowest = source["freq_min"].asDouble(20.);
                band.highest = source["freq_max"].asDouble(20000.);
                for (size_t knob = 0; knob < source["knob_gain_db"].arrVal.size() && knob < band.knobDb.size(); ++knob) {
                    band.knobDb[knob] = number(source["knob_gain_db"][knob], 0.f);
                    band.knobOctaves[knob] = number(source["knob_octaves"][knob], 0.f);
                    layer.knobbed = true;
                }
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
        layer.clipBias = number(value["clip_bias"], 0.f);
        layer.sagAmount = number(value["sag_amount"], 0.f);
        layer.sagDecay = number(value["sag_decay"], .988f);
        layer.hysteresis = number(value["hysteresis_amount"], 0.f);
        layer.edgeAmount = number(value["edge_texture_amount"], 0.f);
        layer.edgeGain = number(value["edge_texture_gain"], 4.f);
        for (size_t knob = 0; knob < value["knob_level_db"].arrVal.size() && knob < layer.knobLevelDb.size(); ++knob)
            layer.knobLevelDb[knob] = number(value["knob_level_db"][knob], 0.f);
        if (const auto& knobClip = value["knob_clip"]; knobClip.isObject()) {
            layer.clipKnob = knobClip["knob"].asInt(-1);
            if (!layer.clip || layer.clipKnob < 0 || layer.clipKnob >= next.knobCount_ || knobClip["curve"].arrVal.size() != 3)
                return false;
            for (size_t curve = 0; curve < 3; ++curve)
                if ((layer.clipPoints[curve] = readNumbers(knobClip["curve"][curve], layer.clipCurves[curve])) == 0)
                    return false;
            layer.knobbed = next.knobsMoved_ = true;
        }
        if (rate == fittedRate)
            continue;
        // A first difference stands for a slope, which a sample further apart sees larger.
        layer.overshootBeta *= static_cast<float>(rate / fittedRate);
        layer.edgeGain *= static_cast<float>(rate / fittedRate);
        layer.sagDecay = static_cast<float>(pole(layer.sagDecay, rate));
        layer.rate = rate;
        for (auto& section : std::span(layer.biquads).first(static_cast<size_t>(layer.biquadCount)))
            moveBiquad(section, rate);
        for (auto& set : std::span(layer.kfirTaps).first(size_t{1} << layer.kfirKnobCount))
            resampleTaps(set, kernel, rate);
        for (auto& branch : std::span(layer.taps).first(static_cast<size_t>(branches)))
            layer.kernelSize = resampleTaps(branch, kernel, rate);
        if (layer.knobbed)
            layer.follow(next.control_.knobs, next.knobPositions_);
    }
    if (const auto& skip = root["skip"]; skip.isObject()) {
        next.skipKnob_ = skip["knob"].asInt(-1);
        next.skipSize_ = readNumbers(skip["taps"], next.skipTaps_);
        next.skipPoints_ = readNumbers(skip["gain_curve"], next.skipCurve_);
        if (next.skipKnob_ < 0 || next.skipKnob_ >= next.knobCount_ || next.skipSize_ == 0 || next.skipPoints_ == 0)
            return false;
        if (rate != fittedRate)
            next.skipSize_ = resampleTaps(next.skipTaps_, next.skipSize_, rate);
        next.knobsMoved_ = true;
    }
    if (rate != fittedRate)
        for (auto* alpha : {&next.control_.lowAlpha, &next.control_.fastAlpha, &next.control_.slowAlpha, &next.control_.maxAlpha})
            *alpha = static_cast<float>(pole(*alpha, rate));
    if (rate > fittedRate) {
        // The fit knows nothing past its own Nyquist; its moved kernels mirror their passband up there, so an exact
        // preamp's tone near the host's Nyquist came out boosted.
        const double w = std::numbers::pi * fittedRate / rate, cw = std::cos(w), a0 = 1. + std::sin(w) / std::numbers::sqrt2;
        next.bandLimit_ = {(1. - cw) / 2. / a0, (1. - cw) / a0, (1. - cw) / 2. / a0, -2. * cw / a0, (2. - a0) / a0};
    }
    next.loaded_ = true;
    *this = std::move(next);
    return true;
}

void SuperSimplePowerAmp::reset() noexcept {
    control_.reset();
    bandLimit_.reset();
    skipHistory_.fill(0.f);
    for (int index = 0; index < layerCount_; ++index)
        layers_[static_cast<size_t>(index)].reset();
}

void SuperSimplePowerAmp::process(float* samples, int frames, std::array<float, 4>* history, int historyLayer) noexcept {
    if (!loaded_ || samples == nullptr)
        return;
    if (std::exchange(knobsMoved_, false)) {
        for (int layer = 0; layer < layerCount_; ++layer)
            if (layers_[static_cast<size_t>(layer)].knobbed)
                layers_[static_cast<size_t>(layer)].follow(control_.knobs, knobPositions_);
        if (skipKnob_ >= 0)
            skipGain_ = curveAt(std::span(skipCurve_).first(static_cast<size_t>(skipPoints_)),
                                knobPositions_[static_cast<size_t>(skipKnob_)]);
        zeroFade_ = 1.f;
        for (size_t knob = 0; knob < static_cast<size_t>(knobCount_); ++knob)
            if (zeroKnobs_[knob])
                zeroFade_ *= std::clamp(knobPositions_[knob] * static_cast<float>(knobCurveSizes_[knob] - 1), 0.f, 1.f);
    }
    for (int frame = 0; frame < frames; ++frame) {
        const float input = bandLimit_.process(samples[frame]);
        float sample = input;
        const auto controls = control_.process(sample);
        for (int layer = 0; layer < layerCount_; ++layer) {
            if (history != nullptr && layer == historyLayer)
                history[frame] = {sample, controls[0], controls[1], controls[2]};
            sample = layers_[static_cast<size_t>(layer)].process(
                sample, controls, control_.lowInputGain, control_.lowAlpha, control_.maxAlpha);
        }
        if (skipKnob_ >= 0) {
            std::copy_backward(skipHistory_.begin(), skipHistory_.begin() + skipSize_ - 1, skipHistory_.begin() + skipSize_);
            skipHistory_[0] = input;
            sample += skipGain_ * std::inner_product(skipTaps_.begin(), skipTaps_.begin() + skipSize_, skipHistory_.begin(), 0.f);
        }
        samples[frame] = sample * gainScale_ * zeroFade_;
    }
}

} // namespace livewdf

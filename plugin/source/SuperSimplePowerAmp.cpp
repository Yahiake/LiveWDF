#include "SuperSimplePowerAmp.h"

#include "format/Json.h"
#include "spice/Circuit.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <span>
#include <utility>

namespace livewdf {
namespace {

float number(const wdf::json::Value& value, float fallback) {
    return value.isNumber() ? static_cast<float>(value.asDouble()) : fallback;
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

float statedLiteError(const std::string& json) {
    wdf::json::Value root;
    std::string error;
    const float stated = wdf::json::Value::parse(json, root, error) ? number(root["liteError"], -1.f) : -1.f;
    return stated >= 0.f && stated <= 1000.f ? stated : -1.f;
}

int SuperSimplePowerAmp::knobIndex(const std::string& name) const noexcept {
    for (int index = 0; index < knobCount_; ++index)
        if (knobNames_[static_cast<size_t>(index)] == name)
            return index;
    return -1;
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
    next.fitWarped = root["fit_warped"].asBool(false);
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
        layer.rect = mode == "rect";
        if (!layer.fir && !layer.clip && !layer.biquad && !layer.rect)
            return false;
        const auto& gains = value["branch_gain"];
        const auto& taps = value["fir_taps"];
        if (!gains.isArray() || !taps.isArray())
            return false;
        for (int branch = 0; branch < branches; ++branch) {
            if (static_cast<int>(gains.arrVal.size()) <= branch
                || static_cast<int>(taps.arrVal.size()) <= branch
                || !taps[static_cast<size_t>(branch)].isArray()
                || static_cast<int>(taps[static_cast<size_t>(branch)].arrVal.size()) < kernel)
                return false;
            layer.branchGain[static_cast<size_t>(branch)] = number(gains[static_cast<size_t>(branch)], 0.f);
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
                const auto type = source["type"].asString("");
                band.type = type == "low_cut" ? lite::Shape::lowCut : type == "low_shelf" ? lite::Shape::lowShelf
                    : type == "high_shelf" ? lite::Shape::highShelf : lite::Shape::peak;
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
        layer.clipKnee = number(value["clip_knee"], 1.f);
        layer.clipTableSize = readNumbers(value["clip_table"], layer.clipTable);
        layer.clipRange = number(value["clip_range"], 4.f);
        layer.clipSmooth = value["clip_smooth"].asBool();
        layer.sagDepth = number(value["sag_depth"], 0.f);
        layer.tabulateKnee();
        layer.tabulateClip();
        layer.clipGateThreshold = number(value["clip_gate_threshold"], .55f);
        layer.clipGateSharpness = number(value["clip_gate_sharpness"], 6.f);
        layer.textureAmount = number(value["texture_amount"], 0.f);
        layer.railLow = number(value["rail_low"], 0.f);
        layer.railHigh = number(value["rail_high"], 0.f);
        layer.clipBias = number(value["clip_bias"], 0.f);
        if (layer.rect) {
            const auto& r = value["rect"];
            if (r.arrVal.size() != 6)
                return false;
            layer.rows = std::max(layer.rows, 5);
            layer.rectGp = number(r[0], 0.f), layer.rectGn = number(r[1], 0.f), layer.rectTp = number(r[2], 0.f);
            layer.rectTn = number(r[3], 0.f), layer.rectWidth = number(r[4], .01f), layer.rectLeak = number(r[5], 1.f);
        }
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
        next.bandLimited_ = true;
    }
    next.loaded_ = true;
    *this = std::move(next);
    return true;
}

} // namespace livewdf

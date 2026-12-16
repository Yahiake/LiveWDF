#pragma once

#include "device_lite_player.h"

#include "format/Json.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <span>

namespace livewdf::gp50 {

inline float number(const wdf::json::Value& value, float fallback) {
    return value.isNumber() ? static_cast<float>(value.asDouble()) : fallback;
}

// Into a table of the player, sized to the values first when the player is sized.
template <class Player, class Numbers>
int readNumbers(Player& player, const wdf::json::Value& values, Numbers& into) {
    const size_t count = values.arrVal.size();
    if (count < 2 || !player.size(into, count) || count > into.size())
        return 0;
    for (size_t index = 0; index < count; ++index)
        into[index] = number(values[index], 0.f);
    return static_cast<int>(count);
}

/// Fills a default-constructed player from a profile at `rate`.
template <class Player>
bool loadLite(Player& next, const wdf::json::Value& root, double rate) {
    using Band = typename Player::Band;
    constexpr int maxBranches = Player::maxBranches, maxKernel = Player::maxKernel, maxLayers = Player::maxLayers;
    constexpr int maxKnobs = Player::maxKnobs, maxKfirKnobs = Player::maxKfirKnobs;
    const int branches = root["branches"].asInt(2);
    const int kernel = root["kernel_size"].asInt(16);
    const int count = root["num_layers"].asInt(1);
    const auto& layerJson = root["layers"];
    if (branches < 1 || branches > maxBranches || kernel < 1 || kernel > maxKernel
        || count < 1 || count > maxLayers || !layerJson.isArray()
        || static_cast<int>(layerJson.arrVal.size()) != count)
        return false;

    if (!next.size(next.layers_, static_cast<size_t>(count)))
        return false;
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
        if (!next.size(next.knobCurves_, knobs.arrVal.size())
            || !next.size(next.knobLevelCurves_, knobs.arrVal.size() + root["level_map"].isArray())
            || !next.size(next.knobPotCurves_, knobs.arrVal.size()))
            return false;
        for (int index = 0; index < next.knobCount_; ++index) {
            next.knobDefaults_[static_cast<size_t>(index)] = number(knobs[static_cast<size_t>(index)]["default"], 0.f);
            next.knobPositions_[static_cast<size_t>(index)] = next.knobDefaults_[static_cast<size_t>(index)];
            next.knobCurveSizes_[static_cast<size_t>(index)] =
                readNumbers(next, knobs[static_cast<size_t>(index)]["curve"], next.knobCurves_[static_cast<size_t>(index)]);
            if (next.knobCurveSizes_[static_cast<size_t>(index)] == 0)
                return false;
            next.knobLevelSizes_[static_cast<size_t>(index)] =
                readNumbers(next, knobs[static_cast<size_t>(index)]["level_db"], next.knobLevelCurves_[static_cast<size_t>(index)]);
            next.knobsMoved_ = next.knobsMoved_ || next.knobLevelSizes_[static_cast<size_t>(index)] > 0;
        }
    }
    if (const auto& map = root["level_map"]; map.isArray()) {
        const int n = map[0].asInt(0);
        if (n < 1 || n > 8 || next.knobLevelCurves_.size() <= static_cast<size_t>(next.knobCount_))
            return false;
        const size_t count = map.arrVal.size(), end = 1 + static_cast<size_t>(n) + (size_t{1} << n);
        auto& values = next.levelMap();
        if (count < end || !next.size(values, count))
            return false;
        for (size_t i = 0; i < count; ++i) {
            const int v = map[i].asInt(128);
            if (v < -128 || v > 127 || (i >= 1 && i <= static_cast<size_t>(n) && (v < 0 || v >= next.knobCount_)))
                return false;
            values[i] = static_cast<int8_t>(v);
        }
        const int8_t* pair = values.data() + end;
        const auto knots = [](const int8_t* v, int size) {
            return v[0] == -128 && v[size - 1] == 127 && std::adjacent_find(v, v + size, std::greater_equal<>{}) == v + size;
        };
        if (count != end
            && (count < end + 6 || pair[4] < 2 || pair[5] < 2 || pair[0] < 0 || pair[1] < 0 || pair[2] < -1
                || std::max({pair[0], pair[1], pair[2]}) >= next.knobCount_ || pair[3] < 0 || pair[3] > 100
                || count != end + 6 + pair[4] + pair[5] + pair[4] * pair[5] + (pair[2] >= 0 ? pair[4] : 0)
                || !knots(pair + 6, pair[4]) || !knots(pair + 6 + pair[4], pair[5])))
            return false;
        next.knobsMoved_ = true;
    }

    const auto has = [&](const char* feature) {
        return std::ranges::any_of(root["features"].arrVal, [&](const auto& name) { return name.asString("") == feature; });
    };
    next.knobPairs_ = has("knob_pairs");
    const size_t controls = static_cast<size_t>(next.knobCount_ + (next.knobPairs_ ? next.knobCount_ * (next.knobCount_ - 1) / 2 : 0));
    if (!next.size(next.control_.knobs, controls))
        return false;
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
        const auto& table = value["clip_table"];
        const bool tabulated = layer.clip && value.objVal.contains("clip_table");
        if (tabulated)
            layer.rows = 0;
        layer.rail = mode == "rail";
        // A gain cell plays after its sections, a delay tap's wet signal through them, if they have any.
        const bool cell = mode == "cell", tap = mode == "tap", sweep = mode == "sweep";
        layer.biquad = mode == "biquad" || layer.rail || ((cell || tap || sweep) && value["biquad_sections"].isArray());
        if ((!layer.fir && !layer.clip && !layer.biquad && !cell && !tap && !sweep) || !next.size(layer.taps, static_cast<size_t>(branches))
            || !next.size(layer.history, layer.fir ? size_t{maxKernel - 1} : 0)
            || !next.size(layer.controlMix, tabulated ? 1 + value.objVal.contains("bass_curve") : layer.clip ? static_cast<size_t>(layer.rows)
                                                                                                       : tap || cell || sweep ? layer.tap.row.size() : 0))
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
                || sets.arrVal.size() != size_t{1} << layer.kfirKnobCount || !next.size(layer.kfirTaps, sets.arrVal.size()))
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
        for (size_t output = 0; !tabulated && output < layer.controlMix.size(); ++output) {
            auto& row = layer.controlMix[output];
            if (!next.size(row, static_cast<size_t>(layer.columns)))
                return false;
            if (!mixes.isArray() || output >= mixes.arrVal.size() || !mixes[output].isArray())
                continue;
            for (size_t source = 0; source < row.size() && source < mixes[output].arrVal.size(); ++source)
                row[source] = number(mixes[output][source], 0.f);
        }

        const auto& sections = value["biquad_sections"];
        if (layer.biquad) {
            if (!sections.isArray() || sections.arrVal.empty() || !next.size(layer.biquads, sections.arrVal.size())
                || !next.size(layer.bands, sections.arrVal.size()))
                return false;
            layer.biquadCount = static_cast<int>(sections.arrVal.size());
            for (int section = 0; section < layer.biquadCount; ++section) {
                const auto& source = sections[static_cast<size_t>(section)];
                struct { double b0, b1, b2, a1, a2; } moved{source["b0"].asDouble(1.), source["b1"].asDouble(0.),
                    source["b2"].asDouble(0.), source["a1"].asDouble(0.), source["a2"].asDouble(0.)};
                if (rate != fittedRate)
                    moveBiquad(moved, rate);
                layer.biquads[static_cast<size_t>(section)].set(moved.b0, moved.b1, moved.b2, moved.a1, moved.a2);
                auto& band = layer.bands[static_cast<size_t>(section)];
                const auto type = source["type"].asString("");
                if (type != "low_cut" && type != "low_shelf" && type != "peak" && type != "high_shelf")
                    return false;
                band.type = type == "low_cut" ? Band::Type::lowCut : type == "low_shelf" ? Band::Type::lowShelf
                    : type == "high_shelf" ? Band::Type::highShelf : Band::Type::peak;
                band.hz = static_cast<decltype(band.hz)>(source["freq_hz"].asDouble(1000.));
                band.db = static_cast<decltype(band.db)>(source["gain_db"].asDouble(0.));
                band.q = static_cast<decltype(band.q)>(source["q"].asDouble(.707));
                band.lowest = static_cast<decltype(band.lowest)>(source["freq_min"].asDouble(20.));
                band.highest = static_cast<decltype(band.highest)>(source["freq_max"].asDouble(20000.));
                const size_t knobs = std::min(source["knob_gain_db"].arrVal.size(), static_cast<size_t>(Player::knobControls));
                for (size_t knob = 0; knob < knobs; ++knob)
                    band.moves |= number(source["knob_gain_db"][knob], 0.f) != 0.f || number(source["knob_octaves"][knob], 0.f) != 0.f;
                // A sized player keeps no knob columns for a section they do not move.
                if (!next.size(band.knobDb, band.moves ? std::min(knobs, controls) : 0) || !next.size(band.knobOctaves, band.moves ? std::min(knobs, controls) : 0))
                    return false;
                for (size_t knob = 0; knob < knobs && knob < band.knobDb.size(); ++knob) {
                    band.knobDb[knob] = number(source["knob_gain_db"][knob], 0.f);
                    band.knobOctaves[knob] = number(source["knob_octaves"][knob], 0.f);
                }
                layer.knobbed |= knobs > 0;
                if (const auto& points = source["table"]; points.isArray()) {
                    if constexpr (!Player::device)
                        return false;
                    auto& table = reinterpret_cast<LiteSpan<float, 5 * Player::maxCurvePoints>&>(band.knobOctaves);
                    band.type = Band::Type::table;
                    band.q = static_cast<float>(source["table_knob"].asInt(-1));
                    if (band.q < 0.f || band.q >= static_cast<float>(next.knobCount_) || points.arrVal.size() < 2 || !next.size(table, 5 * points.arrVal.size()))
                        return false;
                    for (size_t point = 0; point < points.arrVal.size(); ++point) {
                        for (size_t value = 0; value < 5; ++value)
                            table[5 * point + value] = number(points[point][value], 0.f);
                        table[5 * point] = static_cast<float>(std::tan(std::numbers::pi * std::min(static_cast<double>(table[5 * point]), .45 * rate) / rate));
                    }
                    layer.knobbed = true;
                }
            }
            if (const auto& moves = value["pole_eq"].arrVal; !moves.empty()) {
                if (layer.rail || moves.size() != 8 * sections.arrVal.size() || moves.size() > 4 * layer.folded.size())
                    return false;
                for (size_t j = 0; j < moves.size(); ++j)
                    layer.folded[j / 4][j % 4] = number(moves[j], 0.f);
                layer.reactive = next.reactive_ = true;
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
        if (tabulated) {
            layer.clipShape = number(value["clip_range"], 4.f);
            const int points = readNumbers(next, table, layer.controlMix[0]);
            if (!points || layer.fir || points - 1 > Player::Layer::tableLines || !(layer.clipShape > 0)
                || (value.objVal.contains("clip_range") && !value["clip_range"].isNumber()))
                return false;
            const float scale = static_cast<float>(points - 1) / (2.f * layer.clipShape);
            if (!(scale > 0) || !std::isfinite(scale)
                || !std::ranges::all_of(table.arrVal, [](const auto& v) { return v.isNumber() && std::isfinite(static_cast<float>(v.asDouble())); }))
                return false;
            if (layer.controlMix.size() > 1) {
                const auto& bend = value["bass_curve"];
                const int source = value["table_low_source"].asInt(-1);
                auto& row = layer.controlMix[1];
                if (bend.arrVal.size() != static_cast<size_t>(points) || source < 0 || source >= index
                    || next.layers_[static_cast<size_t>(source)].clip || !next.size(row, static_cast<size_t>(points) + 3))
                    return false;
                for (int point = 0; point < points; ++point)
                    row[static_cast<size_t>(point)] = number(bend[static_cast<size_t>(point)], 0.f);
                row[static_cast<size_t>(points)] = std::abs(number(value["bass_memory"], .98f));
                row[static_cast<size_t>(points) + 1] = number(value["table_low_bias"], 0.f);
                row[static_cast<size_t>(points) + 2] = number(value["table_low_drive"], 0.f);
                next.layers_[static_cast<size_t>(source)].bassTap = next.reactive_ = true;
            }
            layer.textureAmount = 0;
            layer.sag = layer.memory = layer.edge = false;
        }
        // A table clip's negative gate threshold scales its input envelope, which moves the reactive sections.
        layer.sagAmount = tabulated ? std::max(0.f, -layer.clipGateThreshold) : number(value["sag_amount"], 0.f);
        layer.sagDecay = number(value["sag_decay"], .988f);
        layer.hysteresis = number(value["hysteresis_amount"], 0.f);
        layer.edgeAmount = number(value["edge_texture_amount"], 0.f);
        layer.edgeGain = number(value["edge_texture_gain"], 4.f);
        if (!next.size(layer.knobLevelDb, std::min(value["knob_level_db"].arrVal.size(), controls)))
            return false;
        for (size_t knob = 0; knob < value["knob_level_db"].arrVal.size() && knob < layer.knobLevelDb.size(); ++knob)
            layer.knobLevelDb[knob] = number(value["knob_level_db"][knob], 0.f);
        if (cell) {
            layer.part = Player::Layer::Part::cell;
            layer.cell.change = number(value["drive_change"], 0.f), layer.cell.expand = number(value["expand"], 0.f);
        }
        if (sweep) {
            // stages: up to four of table (32 points), p, r, k, q; lfo_move: the cycle's move per unit of row 5.
            const auto &stages = value["stages"], &shape = value["lfo_shape"], &move = value["lfo_move"];
            if (stages.arrVal.size() > 4 || shape.arrVal.size() != 32 || !next.size(layer.kfirTaps, 7))
                return false;
            for (size_t point = 0; point < 32; ++point)
                layer.kfirTaps[0][point] = number(shape[point], 0.f), layer.kfirTaps[6][point] = number(move[point], 0.f);
            for (size_t stage = 0; stage < 4; ++stage) {
                const auto& one = stage < stages.arrVal.size() ? stages[stage] : value["none"];
                for (size_t point = 0; point < 32 && one["table"].arrVal.size() == 32; ++point)
                    layer.kfirTaps[1 + stage][point] = number(one["table"][point], 0.f);
                for (size_t term = 0; term < 4; ++term)
                    layer.kfirTaps[5][4 * term + stage] = number(one[std::array{"p", "r", "k", "q"}[term]], term == 0 ? 1.f : 0.f);
            }
            for (size_t term = 0; term < 3; ++term)
                layer.kfirTaps[5][24 + term] = number(value["high_pass"][term], term == 0 ? 1.f : 0.f);
            layer.controlMix[0][0] -= static_cast<float>(std::log2(rate));
            layer.part = Player::Layer::Part::sweep;
            layer.sweep.start = number(value["lfo_phase"], 0.f);
        }
        if (tap) {
            // control_mix rows (first column and knob columns): log2 Hz, centre and swing seconds, feedback, dry, wet.
            auto& line = reinterpret_cast<LiteSpan<float, 1 << 15>&>(layer.history);
            const int decimation = value["decimation"].asInt(1);
            const auto& shape = value["lfo_shape"];
            const auto& compander = value["compander"].arrVal;
            if (decimation < 1 || shape.arrVal.size() != 32 || !next.size(layer.kfirTaps, compander.empty() ? 1 : 2)
                || (!compander.empty() && compander.size() != 2)
                || !next.size(line, static_cast<size_t>(std::ceil(number(value["line_seconds"], 0.f) * rate / decimation) + 3) / 2))
                return false;
            for (size_t point = 0; point < 32; ++point)
                layer.kfirTaps[0][point] = number(shape[point], 0.f);
            // per stage k, e0, gamma, the detector's seconds (a mix at the compressor's line rate or the expander's
            // sample rate) and its gain on the line's 2^14 or the wet's 2^29
            for (size_t stage = 0; stage < compander.size(); ++stage) {
                for (size_t term = 0; term < 5; ++term)
                    layer.kfirTaps[1][5 * stage + term] = number(compander[stage][term], 0.f);
                layer.kfirTaps[1][5 * stage + 3] = static_cast<float>(-std::expm1(-(stage ? 1. : decimation) / (layer.kfirTaps[1][5 * stage + 3] * rate)));
                layer.kfirTaps[1][5 * stage + 4] *= stage ? 0x1p-29f : 0x1p-14f;
            }
            layer.controlMix[0][0] -= static_cast<float>(std::log2(rate));
            for (size_t row : {1, 2, 3, 5})
                for (auto& entry : layer.controlMix[row])
                    entry *= row < 3 ? static_cast<float>(rate) : 0x1p-29f;
            layer.part = Player::Layer::Part::tap;
            layer.tap.start = number(value["lfo_phase"], 0.f);
            layer.tap.decimation = static_cast<uint32_t>(decimation);
        }
        if (const auto& knobClip = value["knob_clip"]; knobClip.isObject()) {
            layer.clipKnob = knobClip["knob"].asInt(-1);
            if ((!layer.clip && !cell && !sweep) || layer.clipKnob < 0 || layer.clipKnob >= next.knobCount_ || knobClip["curve"].arrVal.size() != 3
                || !next.size(layer.clipCurves, 3))
                return false;
            for (size_t curve = 0; curve < 3; ++curve)
                if ((layer.clipPoints[curve] = readNumbers(next, knobClip["curve"][curve], layer.clipCurves[curve])) == 0)
                    return false;
            layer.knobbed = next.knobsMoved_ = true;
        }
        if (rate == fittedRate)
            continue;
        // A first difference stands for a slope, which a sample further apart sees larger.
        layer.overshootBeta *= static_cast<float>(rate / fittedRate);
        layer.edgeGain *= static_cast<float>(rate / fittedRate);
        layer.sagDecay = static_cast<float>(pole(layer.sagDecay, rate));
        layer.rate = static_cast<decltype(layer.rate)>(rate);
        for (auto& set : std::span(layer.kfirTaps).first(layer.kfirKnobCount > 0 ? size_t{1} << layer.kfirKnobCount : 0))
            resampleTaps(set, kernel, rate);
        for (auto& branch : std::span(layer.taps).first(static_cast<size_t>(branches)))
            layer.kernelSize = resampleTaps(branch, kernel, rate);
        if (layer.knobbed)
            layer.template follow<true>(next.control_.knobs, next.knobPositions_);
    }
    const int powerInput = root["power_input_knobs"].asInt(0);
    if (powerInput < 0 || powerInput > next.knobCount_
        || (powerInput > 0 && (count != 6 || !next.layers_[4].clip || next.layers_[4].clipKnob >= 0)))
        return false;
    next.powerInputKnobs_ = static_cast<int8_t>(powerInput);
    if (const auto& skip = root["skip"]; skip.isObject()) {
        next.skipKnob_ = skip["knob"].asInt(-1);
        next.skipSize_ = readNumbers(next, skip["taps"], next.skipTaps_);
        next.skipPoints_ = readNumbers(next, skip["gain_curve"], next.skipCurve_);
        if (next.skipKnob_ < 0 || next.skipKnob_ >= next.knobCount_ || next.skipSize_ == 0 || next.skipPoints_ == 0)
            return false;
        if (rate != fittedRate)
            next.skipSize_ = resampleTaps(next.skipTaps_, next.skipSize_, rate);
        next.knobsMoved_ = true;
    }
    if (const auto& level = root["level_curve"]; level.isObject()) {
        next.levelPoints_ = readNumbers(next, level["gain_db"], next.levelCurve_);
        next.levelLowDb_ = number(level["low_db"], 0.f);
        next.levelSpanDb_ = number(level["span_db"], 0.f);
        if (next.levelPoints_ < 2 || next.levelSpanDb_ <= 0.f)
            return false;
    }
    if (rate != fittedRate)
        for (auto* alpha : {&next.control_.lowAlpha, &next.control_.fastAlpha, &next.control_.slowAlpha, &next.control_.maxAlpha})
            *alpha = static_cast<float>(pole(*alpha, rate));
    if (rate > fittedRate) {
        // The fit knows nothing past its own Nyquist; its moved kernels mirror their passband up there, so an exact
        // preamp's tone near the host's Nyquist came out boosted.
        const double w = std::numbers::pi * fittedRate / rate, cw = std::cos(w), a0 = 1. + std::sin(w) / std::numbers::sqrt2;
        next.bandLimit_.set((1. - cw) / 2. / a0, (1. - cw) / a0, (1. - cw) / 2. / a0, -2. * cw / a0, (2. - a0) / a0);
        next.bandLimited_ = true;
    }
    next.loaded_ = true;
    return true;
}

} // namespace livewdf::gp50

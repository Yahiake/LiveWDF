#include "LiteAdapt.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <tuple>
#include <utility>

namespace livewdf {

LiteAdapt::LiteAdapt() {
    for (int n = 0; n < window; ++n)
        hann_[static_cast<size_t>(n)] = .5 - .5 * std::cos(2. * std::numbers::pi * n / window);
    // Third octaves from 200 Hz at the fit's 48 kHz, as FFT bins [first, end).
    for (int band = 0; band < bands; ++band) {
        const double centre = 200. * std::exp2(band / 3.), edge = std::exp2(1. / 6.);
        bins_[static_cast<size_t>(band)] = {static_cast<int>(std::ceil(centre / edge * window / 48000.)),
                                            static_cast<int>(std::ceil(centre * edge * window / 48000.))};
    }
}

void LiteAdapt::load(const SuperSimplePowerAmp* base) {
    lite_ = base != nullptr ? *base : SuperSimplePowerAmp{};
    lite_.reset();
    interrupt();
    fir_ = clip_ = -1;
    count_ = 0;
    const int last = lite_.layerCount_ - 1;
    if (last < 1)
        return;
    auto& fir = lite_.layers_[static_cast<size_t>(last - 1)];
    auto& clip = lite_.layers_[static_cast<size_t>(last)];
    if (!fir.fir || fir.clip || fir.biquad || !clip.clip || clip.fir || clip.biquad || clip.sag || clip.memory || clip.edge)
        return;
    fir_ = last - 1;
    clip_ = last;
    const auto add = [&](float& value, Kind kind, double lo = 0., double hi = 0.) {
        params_[static_cast<size_t>(count_++)] = {&value, kind, lo, hi};
    };
    for (int b = 0; b < fir.branches; ++b)
        for (int k = 0; k < fir.kernelSize; ++k)
            add(fir.taps[static_cast<size_t>(b)][static_cast<size_t>(k)], Kind::direct);
    for (int b = 0; b < fir.branches; ++b)
        add(fir.branchGain[static_cast<size_t>(b)], Kind::direct);
    // The fit's own parameterisation and ranges, so a fixed step means what it meant in the simulation.
    add(fir.outputGain, Kind::log, 1e-3, 1e3);
    add(clip.inputGain, Kind::log, .1, 64.);
    add(clip.overshootBeta, Kind::bounded, 0., 1.5);
    add(clip.clipGateThreshold, Kind::bounded, .1, 1.5);
    add(clip.clipGateSharpness, Kind::bounded, 1., 12.);
    add(clip.clipShape, Kind::bounded, .25, 8.);
    add(clip.textureAmount, Kind::bounded, 0., 2.);
    add(clip.postClipLowLeak, Kind::bounded, 0., .35);
    add(clip.outputGain, Kind::log, 1e-3, 1e3);
    add(clip.clipBias, Kind::tanh, 1.5);
    for (int row = 0; row < clip.rows; ++row)
        for (int column = 0; column < clip.columns; ++column)
            add(clip.controlMix[static_cast<size_t>(row)][static_cast<size_t>(column)], Kind::tanh, 2.);
    for (int i = 0; i < count_; ++i)
        base_[static_cast<size_t>(i)] = *params_[static_cast<size_t>(i)].value;
    restore();
}

void LiteAdapt::restore() noexcept {
    for (size_t i = 0; i < static_cast<size_t>(count_); ++i) {
        const auto& param = params_[i];
        const double value = *param.value = base_[i], share = std::clamp((value - param.lo) / (param.hi - param.lo), 1e-6, 1. - 1e-6);
        raw_[i] = param.kind == Kind::log ? std::log(value)
            : param.kind == Kind::bounded ? std::log(share / (1. - share))
            : param.kind == Kind::tanh ? std::atanh(std::clamp(value / param.lo, -.999999, .999999)) : value;
    }
    interrupt();
}

std::pair<double, double> LiteAdapt::valueAndSlope(const Param& param, double raw) noexcept {
    switch (param.kind) {
    case Kind::log: {
        const double lo = std::log(param.lo), hi = std::log(param.hi), value = std::exp(std::clamp(raw, lo, hi));
        return {value, raw >= lo && raw <= hi ? value : 0.};
    }
    case Kind::bounded: {
        const double share = 1. / (1. + std::exp(-raw));
        return {param.lo + (param.hi - param.lo) * share, (param.hi - param.lo) * share * (1. - share)};
    }
    case Kind::tanh: {
        const double t = std::tanh(raw);
        return {param.lo * t, param.lo * (1. - t * t)};
    }
    case Kind::direct:
        break;
    }
    return {raw, 1.};
}

void LiteAdapt::process(float* samples, int frames) noexcept {
    if (lite_.knobsMoved_)
        restore();
    for (int done = 0; done < frames;) {
        const int at = static_cast<int>(written_ & (ring - 1)), n = std::min(frames - done, ring - at);
        lite_.process(samples + done, n, fir_ >= 0 ? &history_[static_cast<size_t>(at)] : nullptr, fir_);
        done += n;
        written_ += n;
    }
    recorded_ = std::min(recorded_ + frames, ring);
}

void LiteAdapt::learn(const float* exact, int frames, bool alone) noexcept {
    const long long first = written_ - frames;
    for (int i = 0; i < frames; ++i)
        exact_[static_cast<size_t>((first + i) & (ring - 1))] = exact[i];
    exactRun_ = alone ? std::min(exactRun_ + frames, ring) : 0;
    for (long long end = (first / block + 1) * block; fir_ >= 0 && alone && end <= written_; end += block)
        if (exactRun_ - (written_ - end) >= window && recorded_ - (written_ - end) >= span) {
            pendingFrom_ = std::min(pendingFrom_, end);
            pendingTo_ = end;
        }
}

void LiteAdapt::adapt() noexcept {
    if (pendingFrom_ > pendingTo_)
        return;
    for (size_t k = 0; k < static_cast<size_t>(count_); ++k)
        kept_[k] = {raw_[k], *params_[k].value};
    for (long long end = pendingFrom_; end <= pendingTo_; end += block)
        step(end);
    pendingFrom_ = std::numeric_limits<long long>::max();
    pendingTo_ = 0;
    stepped_ = true;
}

void LiteAdapt::settle(bool alone) noexcept {
    if (std::exchange(stepped_, false) && !alone)
        for (size_t k = 0; k < static_cast<size_t>(count_); ++k)
            std::tie(raw_[k], *params_[k].value) = kept_[k];
}

void LiteAdapt::step(long long end) noexcept {
    const auto at = [&](int t) { return static_cast<size_t>((end - span + t) & (ring - 1)); };
    double sum = 0., squares = 0.;
    for (int t = warm; t < span; ++t) {
        sum += exact_[at(t)];
        squares += static_cast<double>(exact_[at(t)]) * exact_[at(t)];
    }
    if (std::sqrt(std::max(squares - sum * sum / window, 0.) / (window - 1)) + 1e-12 < std::pow(10., -55. / 20.))
        return;

    auto& fir = lite_.layers_[static_cast<size_t>(fir_)];
    auto& clip = lite_.layers_[static_cast<size_t>(clip_)];
    const int kernel = fir.kernelSize, rows = clip.rows, columns = clip.columns;
    for (int t = 0; t < span; ++t)
        input_[static_cast<size_t>(t + SuperSimplePowerAmp::maxKernel)] = history_[at(t)][0];
    // The control rows: the knobs' constant part, plus the three signal controls of each sample.
    std::array<double, 5> knobPart{};
    for (size_t row = 0; row < static_cast<size_t>(rows); ++row)
        for (size_t column = 3; column < static_cast<size_t>(columns); ++column)
            knobPart[row] += clip.controlMix[row][column] * lite_.control_.knobs[column - 3];
    for (int t = 0; t < span; ++t)
        for (size_t row = 0; row < 5; ++row) {
            auto& mixed = controls_[static_cast<size_t>(t)][row] = knobPart[row];
            for (size_t column = 0; column < 3 && row < static_cast<size_t>(rows); ++column)
                mixed += clip.controlMix[row][column] * history_[at(t)][column + 1];
        }
    const auto sigmoid = [](double z) { return 1. / (1. + std::exp(-z)); };
    const double gain = clip.inputGain, beta = clip.overshootBeta, threshold = clip.clipGateThreshold,
                 sharpness = clip.clipGateSharpness, shape = clip.clipShape, texture = clip.textureAmount,
                 leak = clip.postClipLowLeak, level = clip.outputGain, bias = clip.clipBias,
                 lowGain = lite_.control_.lowInputGain, lowAlpha = std::clamp(lite_.control_.lowAlpha, 0.f, .99995f),
                 restBias = std::sqrt(bias * bias + 1e-6), firLevel = fir.outputGain * fir.knobLevel;

    // The two layers from rest, as the clip kernel the fit differentiates runs them.
    float offset = 0.f;
    for (size_t b = 0; b < static_cast<size_t>(fir.branches); ++b)
        offset += fir.branchBias[b] * fir.branchGain[b] * static_cast<float>(firLevel);
    std::fill(firOut_.begin(), firOut_.end(), offset);
    for (size_t b = 0; b < static_cast<size_t>(fir.branches); ++b)
        for (int k = 0; k < kernel; ++k) {
            const float weight = fir.taps[b][static_cast<size_t>(k)] * fir.branchGain[b] * static_cast<float>(firLevel);
            const float* delayed = input_.data() + SuperSimplePowerAmp::maxKernel - k;
            for (size_t t = 0; t < span; ++t)
                firOut_[t] += weight * delayed[t];
        }
    double previous = 0., low = 0.;
    for (int t = 0; t < span; ++t) {
        const auto& c = controls_[static_cast<size_t>(t)];
        const double driven = firOut_[static_cast<size_t>(t)] * gain * std::max(1. + c[0], .25);
        const double spiked = driven + beta * std::max(1. + c[3], 0.) * (driven - previous);
        const double biased = spiked + bias + c[4], magnitude = std::sqrt(biased * biased + 1e-6);
        const double gate = sigmoid((magnitude - threshold * std::max(1. + c[1], .25)) * sharpness);
        const double hard = shape * std::max(1. + c[2] + texture * gate, .25);
        const double clipped = biased / (1. + hard * magnitude) - bias / (1. + hard * restBias);
        low = lowAlpha * low + (1. - lowAlpha) * (spiked - clipped) * lowGain;
        driven_[static_cast<size_t>(t)] = previous = driven;
        restore_[static_cast<size_t>(t)] = low;
        gate_[static_cast<size_t>(t)] = gate;
        if (t >= warm)
            pred_[static_cast<size_t>(t - warm)] = (clipped + leak * low) * level * lite_.gainScale_;
    }

    // Loss: third-octave log powers of hann windows, mean squared dB, plus 30 x the waveform error.
    for (size_t n = 0; n < window; ++n) {
        predSpectrum_[n] = static_cast<float>(pred_[n] * hann_[n]);
        exactSpectrum_[n] = static_cast<float>(exact_[at(warm + static_cast<int>(n))] * hann_[n]);
    }
    fft_.performRealOnlyForwardTransform(predSpectrum_.data());
    fft_.performRealOnlyForwardTransform(exactSpectrum_.data());
    const auto power = [](const auto& spectrum, int k) {
        return static_cast<double>(spectrum[static_cast<size_t>(2 * k)]) * spectrum[static_cast<size_t>(2 * k)]
            + static_cast<double>(spectrum[static_cast<size_t>(2 * k + 1)]) * spectrum[static_cast<size_t>(2 * k + 1)];
    };
    double floor = 0.;
    for (int k = 0; k <= window / 2; ++k)
        floor += 1e-6 * power(exactSpectrum_, k);
    std::array<double, bands> weight{};
    for (size_t band = 0; band < bands; ++band) {
        double predicted = floor, wanted = floor;
        for (int k = bins_[band].first; k < bins_[band].second; ++k) {
            predicted += power(predSpectrum_, k);
            wanted += power(exactSpectrum_, k);
        }
        weight[band] = 2. / bands * 10. / std::numbers::ln10 * (10. * std::log10(predicted / wanted)) / predicted;
    }
    // d loss / d pred = hann x the inverse transform of the weighted spectrum (JUCE's inverse divides by its size).
    std::fill(exactSpectrum_.begin(), exactSpectrum_.end(), 0.f);
    for (size_t band = 0; band < bands; ++band)
        for (auto k = static_cast<size_t>(bins_[band].first); k < static_cast<size_t>(bins_[band].second); ++k)
            for (size_t part = 2 * k; part < 2 * k + 2; ++part)
                exactSpectrum_[part] = static_cast<float>(weight[band] * predSpectrum_[part]);
    fft_.performRealOnlyInverseTransform(exactSpectrum_.data());
    for (size_t n = 0; n < window; ++n)
        pred_[n] = (hann_[n] * window * exactSpectrum_[n]
                    + 60. * (pred_[n] - exact_[at(warm + static_cast<int>(n))]) / std::max(squares, 1e-10)) * lite_.gainScale_;

    // Back through the clip (the fit's kernel, line for line) and the FIR. Before the window only the carried
    // state passes the gradient back, so it stops once that has died away.
    std::array<double, 9> clipGrad{};
    std::array<std::array<double, 4>, 5> rowGrad{};
    std::array<double, SuperSimplePowerAmp::maxKernel> delayed{};
    double carryLow = 0., carryDriven = 0., firSum = 0., firLevelGrad = 0., largest = 0.;
    for (int t = span - 1; t >= 0 && (t >= warm || std::abs(carryLow) + std::abs(carryDriven) > 1e-12 * largest); --t) {
        const auto i = static_cast<size_t>(t);
        const auto& c = controls_[i];
        const double driven = driven_[i], before = t > 0 ? driven_[i - 1] : 0., gate = gate_[i];
        const double overshoot = std::max(1. + c[3], 0.), boost = beta * overshoot;
        const double spiked = driven + boost * (driven - before);
        const double biased = spiked + bias + c[4], magnitude = std::sqrt(biased * biased + 1e-6);
        const double threshMod = 1. + c[1], thresh = threshold * std::max(threshMod, .25);
        const double hardMod = 1. + c[2] + texture * gate, hard = shape * std::max(hardMod, .25);
        const double den = 1. + hard * magnitude, den0 = 1. + hard * restBias, c1 = biased / den, c0 = bias / den0;
        const double out = t >= warm ? pred_[i - warm] : 0.;
        largest = std::max(largest, std::abs(out));
        clipGrad[7] += out * (c1 - c0 + leak * restore_[i]);
        double gClipped = out * level;
        const double gLow = gClipped * leak + carryLow;
        clipGrad[6] += gClipped * restore_[i];
        const double gU = gLow * (1. - lowAlpha);
        carryLow = lowAlpha * gLow;
        double gSpiked = gU * lowGain;
        gClipped -= gU * lowGain;
        double gBiased = gClipped / den;
        const double gDen = -gClipped * c1 / den, gDen0 = gClipped * c0 / den0;
        const double gHard = gDen * magnitude + gDen0 * restBias;
        double gMagnitude = gDen * hard;
        clipGrad[8] -= gClipped / den0 - gDen0 * hard * bias / restBias;
        clipGrad[4] += gHard * std::max(hardMod, .25);
        const double gHardMod = hardMod > .25 ? gHard * shape : 0.;
        clipGrad[5] += gHardMod * gate;
        const double gZ = gHardMod * texture * gate * (1. - gate);
        gMagnitude += gZ * sharpness;
        clipGrad[3] += gZ * (magnitude - thresh);
        const double gThresh = -gZ * sharpness;
        clipGrad[2] += gThresh * std::max(threshMod, .25);
        const double gThreshMod = threshMod > .25 ? gThresh * threshold : 0.;
        gBiased += gMagnitude * biased / magnitude;
        clipGrad[8] += gBiased;
        gSpiked += gBiased;
        const double gDriven = gSpiked * (1. + boost) + carryDriven;
        carryDriven = -boost * gSpiked;
        clipGrad[1] += gSpiked * (driven - before) * overshoot;
        const double gOvershootMod = 1. + c[3] > 0. ? gSpiked * (driven - before) * beta : 0.;
        const double drive = std::max(1. + c[0], .25);
        clipGrad[0] += gDriven * firOut_[i] * drive;
        const double gDriveMod = 1. + c[0] > .25 ? gDriven * firOut_[i] * gain : 0.;
        const std::array<double, 5> gRow{gDriveMod, gThreshMod, gHardMod, gOvershootMod, gBiased};
        for (size_t row = 0; row < 5; ++row) {
            for (size_t column = 0; column < 3; ++column)
                rowGrad[row][column] += gRow[row] * history_[at(t)][column + 1];
            rowGrad[row][3] += gRow[row];
        }
        const double gFir = gDriven * gain * drive;
        firLevelGrad += gFir * firOut_[i];
        firSum += gFir * firLevel;
        for (size_t k = 0; k < static_cast<size_t>(kernel); ++k)
            delayed[k] += gFir * firLevel * input_[i + SuperSimplePowerAmp::maxKernel - k];
    }
    const int taps = fir.branches * kernel, at0 = taps + fir.branches + 1;
    std::fill_n(grad_.begin(), count_, 0.);
    const auto g = [&](int index) -> double& { return grad_[static_cast<size_t>(index)]; };
    for (size_t b = 0; b < static_cast<size_t>(fir.branches); ++b) {
        g(taps + static_cast<int>(b)) += fir.branchBias[b] * firSum;
        for (size_t k = 0; k < static_cast<size_t>(kernel); ++k) {
            g(taps + static_cast<int>(b)) += fir.taps[b][k] * delayed[k];
            g(static_cast<int>(b * static_cast<size_t>(kernel) + k)) = fir.branchGain[b] * delayed[k];
        }
    }
    g(at0 - 1) = firLevelGrad;
    std::copy(clipGrad.begin(), clipGrad.end(), grad_.begin() + at0);
    for (int row = 0; row < rows; ++row)
        for (int column = 0; column < columns; ++column)
            g(at0 + 9 + row * columns + column) = column < 3 ? rowGrad[static_cast<size_t>(row)][static_cast<size_t>(column)]
                : rowGrad[static_cast<size_t>(row)][3] * lite_.control_.knobs[static_cast<size_t>(column - 3)];

    // One normalised step on the fit's raw parameters; a non-finite gradient is skipped, as in the simulation.
    double norm = 0.;
    for (int k = 0; k < count_; ++k) {
        g(k) *= valueAndSlope(params_[static_cast<size_t>(k)], raw_[static_cast<size_t>(k)]).second;
        norm += g(k) * g(k);
    }
    norm = std::sqrt(norm) + 1e-12;
    if (!std::isfinite(norm))
        return;
    for (size_t k = 0; k < static_cast<size_t>(count_); ++k) {
        raw_[k] -= 1e-2 * grad_[k] / norm;
        *params_[k].value = static_cast<float>(valueAndSlope(params_[k], raw_[k]).first);
    }
}

} // namespace livewdf

#include "LiteAdapt.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <numbers>
#include <span>
#include <string_view>
#include <utility>

namespace livewdf {
namespace {

constexpr std::array<std::pair<double, double>, 5> sectionRange{{{20., 120.}, {40., 1200.}, {150., 6000.}, {150., 20000.}, {150., 20000.}}};

std::pair<int, int> binsOf(double centre, int size, double rate) {
    const double edge = std::exp2(1. / 6.);
    return {static_cast<int>(std::ceil(centre / edge * size / rate)), static_cast<int>(std::ceil(centre * edge * size / rate))};
}

double sigmoid(double z) noexcept {
    return 1. / (1. + std::exp(-z));
}

// Inlined, MSVC 19.52 reads the last bin of frameLoss's band loop through a register it never set: a null read.
#if defined(_MSC_VER)
__declspec(noinline)
#endif
double power(std::span<const float> spectrum, int bin) noexcept {
    const auto at = static_cast<size_t>(2 * bin);
    return static_cast<double>(spectrum[at]) * spectrum[at] + static_cast<double>(spectrum[at + 1]) * spectrum[at + 1];
}

} // namespace

LiteAdapt::Layers LiteAdapt::fromEnvironment() noexcept {
    const char* value = std::getenv("LIVEWDF_ADAPT");
    const std::string_view chosen = value != nullptr ? value : "";
    return chosen == "off" ? Layers::none : chosen == "last" ? Layers::last : Layers::all;
}

int LiteAdapt::everyFromEnvironment() noexcept {
    const char* value = std::getenv("LIVEWDF_ADAPT_EVERY");
    return value != nullptr && std::atoi(value) > 0 ? std::atoi(value) : every;
}

LiteAdapt::LiteAdapt() {
    for (size_t n = 0; n < window; ++n)
        hann_[n] = .5 - .5 * std::cos(2. * std::numbers::pi * static_cast<double>(n) / window);
    for (size_t n = 0; n < frame; ++n)
        frameHann_[n] = .5 - .5 * std::cos(2. * std::numbers::pi * static_cast<double>(n) / frame);
}

LiteAdapt::~LiteAdapt() {
    worker_.takeBack();
    worker_.join();
}

void LiteAdapt::load(const SuperSimplePowerAmp* base, Layers layers) {
    if (std::exchange(busy_, false)) {
        worker_.takeBack();
        worker_.join();
    }
    static const Model none{};
    lite_ = base != nullptr ? *base : none;
    lite_.reset();
    played_ = lite_;
    interrupt();
    const double rate = lite_.layers_[0].rate;
    for (size_t band = 0; band < bands; ++band)
        bins_[band] = binsOf(200. * std::exp2(static_cast<double>(band) / 3.), window, rate);
    for (size_t band = 0; band < frameBands; ++band)
        frameBins_[band] = binsOf(315. * std::exp2(static_cast<double>(band) / 3.), frame, rate);
    all_ = layers == Layers::all;
    first_ = last_ = -1;
    count_ = 0;
    const int last = lite_.layerCount_ - 1;
    const auto kind = [&](int index) {
        const auto& layer = lite_.layers_[static_cast<size_t>(index)];
        if (layer.biquad && !layer.fir && !layer.clip && !layer.rail && layer.biquadCount == sections)
            return 'b';
        if (layer.clip && !layer.fir && !layer.biquad && !layer.sag && !layer.memory && !layer.edge && layer.clipKnee == 1.f)
            return 'c';
        // A knob FIR's taps are rebuilt from its corner sets at every knob move, so a profile that would adapt one plays as loaded.
        return layer.fir && !layer.clip && !layer.biquad && layer.kfirKnobCount == 0 ? 'f' : '\0';
    };
    if (layers == Layers::none || last < 1 || kind(last - 1) != 'f' || kind(last) != 'c')
        return;
    const int first = all_ ? 0 : last - 1;
    for (int index = first; index <= last; ++index)
        if (kind(index) == '\0')
            return;
    first_ = first;
    last_ = last;
    const auto enumerate = [&](Model& model, std::array<Param, maxParams>& into) {
        count_ = 0;
        const auto add = [&](float* single, double* wide, Kind how, double lo = 0., double hi = 0.) {
            into[static_cast<size_t>(count_++)] = {single, wide, how, lo, hi};
        };
        // The fit's own parameterisation and ranges, so a fixed step means what it meant in the simulation.
        auto& control = model.control_;
        if (all_) {
            add(&control.lowInputGain, nullptr, Kind::bounded, .25, 4.);
            add(&control.lowAlpha, nullptr, Kind::bounded, pole(.9, rate), pole(.9999, rate));
            add(&control.fastAlpha, nullptr, Kind::bounded, pole(.2, rate), pole(.99, rate));
            add(&control.slowAlpha, nullptr, Kind::bounded, pole(.9, rate), pole(.99995, rate));
        }
        for (int index = first; index <= last; ++index) {
            auto& layer = model.layers_[static_cast<size_t>(index)];
            offsets_[static_cast<size_t>(index)] = count_;
            if (kind(index) == 'b') {
                for (size_t s = 0; s < sections; ++s) {
                    auto& band = layer.bands[s];
                    add(nullptr, &band.hz, Kind::logBounded, sectionRange[s].first, sectionRange[s].second);
                    add(nullptr, &band.db, Kind::bounded, -18., 18.);
                    add(nullptr, &band.q, Kind::bounded, .3, 4.);
                }
                add(&layer.outputGain, nullptr, Kind::log, 1e-3, 1e3);
            } else if (kind(index) == 'f') {
                for (auto& taps : std::span(layer.taps).first(static_cast<size_t>(layer.branches)))
                    for (auto& tap : std::span(taps).first(static_cast<size_t>(layer.kernelSize)))
                        add(&tap, nullptr, Kind::direct);
                for (auto& gain : std::span(layer.branchGain).first(static_cast<size_t>(layer.branches)))
                    add(&gain, nullptr, Kind::direct);
                add(&layer.outputGain, nullptr, Kind::log, 1e-3, 1e3);
            } else {
                add(&layer.inputGain, nullptr, Kind::log, .1, 64.);
                add(&layer.overshootBeta, nullptr, Kind::bounded, 0., 1.5 * rate / fittedRate);
                add(&layer.clipGateThreshold, nullptr, Kind::bounded, .1, 1.5);
                add(&layer.clipGateSharpness, nullptr, Kind::bounded, 1., 12.);
                add(&layer.clipShape, nullptr, Kind::bounded, .25, 8.);
                add(&layer.textureAmount, nullptr, Kind::bounded, 0., 2.);
                add(&layer.postClipLowLeak, nullptr, Kind::bounded, 0., .35);
                add(&layer.outputGain, nullptr, Kind::log, 1e-3, 1e3);
                add(&layer.clipBias, nullptr, Kind::tanh, 1.5);
                for (auto& row : std::span(layer.controlMix).first(static_cast<size_t>(layer.rows)))
                    for (auto& mix : std::span(row).first(static_cast<size_t>(layer.columns)))
                        add(&mix, nullptr, Kind::tanh, 2.);
            }
        }
    };
    enumerate(lite_, params_);
    enumerate(played_, plays_);
    for (size_t i = 0; i < static_cast<size_t>(count_); ++i) {
        base_[i] = params_[i].get();
        baseRaw_[i] = toRaw(params_[i], base_[i]);
    }
    sectionsTo(lite_, baseSections_);
    restore();
}

void LiteAdapt::restore() noexcept {
    for (size_t i = 0; i < static_cast<size_t>(count_); ++i)
        plays_[i].set(base_[i]);
    sectionsFrom(played_, baseSections_);
    // The loaded sections are those of the knobs at load, so knobbed ones follow the knobs again.
    played_.knobsMoved_ |= all_;
    restored_ = true;
    interrupt();
}

void LiteAdapt::sectionsTo(const Model& model, Sections& kept) const noexcept {
    for (int index = std::max(first_, 0); index <= last_; ++index)
        if (model.layers_[static_cast<size_t>(index)].biquad)
            for (size_t s = 0; s < sections; ++s) {
                const auto& c = model.layers_[static_cast<size_t>(index)].biquads[s];
                kept[static_cast<size_t>(index)][s] = {c.b0, c.b1, c.b2, c.a1, c.a2};
            }
}

void LiteAdapt::sectionsFrom(Model& model, const Sections& kept) const noexcept {
    for (int index = std::max(first_, 0); index <= last_; ++index)
        if (model.layers_[static_cast<size_t>(index)].biquad)
            for (size_t s = 0; s < sections; ++s) {
                auto& c = model.layers_[static_cast<size_t>(index)].biquads[s];
                const auto& k = kept[static_cast<size_t>(index)][s];
                c.b0 = k[0];
                c.b1 = k[1];
                c.b2 = k[2];
                c.a1 = k[3];
                c.a2 = k[4];
            }
}

double LiteAdapt::toRaw(const Param& param, double value) noexcept {
    const auto logit = [](double share) {
        share = std::clamp(share, 1e-6, 1. - 1e-6);
        return std::log(share / (1. - share));
    };
    switch (param.kind) {
    case Kind::log:
        return std::log(value);
    case Kind::bounded:
        return logit((value - param.lo) / (param.hi - param.lo));
    case Kind::logBounded:
        return logit(std::log(std::clamp(value, param.lo, param.hi) / param.lo) / std::log(param.hi / param.lo));
    case Kind::tanh:
        return std::atanh(std::clamp(value / param.lo, -.999999, .999999));
    case Kind::direct:
        break;
    }
    return value;
}

std::pair<double, double> LiteAdapt::valueAndSlope(const Param& param, double raw) noexcept {
    switch (param.kind) {
    case Kind::log: {
        const double lo = std::log(param.lo), hi = std::log(param.hi), value = std::exp(std::clamp(raw, lo, hi));
        return {value, raw >= lo && raw <= hi ? value : 0.};
    }
    case Kind::bounded: {
        const double share = sigmoid(raw);
        return {param.lo + (param.hi - param.lo) * share, (param.hi - param.lo) * share * (1. - share)};
    }
    case Kind::logBounded: {
        const double share = sigmoid(raw), octaves = std::log(param.hi / param.lo), value = param.lo * std::exp(octaves * share);
        return {value, value * octaves * share * (1. - share)};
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
    if (played_.knobsMoved_)
        restore();
    for (int done = 0; done < frames;) {
        const int at = static_cast<int>(written_ & (ring - 1)), n = std::min(frames - done, block - at % block);
        if (at % block == 0 && first_ >= 0) {
            auto& start = starts_[static_cast<size_t>(at / block)];
            start.signals = {played_.control_.lowState, played_.control_.fastState, played_.control_.slowState};
            for (size_t index = 0; index < start.clips.size(); ++index)
                start.clips[index] = {played_.layers_[index].previous, played_.layers_[index].lowState};
        }
        played_.process(samples + done, n, first_ >= 0 ? &history_[static_cast<size_t>(at)] : nullptr, first_);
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
    for (long long end = (first / block + 1) * block; first_ >= 0 && alone && end <= written_; end += block)
        if (end / block % every_ == 0 && exactRun_ - (written_ - end) >= window && recorded_ - (written_ - end) >= span) {
            pendingFrom_ = std::min(pendingFrom_, end);
            pendingTo_ = end;
        }
}

void LiteAdapt::adapt(bool alone, bool offline) noexcept {
    if (busy_) {
        if (!worker_.finished())
            return;
        worker_.join();
        busy_ = false;
        finish(alone);
    }
    if (std::exchange(restored_, false)) {
        for (size_t k = 0; k < static_cast<size_t>(count_); ++k) {
            params_[k].set(base_[k]);
            raw_[k] = baseRaw_[k];
        }
        sectionsFrom(lite_, baseSections_);
        lite_.control_.knobs = played_.control_.knobs;
        lite_.knobPositions_ = played_.knobPositions_;
        for (int index = std::max(first_, 0); index <= last_; ++index)
            if (lite_.layers_[static_cast<size_t>(index)].knobbed)
                lite_.layers_[static_cast<size_t>(index)].follow(lite_.control_.knobs, lite_.knobPositions_);
    }
    // Only windows still whole in the ring, as a late worker leaves older ones behind.
    jobFrom_ = std::max(pendingFrom_, (written_ - (ring - span) + block - 1) / block * block);
    jobTo_ = pendingTo_;
    pendingFrom_ = std::numeric_limits<long long>::max();
    pendingTo_ = 0;
    if (!alone || jobFrom_ > jobTo_)
        return;
    for (size_t k = 0; k < static_cast<size_t>(count_); ++k) {
        keptRaw_[k] = raw_[k];
        kept_[k] = params_[k].get();
    }
    sectionsTo(lite_, keptSections_);
    jobHistory_ = history_;
    jobExact_ = exact_;
    jobStarts_ = starts_;
    if (offline) {
        run();
        finish(true);
    } else {
        busy_ = worker_.post(job_, false);
    }
}

void LiteAdapt::run() noexcept {
    for (long long end = jobFrom_; end <= jobTo_; end += block)
        if (end / block % every_ == 0)
            step(end);
}

void LiteAdapt::finish(bool keep) noexcept {
    if (keep && !restored_) {
        for (size_t k = 0; k < static_cast<size_t>(count_); ++k)
            plays_[k].set(params_[k].get());
        sectionsTo(lite_, keptSections_);
        sectionsFrom(played_, keptSections_);
        return;
    }
    for (size_t k = 0; k < static_cast<size_t>(count_); ++k) {
        raw_[k] = keptRaw_[k];
        params_[k].set(kept_[k]);
    }
    sectionsFrom(lite_, keptSections_);
}

void LiteAdapt::step(long long end) noexcept {
    const auto at = [&](int t) { return static_cast<size_t>((end - span + t) & (ring - 1)); };
    double sum = 0., squares = 0.;
    for (int t = warm; t < span; ++t) {
        target_[static_cast<size_t>(t - warm)] = jobExact_[at(t)];
        sum += jobExact_[at(t)];
        squares += static_cast<double>(jobExact_[at(t)]) * jobExact_[at(t)];
    }
    if (std::sqrt(std::max(squares - sum * sum / window, 0.) / (window - 1)) + 1e-12 < std::pow(10., -55. / 20.))
        return;

    begin_ = jobStarts_[static_cast<size_t>(((end - span) / block) & (ring / block - 1))];
    float* in = wave(first_);
    for (int t = -pad; t < span; ++t)
        in[t] = jobHistory_[at(t)][0];
    auto& control = lite_.control_;
    const std::array<double, 3> alpha{std::clamp(control.lowAlpha, 0.f, control.maxAlpha), std::clamp(control.fastAlpha, 0.f, control.maxAlpha),
                                      std::clamp(control.slowAlpha, 0.f, control.maxAlpha)};
    const auto drive = [&](size_t j, double x) { return j == 0 ? x * control.lowInputGain : std::sqrt(x * x + 1e-6); };
    for (size_t t = 0; t < span; ++t)
        for (size_t j = 0; j < 3; ++j)
            signals_[j][t] = all_ ? alpha[j] * (t > 0 ? signals_[j][t - 1] : begin_.signals[j]) + (1. - alpha[j]) * drive(j, in[t])
                                  : jobHistory_[at(static_cast<int>(t))][j + 1];
    for (int index = first_; index <= last_; ++index)
        forward(index);
    const float* out = wave(last_ + 1);
    std::fill_n(gradOut_.begin(), warm, 0.);
    for (size_t n = 0; n < window; ++n) {
        pred_[n] = out[warm + n] * static_cast<double>(lite_.gainScale_);
        gradOut_[warm + n] = 60. * (pred_[n] - target_[n]) / std::max(squares, 1e-10);
    }
    if (all_)
        frameLoss();
    else
        windowLoss();
    for (auto& g : gradOut_)
        g *= lite_.gainScale_;

    std::fill_n(grad_.begin(), count_, 0.);
    lowGrad_ = {};
    for (auto& g : signalGrad_)
        g.fill(0.);
    for (int index = last_; index >= first_; --index) {
        backward(index, index > first_);
        std::swap(gradOut_, gradIn_);
    }
    if (all_) {
        std::array<double, 3> u{}, alphaGrad{};
        double gainGrad = 0.;
        for (int t = span - 1; t >= 0; --t)
            for (size_t j = 0; j < 3; ++j) {
                const auto i = static_cast<size_t>(t);
                u[j] = signalGrad_[j][i] + alpha[j] * u[j];
                alphaGrad[j] += u[j] * ((t > 0 ? signals_[j][i - 1] : begin_.signals[j]) - drive(j, in[t]));
                if (j == 0)
                    gainGrad += u[j] * (1. - alpha[j]) * in[t];
            }
        grad_[0] = gainGrad + lowGrad_[0];
        grad_[1] = alphaGrad[0] + lowGrad_[1];
        grad_[2] = alphaGrad[1];
        grad_[3] = alphaGrad[2];
    }

    // One normalised step on the fit's raw parameters; a non-finite gradient is skipped, as in the simulation.
    double norm = 0.;
    for (size_t k = 0; k < static_cast<size_t>(count_); ++k) {
        grad_[k] *= valueAndSlope(params_[k], raw_[k]).second;
        norm += grad_[k] * grad_[k];
    }
    norm = std::sqrt(norm) + 1e-12;
    if (!std::isfinite(norm))
        return;
    // Back towards the loaded profile too, so a move no window keeps up halves in about 30 s and a long session cannot wander off.
    constexpr double pull = 1.2e-4;
    for (size_t k = 0; k < static_cast<size_t>(count_); ++k) {
        grad_[k] = raw_[k] - 1e-2 * grad_[k] / norm - every_ * pull * (raw_[k] - baseRaw_[k]);
        if (!std::isfinite(valueAndSlope(params_[k], grad_[k]).first))
            return;
    }
    for (size_t k = 0; k < static_cast<size_t>(count_); ++k) {
        raw_[k] = grad_[k];
        params_[k].set(valueAndSlope(params_[k], raw_[k]).first);
    }
    for (int index = first_; index <= last_; ++index)
        if (lite_.layers_[static_cast<size_t>(index)].biquad)
            lite_.layers_[static_cast<size_t>(index)].follow(control.knobs, lite_.knobPositions_);
}

// Third-octave log powers of the hann-windowed window, mean squared dB error. A band power's gradient is the
// inverse transform of its weighted spectrum times the window (JUCE's inverse divides by its size).
void LiteAdapt::windowLoss() noexcept {
    for (size_t n = 0; n < window; ++n) {
        predSpectrum_[n] = static_cast<float>(pred_[n] * hann_[n]);
        exactSpectrum_[n] = static_cast<float>(target_[n] * hann_[n]);
    }
    fft_.performRealOnlyForwardTransform(predSpectrum_.data());
    fft_.performRealOnlyForwardTransform(exactSpectrum_.data());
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
    exactSpectrum_.fill(0.f);
    for (size_t band = 0; band < bands; ++band)
        for (auto part = static_cast<size_t>(2 * bins_[band].first); part < static_cast<size_t>(2 * bins_[band].second); ++part)
            exactSpectrum_[part] = static_cast<float>(weight[band] * predSpectrum_[part]);
    fft_.performRealOnlyInverseTransform(exactSpectrum_.data());
    for (size_t n = 0; n < window; ++n)
        gradOut_[warm + n] += hann_[n] * window * exactSpectrum_[n];
}

void LiteAdapt::frameLoss() noexcept {
    constexpr size_t frames = (window - frame) / block + 1;
    std::array<std::array<double, frameBands>, frames> wanted{};
    double floor = 0.;
    for (size_t f = 0; f < frames; ++f) {
        for (size_t n = 0; n < frame; ++n)
            exactSpectrum_[n] = static_cast<float>(target_[f * block + n] * frameHann_[n]);
        frameFft_.performRealOnlyForwardTransform(exactSpectrum_.data());
        for (size_t band = 0; band < frameBands; ++band) {
            for (int k = frameBins_[band].first; k < frameBins_[band].second; ++k)
                wanted[f][band] += power(exactSpectrum_, k);
            floor += 1e-6 / frames * wanted[f][band];
        }
    }
    for (size_t f = 0; f < frames; ++f) {
        for (size_t n = 0; n < frame; ++n)
            predSpectrum_[n] = static_cast<float>(pred_[f * block + n] * frameHann_[n]);
        frameFft_.performRealOnlyForwardTransform(predSpectrum_.data());
        exactSpectrum_.fill(0.f);
        for (size_t band = 0; band < frameBands; ++band) {
            double predicted = floor;
            for (int k = frameBins_[band].first; k < frameBins_[band].second; ++k)
                predicted += power(predSpectrum_, k);
            const double weight = 2. / (frameBands * frames) * 10. / std::numbers::ln10
                * (10. * std::log10(predicted / (wanted[f][band] + floor))) / predicted;
            for (auto part = static_cast<size_t>(2 * frameBins_[band].first); part < static_cast<size_t>(2 * frameBins_[band].second); ++part)
                exactSpectrum_[part] = static_cast<float>(weight * predSpectrum_[part]);
        }
        frameFft_.performRealOnlyInverseTransform(exactSpectrum_.data());
        for (size_t n = 0; n < frame; ++n)
            gradOut_[warm + f * block + n] += frameHann_[n] * frame * exactSpectrum_[n];
    }
}

void LiteAdapt::forward(int index) noexcept {
    const auto& layer = lite_.layers_[static_cast<size_t>(index)];
    const float* in = wave(index);
    float* out = wave(index + 1);
    if (layer.fir) {
        const float level = layer.outputGain * layer.knobLevel;
        float offset = 0.f;
        for (size_t b = 0; b < static_cast<size_t>(layer.branches); ++b)
            offset += layer.branchBias[b] * layer.branchGain[b] * level;
        std::fill_n(out, span, offset);
        for (size_t b = 0; b < static_cast<size_t>(layer.branches); ++b)
            for (int k = 0; k < layer.kernelSize; ++k) {
                const float weight = layer.taps[b][static_cast<size_t>(k)] * layer.branchGain[b] * level;
                for (int t = 0; t < span; ++t)
                    out[t] += weight * in[t - k];
            }
        return;
    }
    if (layer.biquad) {
        std::copy_n(in, span, sectionWaves_[0].begin());
        for (size_t s = 0; s < sections; ++s) {
            const auto& c = layer.biquads[s];
            double x1 = 0., x2 = 0., y1 = 0., y2 = 0.;
            for (size_t t = 0; t < span; ++t) {
                const double x = sectionWaves_[s][t], y = c.b0 * x + c.b1 * x1 + c.b2 * x2 - c.a1 * y1 - c.a2 * y2;
                x2 = std::exchange(x1, x);
                y2 = std::exchange(y1, y);
                sectionWaves_[s + 1][t] = static_cast<float>(y);
            }
        }
        for (size_t t = 0; t < span; ++t)
            out[t] = sectionWaves_[sections][t] * layer.outputGain * layer.knobLevel;
        return;
    }
    const auto& control = lite_.control_;
    std::array<double, 5> knobPart{};
    for (size_t row = 0; row < static_cast<size_t>(layer.rows); ++row)
        for (size_t column = 3; column < static_cast<size_t>(layer.columns); ++column)
            knobPart[row] += layer.controlMix[row][column] * control.knobs[column - 3];
    const double gain = layer.inputGain, beta = layer.overshootBeta, threshold = layer.clipGateThreshold,
                 sharpness = layer.clipGateSharpness, shape = layer.clipShape, texture = layer.textureAmount,
                 leak = layer.postClipLowLeak, bias = layer.clipBias, lowGain = control.lowInputGain,
                 lowAlpha = std::clamp(control.lowAlpha, 0.f, control.maxAlpha), restBias = std::sqrt(bias * bias + 1e-6);
    double previous = begin_.clips[static_cast<size_t>(index)][0], low = begin_.clips[static_cast<size_t>(index)][1];
    for (size_t t = 0; t < span; ++t) {
        auto& c = controls_[t];
        for (size_t row = 0; row < 5; ++row) {
            c[row] = knobPart[row];
            for (size_t column = 0; column < 3 && row < static_cast<size_t>(layer.rows); ++column)
                c[row] += layer.controlMix[row][column] * signals_[column][t];
        }
        const double driven = in[t] * gain * std::max(1. + c[0], .25);
        const double spiked = driven + beta * std::max(1. + c[3], 0.) * (driven - previous);
        const double biased = spiked + bias + c[4], magnitude = std::sqrt(biased * biased + 1e-6);
        const double gate = sigmoid((magnitude - threshold * std::max(1. + c[1], .25)) * sharpness);
        const double hard = shape * std::max(1. + c[2] + texture * gate, .25);
        const double clipped = biased / (1. + hard * magnitude) - bias / (1. + hard * restBias);
        low = lowAlpha * low + (1. - lowAlpha) * (spiked - clipped) * lowGain;
        driven_[t] = previous = driven;
        restore_[t] = low;
        gate_[t] = gate;
        out[t] = static_cast<float>((clipped + leak * low) * layer.outputGain);
    }
}

void LiteAdapt::backward(int index, bool input) noexcept {
    auto& layer = lite_.layers_[static_cast<size_t>(index)];
    const int at = offsets_[static_cast<size_t>(index)];
    const auto g = [&](int offset) -> double& { return grad_[static_cast<size_t>(at + offset)]; };
    const float* in = wave(index);
    const float* out = wave(index + 1);
    gradIn_.fill(0.);
    if (layer.fir) {
        const int kernel = layer.kernelSize, taps = layer.branches * kernel;
        const double level = layer.outputGain * layer.knobLevel;
        std::array<double, Model::maxKernel> delayed{};
        double sum = 0., levelGrad = 0.;
        for (int t = 0; t < span; ++t) {
            const double grad = gradOut_[static_cast<size_t>(t)];
            levelGrad += grad * out[t];
            sum += grad * level;
            for (int k = 0; k < kernel; ++k)
                delayed[static_cast<size_t>(k)] += grad * level * in[t - k];
        }
        g(taps + layer.branches) = levelGrad / layer.outputGain;
        for (int b = 0; b < layer.branches; ++b) {
            const auto branch = static_cast<size_t>(b);
            g(taps + b) = layer.branchBias[branch] * sum;
            for (int k = 0; k < kernel; ++k) {
                g(taps + b) += layer.taps[branch][static_cast<size_t>(k)] * delayed[static_cast<size_t>(k)];
                g(b * kernel + k) = layer.branchGain[branch] * delayed[static_cast<size_t>(k)];
            }
        }
        for (int k = 0; input && k < kernel; ++k) {
            double weight = 0.;
            for (size_t b = 0; b < static_cast<size_t>(layer.branches); ++b)
                weight += layer.taps[b][static_cast<size_t>(k)] * layer.branchGain[b] * level;
            for (int t = 0; t + k < span; ++t)
                gradIn_[static_cast<size_t>(t)] += weight * gradOut_[static_cast<size_t>(t + k)];
        }
        return;
    }
    if (index != last_)
        forward(index);
    if (layer.biquad) {
        // The fit's iir2 adjoint per section, last first; the coefficients' slopes by central differences of the
        // runtime's own section formula, so knob moves and range clamps count as they play.
        const double level = layer.outputGain * layer.knobLevel;
        double levelGrad = 0.;
        for (size_t t = 0; t < span; ++t) {
            levelGrad += gradOut_[t] * out[t];
            scratch_[t] = gradOut_[t] * level;
        }
        g(3 * sections) = levelGrad / layer.outputGain;
        const auto played = layer.biquads;
        const float knobLevel = layer.knobLevel;
        for (int s = sections - 1; s >= 0; --s) {
            const auto& c = layer.biquads[static_cast<size_t>(s)];
            const auto& x = sectionWaves_[static_cast<size_t>(s)];
            const auto& y = sectionWaves_[static_cast<size_t>(s + 1)];
            double u1 = 0., u2 = 0.;
            std::array<double, 5> slope{};
            for (int t = span - 1; t >= 0; --t) {
                const auto i = static_cast<size_t>(t);
                const double u = scratch_[i] - c.a1 * u1 - c.a2 * u2;
                gradIn_[i] = c.b0 * u + c.b1 * u1 + c.b2 * u2;
                slope[0] += u * x[i];
                if (t >= 1) {
                    slope[1] += u * x[i - 1];
                    slope[3] -= u * y[i - 1];
                }
                if (t >= 2) {
                    slope[2] += u * x[i - 2];
                    slope[4] -= u * y[i - 2];
                }
                u2 = std::exchange(u1, u);
            }
            std::copy(gradIn_.begin(), gradIn_.end(), scratch_.begin());
            for (int p = 0; p < 3; ++p) {
                double& value = *params_[static_cast<size_t>(at + 3 * s + p)].wide;
                const double held = value, h = 1e-6 * std::max(std::abs(held), 1.);
                std::array<std::array<double, 5>, 2> moved{};
                for (size_t side = 0; side < 2; ++side) {
                    value = held + (side == 0 ? h : -h);
                    layer.follow(lite_.control_.knobs, lite_.knobPositions_);
                    const auto& m = layer.biquads[static_cast<size_t>(s)];
                    moved[side] = {m.b0, m.b1, m.b2, m.a1, m.a2};
                }
                value = held;
                for (size_t j = 0; j < 5; ++j)
                    g(3 * s + p) += slope[j] * (moved[0][j] - moved[1][j]) / (2. * h);
            }
            layer.biquads = played;
            layer.knobLevel = knobLevel;
        }
        if (!input)
            gradIn_.fill(0.);
        return;
    }

    // The clip's backward, the fit's kernel line for line. Before the window only the carried state passes the
    // gradient back, so it stops once that and the gradient from later layers have died away.
    const auto& control = lite_.control_;
    const double gain = layer.inputGain, beta = layer.overshootBeta, threshold = layer.clipGateThreshold,
                 sharpness = layer.clipGateSharpness, shape = layer.clipShape, texture = layer.textureAmount,
                 leak = layer.postClipLowLeak, level = layer.outputGain, bias = layer.clipBias, lowGain = control.lowInputGain,
                 lowAlpha = std::clamp(control.lowAlpha, 0.f, control.maxAlpha), restBias = std::sqrt(bias * bias + 1e-6);
    std::array<std::array<double, 4>, 5> rowGrad{};
    double carryLow = 0., carryDriven = 0., largest = 0.;
    for (int t = span - 1; t >= 0; --t) {
        const auto i = static_cast<size_t>(t);
        const double grad = gradOut_[i];
        largest = std::max(largest, std::abs(grad));
        if (t < warm && std::abs(carryLow) + std::abs(carryDriven) + std::abs(grad) <= 1e-12 * largest)
            break;
        const auto& c = controls_[i];
        const double driven = driven_[i], before = t > 0 ? driven_[i - 1] : begin_.clips[static_cast<size_t>(index)][0], gate = gate_[i];
        const double overshoot = std::max(1. + c[3], 0.), boost = beta * overshoot;
        const double spiked = driven + boost * (driven - before);
        const double biased = spiked + bias + c[4], magnitude = std::sqrt(biased * biased + 1e-6);
        const double threshMod = 1. + c[1], thresh = threshold * std::max(threshMod, .25);
        const double hardMod = 1. + c[2] + texture * gate, hard = shape * std::max(hardMod, .25);
        const double den = 1. + hard * magnitude, den0 = 1. + hard * restBias, c1 = biased / den, c0 = bias / den0;
        g(7) += grad * (c1 - c0 + leak * restore_[i]);
        double gClipped = grad * level;
        const double gLow = gClipped * leak + carryLow;
        g(6) += gClipped * restore_[i];
        const double gU = gLow * (1. - lowAlpha);
        carryLow = lowAlpha * gLow;
        if (all_) {
            lowGrad_[0] += gU * (spiked - c1 + c0);
            lowGrad_[1] += gLow * ((t > 0 ? restore_[i - 1] : begin_.clips[static_cast<size_t>(index)][1]) - (spiked - c1 + c0) * lowGain);
        }
        double gSpiked = gU * lowGain;
        gClipped -= gU * lowGain;
        double gBiased = gClipped / den;
        const double gDen = -gClipped * c1 / den, gDen0 = gClipped * c0 / den0;
        const double gHard = gDen * magnitude + gDen0 * restBias;
        double gMagnitude = gDen * hard;
        g(8) -= gClipped / den0 - gDen0 * hard * bias / restBias;
        g(4) += gHard * std::max(hardMod, .25);
        const double gHardMod = hardMod > .25 ? gHard * shape : 0.;
        g(5) += gHardMod * gate;
        const double gZ = gHardMod * texture * gate * (1. - gate);
        gMagnitude += gZ * sharpness;
        g(3) += gZ * (magnitude - thresh);
        const double gThresh = -gZ * sharpness;
        g(2) += gThresh * std::max(threshMod, .25);
        const double gThreshMod = threshMod > .25 ? gThresh * threshold : 0.;
        gBiased += gMagnitude * biased / magnitude;
        g(8) += gBiased;
        gSpiked += gBiased;
        const double gDriven = gSpiked * (1. + boost) + carryDriven;
        carryDriven = -boost * gSpiked;
        g(1) += gSpiked * (driven - before) * overshoot;
        const double gOvershootMod = 1. + c[3] > 0. ? gSpiked * (driven - before) * beta : 0.;
        const double drive = std::max(1. + c[0], .25);
        g(0) += gDriven * in[t] * drive;
        const double gDriveMod = 1. + c[0] > .25 ? gDriven * in[t] * gain : 0.;
        const std::array<double, 5> gRow{gDriveMod, gThreshMod, gHardMod, gOvershootMod, gBiased};
        for (size_t row = 0; row < static_cast<size_t>(layer.rows); ++row) {
            for (size_t column = 0; column < 3; ++column) {
                rowGrad[row][column] += gRow[row] * signals_[column][i];
                signalGrad_[column][i] += gRow[row] * layer.controlMix[row][column];
            }
            rowGrad[row][3] += gRow[row];
        }
        gradIn_[i] = gDriven * gain * drive;
    }
    for (int row = 0; row < layer.rows; ++row)
        for (int column = 0; column < layer.columns; ++column)
            g(9 + row * layer.columns + column) = column < 3 ? rowGrad[static_cast<size_t>(row)][static_cast<size_t>(column)]
                : rowGrad[static_cast<size_t>(row)][3] * control.knobs[static_cast<size_t>(column - 3)];
}

} // namespace livewdf

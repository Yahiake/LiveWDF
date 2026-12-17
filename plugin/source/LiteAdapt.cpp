#include "LiteAdapt.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <span>
#include <utility>

namespace livewdf {
namespace {

// The fit's frequency range per section of a five-section layer whose profile predates freq_min and freq_max.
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

LiteAdapt::LiteAdapt() {
    for (size_t n = 0; n < frame; ++n)
        frameHann_[n] = .5 - .5 * std::cos(2. * std::numbers::pi * static_cast<double>(n) / frame);
}

LiteAdapt::~LiteAdapt() {
    if (worker_ != nullptr)
        worker_->remove(*this);
}

AdaptWorker::~AdaptWorker() {
    {
        const std::lock_guard lock(mutex_);
        stopping_ = true;
    }
    wake_.notify_one();
    if (thread_.joinable())
        thread_.join();
}

void AdaptWorker::add(LiteAdapt& adapt) {
    {
        const std::lock_guard lock(mutex_);
        adapts_.push_back(&adapt);
        adapt.worker_ = this;
        if (!thread_.joinable())
            thread_ = std::thread([this] { loop(); });
    }
    wake_.notify_one();
}

// Waits for the copy's step when it runs one.
void AdaptWorker::remove(LiteAdapt& adapt) {
    const std::lock_guard lock(mutex_);
    std::erase(adapts_, &adapt);
    adapt.worker_ = nullptr;
}

void AdaptWorker::run(std::function<void()> job) {
    {
        const std::lock_guard lock(mutex_);
        jobs_.push_back(std::move(job));
        if (!thread_.joinable())
            thread_ = std::thread([this] { loop(); });
    }
    wake_.notify_one();
}

void AdaptWorker::loop() {
    constexpr double share = .04;
    constexpr int turns = 4;
    const auto rank = [](const LiteAdapt& adapt) {
        return adapt.passed_ >= turns ? std::numeric_limits<float>::max() : adapt.rank_.load(std::memory_order_relaxed);
    };
    std::unique_lock lock(mutex_);
    while (!stopping_) {
        if (!jobs_.empty()) {
            auto job = std::move(jobs_.front());
            jobs_.erase(jobs_.begin());
            lock.unlock();
            job();
            lock.lock();
            continue;
        }
        LiteAdapt* next = nullptr;
        for (auto* adapt : adapts_)
            if (adapt->state_.load(std::memory_order_relaxed) == LiteAdapt::posted && (next == nullptr || rank(*adapt) > rank(*next)))
                next = adapt;
        int posted = LiteAdapt::posted;
        if (next == nullptr || !next->state_.compare_exchange_strong(posted, LiteAdapt::stepping, std::memory_order_acquire)) {
            // Polled: the audio thread posts without a call that could block it.
            wake_.wait_for(lock, std::chrono::milliseconds(2), [&] { return stopping_; });
            continue;
        }
        for (auto* adapt : adapts_)
            adapt->passed_ = adapt == next ? 0 : adapt->passed_ + (adapt->state_.load(std::memory_order_relaxed) == LiteAdapt::posted);
        const auto began = std::chrono::steady_clock::now();
        next->step();
        next->state_.store(LiteAdapt::stepped, std::memory_order_release);
        const auto end = std::chrono::steady_clock::now();
        wake_.wait_until(lock, end + std::chrono::duration_cast<std::chrono::steady_clock::duration>((end - began) * (1. / share - 1.)),
                         [&] { return stopping_; });
    }
}

char LiteAdapt::kind(const Model& model, int index) noexcept {
    const auto& layer = model.layers_[static_cast<size_t>(index)];
    if (layer.rail || layer.rect)
        return '\0';
    if (layer.biquad && !layer.fir && !layer.clip)
        return layer.biquadCount <= sections ? 'b' : '\0';
    if (layer.fir && !layer.clip && !layer.biquad)
        return 'f';
    if (!layer.clip || layer.fir || layer.biquad)
        return '\0';
    if (layer.clipTableSize > 0)
        return layer.sagDepth == 0.f ? 't' : '\0';
    return !layer.sag && !layer.memory && !layer.edge && layer.clipKnee == 1.f ? 'c' : '\0';
}

// The fit's own parameterisation and ranges, so a fixed step means what it meant in the simulation; none when a layer cannot step.
int LiteAdapt::enumerate(Model& model, std::array<Param, maxParams>& into, std::array<int, Model::maxLayers>& offsets) noexcept {
    const double rate = model.layers_[0].rate;
    for (int index = 0; index < std::max(model.layerCount_, 1); ++index)
        if (kind(model, index) == '\0')
            return 0;
    int count = 0;
    const auto add = [&](float* single, double* wide, Kind how, double lo = 0., double hi = 0.) {
        into[static_cast<size_t>(count++)] = {single, wide, how, lo, hi};
    };
    auto& control = model.control_;
    add(&control.lowInputGain, nullptr, Kind::bounded, .25, 4.);
    add(&control.lowAlpha, nullptr, Kind::bounded, pole(.9, rate), pole(.9999, rate));
    add(&control.fastAlpha, nullptr, Kind::bounded, pole(.2, rate), pole(.99, rate));
    add(&control.slowAlpha, nullptr, Kind::bounded, pole(.9, rate), pole(.99995, rate));
    for (int index = 0; index < model.layerCount_; ++index) {
        auto& layer = model.layers_[static_cast<size_t>(index)];
        offsets[static_cast<size_t>(index)] = count;
        if (kind(model, index) == 'b') {
            for (size_t s = 0; s < static_cast<size_t>(layer.biquadCount); ++s) {
                auto& band = layer.bands[s];
                const bool unranged = layer.biquadCount == sections && band.lowest == 20. && band.highest == 20000.;
                add(nullptr, &band.hz, Kind::logBounded, unranged ? sectionRange[s].first : band.lowest,
                    unranged ? sectionRange[s].second : band.highest);
                add(nullptr, &band.db, Kind::bounded, -18., 18.);
                add(nullptr, &band.q, Kind::bounded, .3, 4.);
            }
            add(&layer.outputGain, nullptr, Kind::log, 1e-3, 1e3);
        } else if (kind(model, index) == 'f') {
            for (auto& taps : std::span(layer.taps).first(static_cast<size_t>(layer.branches)))
                for (auto& tap : std::span(taps).first(static_cast<size_t>(layer.kernelSize)))
                    add(&tap, nullptr, Kind::direct);
            for (auto& gain : std::span(layer.branchGain).first(static_cast<size_t>(layer.branches)))
                add(&gain, nullptr, Kind::direct);
            add(&layer.outputGain, nullptr, Kind::log, 1e-3, 1e3);
        } else if (kind(model, index) == 't') {
            for (auto& knot : std::span(layer.clipTable).first(static_cast<size_t>(layer.clipTableSize)))
                add(&knot, nullptr, Kind::direct);
            add(&layer.inputGain, nullptr, Kind::log, 1e-3, 1e3);
            add(&layer.clipBias, nullptr, Kind::direct);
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
    return count;
}

void LiteAdapt::load(const SuperSimplePowerAmp* base, Layers layers) {
    if (worker_ != nullptr)
        worker_->remove(*this);
    state_.store(idle, std::memory_order_relaxed);
    static const Model none{};
    lite_ = base != nullptr ? *base : none;
    lite_.reset();
    played_ = lite_;
    interrupt();
    const double rate = lite_.layers_[0].rate;
    for (size_t band = 0; band < frameBands; ++band)
        frameBins_[band] = binsOf(315. * std::exp2(static_cast<double>(band) / 3.), frame, rate);
    first_ = last_ = -1;
    count_ = 0;
    if (layers == Layers::none || enumerate(lite_, params_, offsets_) == 0)
        return;
    first_ = 0;
    last_ = lite_.layerCount_ - 1;
    count_ = enumerate(played_, plays_, offsets_);
    for (size_t i = 0; i < static_cast<size_t>(count_); ++i)
        base_[i] = params_[i].get();
    sectionsTo(lite_, baseSections_);
    restore();
}

void LiteAdapt::restore() noexcept {
    for (size_t i = 0; i < static_cast<size_t>(count_); ++i)
        plays_[i].set(base_[i]);
    sectionsFrom(played_, baseSections_);
    // The loaded sections are those of the knobs at load, so knobbed ones follow the knobs again.
    played_.knobsMoved_ = true;
    restored_ = fast_ = true;
    smoothed_ = settled_ = lowest_ = -1.;
    interrupt();
}

std::vector<double> LiteAdapt::tune(const float* input, const float* exact, int length, int pieces, int steps) noexcept {
    std::array<float, window> block{};
    const int train = std::max(pieces - 2, 1);
    std::vector<double> best;
    double lowest = std::numeric_limits<double>::infinity();
    // The best values seen, step 0 included, by the steps' own loss on the pieces they do not train on.
    const auto keepBest = [&] {
        auto probe = std::make_unique<Model>(played_);
        double loss = 0.;
        for (int piece = train; piece < pieces; ++piece) {
            probe->reset();
            for (int at = 0; at + window <= length; at += window) {
                const auto from = static_cast<size_t>(piece) * static_cast<size_t>(length) + static_cast<size_t>(at);
                std::copy_n(input + from, window, block.data());
                probe->process(block.data(), window);
                double sum = 0., squares = 0., error = 0.;
                for (size_t n = 0; n < window; ++n) {
                    pred_[n] = block[n];
                    target_[n] = exact[from + n];
                    sum += target_[n], squares += target_[n] * target_[n], error += (pred_[n] - target_[n]) * (pred_[n] - target_[n]);
                }
                if (at >= length / 2 && std::sqrt(std::max(squares - sum * sum / window, 0.) / (window - 1)) >= std::pow(10., -55. / 20.))
                    loss += frameLoss() + 30. * error / squares;
            }
        }
        if (loss < lowest)
            lowest = loss, best = values();
    };
    for (int piece = 0, windows = 0, scored = -1; first_ >= 0 && windows < 4 * steps + 1; piece = (piece + 1) % train) {
        played_.reset();
        for (int at = 0; at + window <= length; at += window, ++windows) {
            adapt(true, true);
            if (steps_ >= steps) {
                keepBest();
                return best;
            }
            const auto from = static_cast<size_t>(piece) * static_cast<size_t>(length) + static_cast<size_t>(at);
            std::copy_n(input + from, window, block.data());
            process(block.data(), window);
            if (std::exchange(scored, steps_) != steps_)
                keepBest();
            fast_ = true;  // every window steps: one tuning, not a copy settling in
            learn(exact + from, window, at >= length / 2);
        }
    }
    return best;
}

// After the parameters, every corner of each knob FIR moved by what its taps moved from their mix at the knobs, so the tune stays
// at any knob: the corner weights add up to one.
std::vector<double> LiteAdapt::values() const {
    std::vector<double> values;
    if (count_ == 0)
        return values;
    for (const auto& param : std::span(plays_).first(static_cast<size_t>(count_)))
        values.push_back(param.get());
    for (const auto& layer : std::span(played_.layers_).first(static_cast<size_t>(std::max(played_.layerCount_, 0)))) {
        const int corners = layer.kfirKnobCount > 0 ? 1 << layer.kfirKnobCount : 0;
        const auto weight = [&](int corner) {
            return lite::cornerWeight(corner, layer.kfirKnobCount,
                                      [&](int k) { return played_.knobPositions_[static_cast<size_t>(layer.kfirKnobs[static_cast<size_t>(k)])]; });
        };
        for (size_t tap = 0; tap < static_cast<size_t>(layer.kernelSize) && corners > 0; ++tap) {
            double mixed = 0.;
            for (int corner = 0; corner < corners; ++corner)
                mixed += weight(corner) * layer.kfirTaps[static_cast<size_t>(corner)][tap];
            for (int corner = 0; corner < corners; ++corner)
                values.push_back(layer.kfirTaps[static_cast<size_t>(corner)][tap] + layer.taps[0][tap] - mixed);
        }
    }
    return values;
}

bool LiteAdapt::apply(Model& model, const std::vector<double>& values) {
    auto params = std::make_unique<std::array<Param, maxParams>>();
    std::array<int, Model::maxLayers> offsets{};
    const auto layers = std::span(model.layers_).first(static_cast<size_t>(std::max(model.layerCount_, 0)));
    auto k = static_cast<size_t>(enumerate(model, *params, offsets));
    size_t corners = 0;
    for (const auto& layer : layers)
        corners += layer.kfirKnobCount > 0 ? (size_t{1} << layer.kfirKnobCount) * static_cast<size_t>(layer.kernelSize) : 0;
    if (k == 0 || k + corners != values.size())
        return false;
    for (size_t i = 0; i < k; ++i)
        (*params)[i].set(values[i]);
    for (auto& layer : layers) {
        for (size_t tap = 0; layer.kfirKnobCount > 0 && tap < static_cast<size_t>(layer.kernelSize); ++tap)
            for (size_t corner = 0; corner < size_t{1} << layer.kfirKnobCount; ++corner)
                layer.kfirTaps[corner][tap] = static_cast<float>(values[k++]);
        if (layer.biquad || layer.kfirKnobCount > 0)
            layer.follow(model.control_.knobs, model.knobPositions_);
    }
    return true;
}

void LiteAdapt::sectionsTo(const Model& model, Sections& kept) const noexcept {
    for (int index = std::max(first_, 0); index <= last_; ++index)
        for (size_t s = 0; model.layers_[static_cast<size_t>(index)].biquad && s < sections; ++s) {
            const auto& c = model.layers_[static_cast<size_t>(index)].biquads[s];
            kept[static_cast<size_t>(index)][s] = {c.b0, c.b1, c.b2, c.a1, c.a2};
        }
}

void LiteAdapt::sectionsFrom(Model& model, const Sections& kept) const noexcept {
    for (int index = std::max(first_, 0); index <= last_; ++index)
        for (size_t s = 0; model.layers_[static_cast<size_t>(index)].biquad && s < sections; ++s) {
            const auto& k = kept[static_cast<size_t>(index)][s];
            model.layers_[static_cast<size_t>(index)].biquads[s].set(k[0], k[1], k[2], k[3], k[4]);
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
        const int at = static_cast<int>(written_ & (ring - 1)), n = std::min(frames - done, window - at % window);
        if (at % window == 0 && first_ >= 0) {
            auto& start = starts_[static_cast<size_t>(at / window)];
            start.signals = {played_.control_.lowState, played_.control_.fastState, played_.control_.slowState};
            start.skip = played_.skipHistory_;
            for (size_t index = 0; index <= static_cast<size_t>(last_); ++index) {
                const auto& layer = played_.layers_[index];
                auto& state = start.layers[index];
                state.history = layer.history;
                for (size_t s = 0; s < sections; ++s)
                    state.z[s] = {layer.biquads[s].z1, layer.biquads[s].z2};
                state.previous = layer.previous;
                state.low = layer.lowState;
            }
        }
        played_.process(samples + done, n, first_ >= 0 ? &history_[static_cast<size_t>(at)] : nullptr, first_);
        done += n;
        written_ += n;
    }
    recorded_ = std::min(recorded_ + frames, ring);
}

void LiteAdapt::learn(const float* exact, int frames, bool alone, float scale) noexcept {
    const long long first = written_ - frames, end = written_ / window * window;
    for (int i = 0; i < frames; ++i)
        exact_[static_cast<size_t>((first + i) & (ring - 1))] = exact[i] * scale;
    exactRun_ = alone ? std::min(exactRun_ + frames, ring) : 0;
    if (first_ >= 0 && alone && end > first && exactRun_ - (written_ - end) >= window && recorded_ - (written_ - end) >= window
        && (fast_ || end / window % 4 == 0))
        pending_ = end;
}

void LiteAdapt::adapt(bool alone, bool offline) noexcept {
    int state = state_.load(std::memory_order_acquire);
    // A newer window replaces one the worker has not taken yet.
    if (state == posted && pending_ >= 0 && state_.compare_exchange_strong(state, idle, std::memory_order_acquire))
        state = idle;
    if (state == stepped) {
        finish(alone);
        state_.store(state = idle, std::memory_order_relaxed);
    }
    if (state != idle)
        return;
    if (std::exchange(restored_, false)) {
        for (size_t k = 0; k < static_cast<size_t>(count_); ++k)
            params_[k].set(base_[k]);
        sectionsFrom(lite_, baseSections_);
        lite_.control_.knobs = played_.control_.knobs;
        lite_.knobPositions_ = played_.knobPositions_;
        for (int index = std::max(first_, 0); index <= last_; ++index)
            if (lite_.layers_[static_cast<size_t>(index)].knobbed)
                lite_.layers_[static_cast<size_t>(index)].follow(lite_.control_.knobs, lite_.knobPositions_);
        // A knob FIR's taps are the mix at the knobs now: the copy starts there and is pulled back there.
        for (size_t k = 0; k < static_cast<size_t>(count_); ++k)
            raw_[k] = baseRaw_[k] = toRaw(params_[k], params_[k].get());
        meanSquare_.fill(0.);
        steps_ = 0;
    }
    // Only a window still whole in the ring, as a late worker leaves older ones behind.
    const long long end = std::exchange(pending_, -1);
    if (!alone || end < 0 || written_ - end > ring - window)
        return;
    for (size_t k = 0; k < static_cast<size_t>(count_); ++k) {
        keptRaw_[k] = raw_[k];
        kept_[k] = params_[k].get();
    }
    keptMeanSquare_ = meanSquare_;
    sectionsTo(lite_, keptSections_);
    for (int t = 0; t < window; ++t) {
        jobIn_[static_cast<size_t>(t)] = history_[static_cast<size_t>((end - window + t) & (ring - 1))][0];
        jobExact_[static_cast<size_t>(t)] = exact_[static_cast<size_t>((end - window + t) & (ring - 1))];
    }
    start_ = starts_[static_cast<size_t>(((end - window) & (ring - 1)) / window)];
    lite_.zeroFade_ = played_.zeroFade_;
    lite_.skipGain_ = played_.skipGain_;
    jobEnd_ = end;
    if (offline) {
        step();
        finish(true);
    } else {
        state_.store(posted, std::memory_order_release);
    }
}

void LiteAdapt::finish(bool keep) noexcept {
    // The error against the lowest it settled at, which drifts up twofold in 20 s: steps at the full rate while it still
    // falls, within a second of its last new low, or stands half over it.
    if (loss_ >= 0. && !restored_) {
        const double rate = lite_.layers_[0].rate, gap = static_cast<double>(jobEnd_ - lastEnd_);
        smoothed_ = smoothed_ < 0. ? loss_ : smoothed_ + (1. - std::exp(-gap / (.5 * rate))) * (loss_ - smoothed_);
        settled_ = settled_ < 0. ? smoothed_ : std::min(smoothed_, settled_ * std::exp2(gap / (20. * rate)));
        if (lowest_ < 0. || smoothed_ < .95 * lowest_)
            lowest_ = smoothed_, lowAt_ = jobEnd_;
        fast_ = static_cast<double>(jobEnd_ - lowAt_) < rate || smoothed_ > 1.5 * settled_;
        rank_.store(static_cast<float>(smoothed_ / std::max(settled_, 1e-12)), std::memory_order_relaxed);
        lastEnd_ = jobEnd_;
    }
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
    meanSquare_ = keptMeanSquare_;
    sectionsFrom(lite_, keptSections_);
}

void LiteAdapt::step() noexcept {
    loss_ = -1.;
    double sum = 0., squares = 0.;
    for (size_t n = 0; n < window; ++n) {
        target_[n] = jobExact_[n];
        sum += target_[n];
        squares += target_[n] * target_[n];
    }
    if (std::sqrt(std::max(squares - sum * sum / window, 0.) / (window - 1)) + 1e-12 < std::pow(10., -55. / 20.))
        return;

    float* in = wave(first_);
    std::copy(jobIn_.begin(), jobIn_.end(), in);
    const int skip = lite_.skipKnob_ >= 0 ? lite_.skipSize_ : 0;
    std::copy_n(start_.skip.begin(), std::max(skip - 1, 0), in - (skip - 1));
    auto& control = lite_.control_;
    const std::array<double, 3> alpha{std::clamp(control.lowAlpha, 0.f, control.maxAlpha), std::clamp(control.fastAlpha, 0.f, control.maxAlpha),
                                      std::clamp(control.slowAlpha, 0.f, control.maxAlpha)};
    const auto drive = [&](size_t j, double x) { return j == 0 ? x * control.lowInputGain : std::sqrt(x * x + 1e-6); };
    for (size_t t = 0; t < window; ++t)
        for (size_t j = 0; j < 3; ++j)
            signals_[j][t] = alpha[j] * (t > 0 ? signals_[j][t - 1] : start_.signals[j]) + (1. - alpha[j]) * drive(j, in[t]);
    for (int index = first_; index <= last_; ++index)
        forward(index);
    const float* out = wave(last_ + 1);
    const double scale = lite_.gainScale_ * lite_.zeroFade_;
    double error = 0.;
    for (size_t n = 0; n < window; ++n) {
        // The skip FIR of the input adds after the layers, as it plays; it does not learn.
        double skipped = 0.;
        for (int k = 0; k < skip; ++k)
            skipped += lite_.skipTaps_[static_cast<size_t>(k)] * in[static_cast<int>(n) - k];
        pred_[n] = (out[n] + lite_.skipGain_ * skipped) * scale;
        gradOut_[n] = 60. * (pred_[n] - target_[n]) / std::max(squares, 1e-10);
        error += (pred_[n] - target_[n]) * (pred_[n] - target_[n]);
    }
    const double frames = frameLoss();
    for (auto& g : gradOut_)
        g *= scale;

    std::fill_n(grad_.begin(), count_, 0.);
    lowGrad_ = {};
    for (auto& g : signalGrad_)
        g.fill(0.);
    for (int index = last_; index >= first_; --index) {
        backward(index, index > first_);
        std::swap(gradOut_, gradIn_);
    }
    std::array<double, 3> u{}, alphaGrad{};
    double gainGrad = 0.;
    for (int t = window - 1; t >= 0; --t)
        for (size_t j = 0; j < 3; ++j) {
            const auto i = static_cast<size_t>(t);
            u[j] = signalGrad_[j][i] + alpha[j] * u[j];
            alphaGrad[j] += u[j] * ((t > 0 ? signals_[j][i - 1] : start_.signals[j]) - drive(j, in[t]));
            if (j == 0)
                gainGrad += u[j] * (1. - alpha[j]) * in[t];
        }
    grad_[0] = gainGrad + lowGrad_[0];
    grad_[1] = alphaGrad[0] + lowGrad_[1];
    grad_[2] = alphaGrad[1];
    grad_[3] = alphaGrad[2];

    // RMSProp on the fit's raw parameters, as the simulation's chosen row; a non-finite step is skipped.
    for (size_t k = 0; k < static_cast<size_t>(count_); ++k)
        if (!std::isfinite(grad_[k] *= valueAndSlope(params_[k], raw_[k]).second))
            return;
    loss_ = frames + 30. * error / std::max(squares, 1e-10);
    constexpr double rate = 1e-3, decay = .999;
    const double debias = 1. - std::pow(decay, ++steps_);
    // Back towards the loaded profile too, so a move no window keeps up halves in about 30 s and a long session cannot wander off.
    constexpr double pull = 1.2e-4 * window / 256;
    for (size_t k = 0; k < static_cast<size_t>(count_); ++k) {
        meanSquare_[k] = decay * meanSquare_[k] + (1. - decay) * grad_[k] * grad_[k];
        raw_[k] -= rate * grad_[k] / (std::sqrt(meanSquare_[k] / debias) + 1e-8);
        raw_[k] -= pull * (raw_[k] - baseRaw_[k]);
        params_[k].set(valueAndSlope(params_[k], raw_[k]).first);
    }
    for (int index = first_; index <= last_; ++index)
        if (lite_.layers_[static_cast<size_t>(index)].biquad)
            lite_.layers_[static_cast<size_t>(index)].follow(control.knobs, lite_.knobPositions_);
}

// Third-octave log powers of 512-sample frames, mean squared dB error. A band power's gradient is the inverse transform
// of its weighted spectrum times the window (JUCE's inverse divides by its size).
double LiteAdapt::frameLoss() noexcept {
    constexpr size_t frames = (window - frame) / hop + 1;
    std::array<std::array<double, frameBands>, frames> wanted{};
    double floor = 0., loss = 0.;
    for (size_t f = 0; f < frames; ++f) {
        for (size_t n = 0; n < frame; ++n)
            exactSpectrum_[n] = static_cast<float>(target_[f * hop + n] * frameHann_[n]);
        frameFft_.performRealOnlyForwardTransform(exactSpectrum_.data());
        for (size_t band = 0; band < frameBands; ++band) {
            for (int k = frameBins_[band].first; k < frameBins_[band].second; ++k)
                wanted[f][band] += power(exactSpectrum_, k);
            floor += 1e-6 / frames * wanted[f][band];
        }
    }
    for (size_t f = 0; f < frames; ++f) {
        for (size_t n = 0; n < frame; ++n)
            predSpectrum_[n] = static_cast<float>(pred_[f * hop + n] * frameHann_[n]);
        frameFft_.performRealOnlyForwardTransform(predSpectrum_.data());
        exactSpectrum_.fill(0.f);
        for (size_t band = 0; band < frameBands; ++band) {
            double predicted = floor;
            for (int k = frameBins_[band].first; k < frameBins_[band].second; ++k)
                predicted += power(predSpectrum_, k);
            const double db = 10. * std::log10(predicted / (wanted[f][band] + floor));
            loss += db * db / (frameBands * frames);
            const double weight = 2. / (frameBands * frames) * 10. / std::numbers::ln10 * db / predicted;
            for (auto part = static_cast<size_t>(2 * frameBins_[band].first); part < static_cast<size_t>(2 * frameBins_[band].second); ++part)
                exactSpectrum_[part] = static_cast<float>(weight * predSpectrum_[part]);
        }
        frameFft_.performRealOnlyInverseTransform(exactSpectrum_.data());
        for (size_t n = 0; n < frame; ++n)
            gradOut_[f * hop + n] += frameHann_[n] * frame * exactSpectrum_[n];
    }
    return loss;
}

void LiteAdapt::forward(int index) noexcept {
    const auto& layer = lite_.layers_[static_cast<size_t>(index)];
    const auto& state = start_.layers[static_cast<size_t>(index)];
    float* in = wave(index);
    float* out = wave(index + 1);
    if (layer.fir) {
        std::copy_n(state.history.begin(), layer.kernelSize - 1, in - (layer.kernelSize - 1));
        lite::fir(layer.taps[0].data(), layer.kernelSize, layer.branchGain[0] * layer.outputGain * layer.knobLevel, in, out, window);
        return;
    }
    if (layer.biquad) {
        std::copy_n(in, window, sectionWaves_[0].begin() + 2);
        for (size_t s = 0; s < static_cast<size_t>(layer.biquadCount); ++s) {
            auto [z1, z2] = state.z[s];
            lite::section(layer.biquads[s].coefficients(), z1, z2, sectionWaves_[s].data() + 2, sectionWaves_[s + 1].data() + 2, window);
        }
        const float* sectioned = sectionWaves_[static_cast<size_t>(layer.biquadCount)].data() + 2;
        for (size_t t = 0; t < window; ++t)
            out[t] = sectioned[t] * layer.outputGain * layer.knobLevel;
        return;
    }
    if (layer.clipTableSize > 0) {
        lite::clip(lite::clipTable(layer.clipTable.data(), layer.clipTableSize, layer.clipRange), static_cast<double>(layer.inputGain * layer.clipDrive),
                   static_cast<double>(layer.clipBias + layer.clipShift), static_cast<double>(layer.outputGain * layer.clipLevel), in, out, window);
        return;
    }
    const auto& control = lite_.control_;
    std::array<double, 5> knobPart{};
    for (size_t row = 0; row < static_cast<size_t>(layer.rows); ++row)
        for (size_t column = 3; column < static_cast<size_t>(layer.columns); ++column)
            knobPart[row] += layer.controlMix[row][column] * control.knobs[column - 3];
    const double gain = layer.inputGain * layer.clipDrive, beta = layer.overshootBeta, threshold = layer.clipGateThreshold,
                 sharpness = layer.clipGateSharpness, shape = layer.clipShape, texture = layer.textureAmount,
                 leak = layer.postClipLowLeak, bias = layer.clipBias + layer.clipShift, lowGain = control.lowInputGain,
                 lowAlpha = std::clamp(control.lowAlpha, 0.f, control.maxAlpha), restBias = std::sqrt(bias * bias + 1e-6);
    double previous = state.previous, low = state.low;
    for (size_t t = 0; t < window; ++t) {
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
        out[t] = static_cast<float>((clipped + leak * low) * layer.outputGain * layer.clipLevel);
    }
}

void LiteAdapt::backward(int index, bool input) noexcept {
    auto& layer = lite_.layers_[static_cast<size_t>(index)];
    const auto& state = start_.layers[static_cast<size_t>(index)];
    const int at = offsets_[static_cast<size_t>(index)];
    const auto g = [&](int offset) -> double& { return grad_[static_cast<size_t>(at + offset)]; };
    const float* in = wave(index);
    const float* out = wave(index + 1);
    gradIn_.fill(0.);
    if (layer.fir) {
        const int kernel = layer.kernelSize, taps = layer.branches * kernel;
        const double level = layer.outputGain * layer.knobLevel;
        std::array<double, Model::maxKernel> delayed{};
        double levelGrad = 0.;
        for (int t = 0; t < window; ++t) {
            const double grad = gradOut_[static_cast<size_t>(t)];
            levelGrad += grad * out[t];
            for (int k = 0; k < kernel; ++k)
                delayed[static_cast<size_t>(k)] += grad * level * in[t - k];
        }
        g(taps + layer.branches) = levelGrad / layer.outputGain;
        for (int b = 0; b < layer.branches; ++b) {
            const auto branch = static_cast<size_t>(b);
            g(taps + b) = 0.;
            for (int k = 0; k < kernel; ++k) {
                g(taps + b) += layer.taps[branch][static_cast<size_t>(k)] * delayed[static_cast<size_t>(k)];
                g(b * kernel + k) = layer.branchGain[branch] * delayed[static_cast<size_t>(k)];
            }
        }
        for (int k = 0; input && k < kernel; ++k) {
            double weight = 0.;
            for (size_t b = 0; b < static_cast<size_t>(layer.branches); ++b)
                weight += layer.taps[b][static_cast<size_t>(k)] * layer.branchGain[b] * level;
            for (int t = 0; t + k < window; ++t)
                gradIn_[static_cast<size_t>(t)] += weight * gradOut_[static_cast<size_t>(t + k)];
        }
        return;
    }
    if (index != last_)
        forward(index);
    if (layer.biquad) {
        // The adjoint per section, last first; the coefficients' slopes by central differences of the runtime's own
        // section formula, so knob moves and range clamps count as they play.
        const double level = layer.outputGain * layer.knobLevel;
        const int count = layer.biquadCount;
        double levelGrad = 0.;
        for (size_t t = 0; t < window; ++t) {
            levelGrad += gradOut_[t] * out[t];
            scratch_[t] = gradOut_[t] * level;
        }
        g(3 * count) = levelGrad / layer.outputGain;
        const auto played = layer.biquads;
        const float knobLevel = layer.knobLevel;
        for (int s = count - 1; s >= 0; --s) {
            lite::Coefficients<double> slope{};
            lite::sectionBackward(layer.biquads[static_cast<size_t>(s)].coefficients(), sectionWaves_[static_cast<size_t>(s)].data() + 2,
                                  sectionWaves_[static_cast<size_t>(s + 1)].data() + 2, scratch_.data(), 0, window, true, slope);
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
        if (input)
            std::copy(scratch_.begin(), scratch_.end(), gradIn_.begin());
        return;
    }
    if (layer.clipTableSize > 0) {
        std::copy_n(in, window, scratch_.begin());
        std::array<float, knots> knotGrad{};
        double driveGrad = 0., biasGrad = 0., levelGrad = 0.;
        lite::clipBackward(lite::clipTable(layer.clipTable.data(), layer.clipTableSize, layer.clipRange), static_cast<double>(layer.inputGain * layer.clipDrive),
                           static_cast<double>(layer.clipBias + layer.clipShift), static_cast<double>(layer.outputGain * layer.clipLevel), scratch_.data(),
                           gradOut_.data(), 0, window, knotGrad.data(), driveGrad, biasGrad, levelGrad);
        const int size = layer.clipTableSize;
        for (int k = 0; k < size; ++k)
            g(k) = knotGrad[static_cast<size_t>(k)];
        g(size) = driveGrad * layer.clipDrive;
        g(size + 1) = biasGrad;
        g(size + 2) = levelGrad * layer.clipLevel;
        if (input)
            gradIn_ = gradOut_;
        return;
    }

    // The clip's backward, the fit's kernel line for line; the gradient stops at the window's start.
    const auto& control = lite_.control_;
    const double gain = layer.inputGain * layer.clipDrive, beta = layer.overshootBeta, threshold = layer.clipGateThreshold,
                 sharpness = layer.clipGateSharpness, shape = layer.clipShape, texture = layer.textureAmount,
                 leak = layer.postClipLowLeak, level = layer.outputGain * layer.clipLevel, bias = layer.clipBias + layer.clipShift,
                 lowGain = control.lowInputGain, lowAlpha = std::clamp(control.lowAlpha, 0.f, control.maxAlpha),
                 restBias = std::sqrt(bias * bias + 1e-6);
    std::array<std::array<double, 4>, 5> rowGrad{};
    double carryLow = 0., carryDriven = 0.;
    for (int t = window - 1; t >= 0; --t) {
        const auto i = static_cast<size_t>(t);
        const double grad = gradOut_[i];
        const auto& c = controls_[i];
        const double driven = driven_[i], before = t > 0 ? driven_[i - 1] : state.previous, gate = gate_[i];
        const double overshoot = std::max(1. + c[3], 0.), boost = beta * overshoot;
        const double spiked = driven + boost * (driven - before);
        const double biased = spiked + bias + c[4], magnitude = std::sqrt(biased * biased + 1e-6);
        const double threshMod = 1. + c[1], thresh = threshold * std::max(threshMod, .25);
        const double hardMod = 1. + c[2] + texture * gate, hard = shape * std::max(hardMod, .25);
        const double den = 1. + hard * magnitude, den0 = 1. + hard * restBias, c1 = biased / den, c0 = bias / den0;
        g(7) += grad * (c1 - c0 + leak * restore_[i]) * layer.clipLevel;
        double gClipped = grad * level;
        const double gLow = gClipped * leak + carryLow;
        g(6) += gClipped * restore_[i];
        const double gU = gLow * (1. - lowAlpha);
        carryLow = lowAlpha * gLow;
        lowGrad_[0] += gU * (spiked - c1 + c0);
        lowGrad_[1] += gLow * ((t > 0 ? restore_[i - 1] : state.low) - (spiked - c1 + c0) * lowGain);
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
        g(0) += gDriven * in[t] * drive * layer.clipDrive;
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

#include "EqLight.h"

#include "format/Json.h"
#include "wdf/Engine.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <numbers>
#include <numeric>

namespace livewdf {
namespace {

using Complex = std::complex<double>;
// x = (zI - A)^-1 b by Gaussian elimination with partial pivoting.
std::vector<Complex> resolvent(const std::vector<double>& a, const std::vector<double>& b, size_t n, Complex z) {
    std::vector<Complex> m(n * (n + 1));
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = 0; j < n; ++j)
            m[i * (n + 1) + j] = (i == j ? z : Complex{}) - a[i * n + j];
        m[i * (n + 1) + n] = b[i];
    }
    for (size_t k = 0; k < n; ++k) {
        size_t pivot = k;
        for (size_t i = k + 1; i < n; ++i)
            if (std::abs(m[i * (n + 1) + k]) > std::abs(m[pivot * (n + 1) + k])) pivot = i;
        for (size_t j = k; j <= n; ++j) std::swap(m[k * (n + 1) + j], m[pivot * (n + 1) + j]);
        for (size_t i = k + 1; i < n; ++i) {
            const Complex f = m[i * (n + 1) + k] / m[k * (n + 1) + k];
            for (size_t j = k; j <= n; ++j) m[i * (n + 1) + j] -= f * m[k * (n + 1) + j];
        }
    }
    std::vector<Complex> x(n);
    for (size_t i = n; i-- > 0;) {
        Complex sum = m[i * (n + 1) + n];
        for (size_t j = i + 1; j < n; ++j) sum -= m[i * (n + 1) + j] * x[j];
        x[i] = sum / m[i * (n + 1) + i];
    }
    return x;
}

// A transfer to the output: the row of the step's Jacobian that gives its value, and the input's direct share.
struct Tap {
    std::vector<double> c;
    double d = 0.;
    Complex at(const std::vector<Complex>& x) const {
        Complex sum = d;
        for (size_t i = 0; i < c.size(); ++i) sum += c[i] * x[i];
        return sum;
    }
};

// The engine's step linearised around the operating point: rows and columns the states (capacitor and inductor waves,
// op-amp poles) then the output and the input, and A and b, the states' own part.
struct Linear {
    size_t n = 0;
    std::vector<double> jacobian, a, b;
    Tap row(size_t r) const {
        const auto first = jacobian.begin() + static_cast<std::ptrdiff_t>(r * (n + 1));
        return Tap{{first, first + static_cast<std::ptrdiff_t>(n)}, first[static_cast<std::ptrdiff_t>(n)]};
    }
};

// By central differences of the step; base is left at the operating point.
std::optional<Linear> linearise(wdf::Engine& base, wdf::Engine& probe, const EqLight::Moves& pots,
                                const EqLight::Moves& varRes, const EqLight::Moves& resistors,
                                const std::vector<double>& sources, size_t input, size_t outputIndex,
                                double& outputDc, std::string& error) {
    for (auto* engine : {&base, &probe}) {
        if (!engine->setParametersByIndex(pots, varRes, resistors)) {
            error = "the knob settings did not apply";
            return std::nullopt;
        }
        engine->reset();
    }
    // Tight enough that the central differences below carry the solve's error far under -84 dB. The step sits near the
    // cube root of that error, the central difference's optimum: at 1e-6 the error moved a pair of sub-hertz poles
    // past the unit circle, depending on the last bits of the DC start.
    constexpr int iterations = 100;
    constexpr double tolerance = 1e-13, delta = 1e-4;
    outputDc = base.step(sources, iterations, tolerance)[outputIndex];
    const size_t caps = base.capState_.size(), inductors = base.indState_.size();
    const size_t n = caps + inductors + static_cast<size_t>(base.opAmpCount()), m = n + 1;
    const auto state = [&](wdf::Engine& engine, size_t k) -> double& {
        return k < caps ? engine.capState_[k] : k < caps + inductors ? engine.indState_[k - caps]
                                                                     : engine.opAmpPole(k - caps - inductors);
    };
    std::vector<double> jacobian(m * m), plus(m);
    for (size_t column = 0; column < m; ++column)
        for (const double side : {1., -1.}) {
            double out = 0.;
            // A near-shorted pot leg can put the tolerance under the solver's residual floor, and a rejected step
            // holds an earlier sample, so that probe solves again looser.
            for (const double looseness : {1., 1e4}) {
                probe.copyStateFrom(base);
                auto values = sources;
                (column < n ? state(probe, column) : values[input]) += side * delta;
                out = probe.step(values, iterations, looseness * tolerance)[outputIndex];
                if (!probe.lastStateRejected())
                    break;
            }
            if (probe.lastStateRejected()) {
                error = "the circuit did not solve around its operating point";
                return std::nullopt;
            }
            for (size_t row = 0; row < m; ++row) {
                const double value = row < n ? state(probe, row) : out;
                if (side > 0.) plus[row] = value;
                else jacobian[row * m + column] = (plus[row] - value) / (2. * delta);
            }
        }
    Linear linear{n, std::move(jacobian), std::vector<double>(n * n), std::vector<double>(n)};
    for (size_t i = 0; i < n; ++i) {
        std::copy_n(linear.jacobian.begin() + static_cast<std::ptrdiff_t>(i * m), n, linear.a.begin() + static_cast<std::ptrdiff_t>(i * n));
        linear.b[i] = linear.jacobian[i * m + n];
    }
    return linear;
}

} // namespace

// Whether the step dies out from any state: A squared twenty times stays small, some 22 s at 48 kHz.
bool settles(std::vector<double> a, size_t n) {
    std::vector<double> square(n * n);
    for (int doubling = 0; doubling < 20; ++doubling) {
        std::ranges::fill(square, 0.);
        for (size_t i = 0; i < n; ++i)
            for (size_t k = 0; k < n; ++k)
                for (size_t j = 0; j < n; ++j) square[i * n + j] += a[i * n + k] * a[k * n + j];
        a.swap(square);
        if (!std::ranges::all_of(a, [](double v) { return std::abs(v) < 1e4; }))
            return false;
    }
    return true;
}

// The states that carry the input to the output, and after them the input and output's own row. Entries under the
// central differences' error join nothing.
std::vector<size_t> coupled(const Linear& linear) {
    const size_t m = linear.n + 1;
    const auto reach = [&](bool forward) {
        std::vector<bool> seen(m);
        std::vector<size_t> found{linear.n};
        for (size_t k = 0; k < found.size(); ++k)
            for (size_t i = 0; i < linear.n; ++i)
                if (!seen[i] && std::abs(linear.jacobian[forward ? i * m + found[k] : found[k] * m + i]) > 1e-9) {
                    seen[i] = true;
                    found.push_back(i);
                }
        return seen;
    };
    const auto driven = reach(true), heard = reach(false);
    std::vector<size_t> kept;
    for (size_t i = 0; i < linear.n; ++i)
        if (driven[i] && heard[i]) kept.push_back(i);
    kept.push_back(linear.n);
    return kept;
}

std::unique_ptr<EqLight::Model> EqLight::derive(const wdf::Circuit& circuit, double rate, const Moves& pots,
                                               const Moves& varRes, const Moves& resistors,
                                               const std::vector<double>& sources, size_t input, int output,
                                               std::string& error) try {
    wdf::Engine base(circuit, rate), probe(circuit, rate);
    auto model = std::make_unique<Model>();
    model->inputDc = sources[input];
    model->fadeSamples = std::max(1, static_cast<int>(std::lround(.01 * rate)));
    const auto linear = linearise(base, probe, pots, varRes, resistors, sources, input, static_cast<size_t>(output), model->outputDc, error);
    if (!linear)
        return nullptr;
    const auto kept = coupled(*linear);
    const size_t m = kept.size(), n = m - 1;
    const auto entry = [&](size_t row, size_t column) { return linear->jacobian[kept[row] * (linear->n + 1) + kept[column]]; };
    std::vector<double> a;
    for (size_t i = 0; i < n * n; ++i) a.push_back(entry(i / n, i % n));
    if (!settles(std::move(a), n)) {
        error = "the circuit does not settle around its operating point";
        return nullptr;
    }
    constexpr size_t width = wdf::detail::transferPanelWidth;
    const size_t rows = (m + width - 1) / width * width;
    for (size_t first = 0; first < rows; first += width) {
        model->panels.push_back({static_cast<int>(first), 0, static_cast<int>(m), first * m});
        for (size_t column = 0; column < m; ++column)
            for (size_t row = first; row < first + width; ++row)
                model->values.push_back(row < m ? -entry(row, column) : 0.);  // the kernel subtracts
    }
    model->order.resize(m);
    std::iota(model->order.begin(), model->order.end(), 0);
    model->state.resize(rows);
    model->next.resize(rows);
    model->input = n;
    const size_t first = linear->n - static_cast<size_t>(base.opAmpCount());
    for (size_t pole = 0; pole < n; ++pole) {
        if (kept[pole] < first)
            continue;
        const size_t index = kept[pole] - first;
        const auto& amp = base.opAmpModel(index);
        const double bias = base.opAmpPole(index);
        const double own = entry(pole, pole);
        if (!(std::abs(own) > 0.)) {
            error = "an op-amp's pole does not follow itself";
            return nullptr;
        }
        auto& limit = model->limits.emplace_back(Model::Limit{pole, amp.railLow() - bias, amp.railHigh() - bias,
                                                              wdf::OpAmpEngineLaw::maxDv(amp, rate), 0., std::vector<double>(rows)});
        for (size_t row = 0; row < m; ++row) limit.pushes[row] = entry(row, pole) / own;
    }
    return model;
} catch (const std::exception& e) {
    error = e.what();
    return nullptr;
}

// One sample of the linearised step, each op-amp's pole then held to its slew and rails as the engine holds it. Holding a
// pole moves everything the op-amp drives in the same sample, as an offset in its law does: its column over its own entry.
double EqLight::Model::step(double volts) noexcept {
    state[input] = volts;
    std::ranges::fill(next, 0.);
    wdf::detail::runtimeKernels().subtractTransferPanels(panels.data(), panels.size(), values.data(), order.data(), state.data(), next.data());
    for (auto& limit : limits) limit.held = 0.;
    // An op-amp's hold moves the others', so they settle together; a few passes bound the work.
    bool moved = true;
    for (int pass = 0; moved && pass < 8; ++pass) {
        moved = false;
        for (auto& limit : limits) {
            const double last = state[limit.pole], now = next[limit.pole], loose = now - limit.held;
            const double by = std::clamp(std::clamp(loose, last - limit.slew, last + limit.slew), limit.low, limit.high) - now;
            if (std::abs(by) > 1e-9) {
                for (size_t row = 0; row < next.size(); ++row) next[row] += limit.pushes[row] * by;
                limit.held += by;
                moved = true;
            }
        }
    }
    state.swap(next);
    return state[input];
}

// The 1x step bends the top end (the trapezoidal rule's frequency warp), so the FIR takes it to the same circuit's
// response stepped near 192 kHz, both from the engine's own linearisation: minimum phase from the magnitude ratio by
// the folded real cepstrum (Oppenheim and Schafer), so it adds no latency, and capped where the 1x step has a notch.
std::unique_ptr<EqLight::Model> EqLight::warpCorrection(const wdf::Circuit& circuit, double rate, const Moves& pots,
                                                        const Moves& varRes, const Moves& resistors,
                                                        const std::vector<double>& sources, size_t input, int output,
                                                        std::string& error) try {
    const int over = std::max(2, static_cast<int>(std::lround(192000. / rate)));
    wdf::Engine base(circuit, rate), probe(circuit, rate), fineBase(circuit, rate * over), fineProbe(circuit, rate * over);
    double outputDc = 0.;
    const auto coarse = linearise(base, probe, pots, varRes, resistors, sources, input, static_cast<size_t>(output), outputDc, error);
    const auto fine = coarse ? linearise(fineBase, fineProbe, pots, varRes, resistors, sources, input, static_cast<size_t>(output), outputDc, error)
                             : std::nullopt;
    if (!fine)
        return nullptr;
    constexpr size_t bins = 256, size = 1024, taps = 128;
    const double cap = std::log(4.);
    const auto gain = [](const Linear& linear, double w) {
        return std::abs(linear.row(linear.n).at(resolvent(linear.a, linear.b, linear.n, std::polar(1., w))));
    };
    std::vector<double> ratio(bins + 1);
    for (size_t k = 0; k <= bins; ++k) {
        // A coupling capacitor zeroes both at DC, so the lowest bin is read half a bin up.
        const double w = std::numbers::pi * std::max(.5, static_cast<double>(k)) / bins;
        const double log = std::log(gain(*fine, w / over) / gain(*coarse, w));
        ratio[k] = std::isfinite(log) ? std::clamp(log, -cap, cap) : 0.;
    }
    std::vector<Complex> spectrum(size), twiddle(size);
    for (size_t k = 0; k < size; ++k)
        twiddle[k] = std::polar(1., 2. * std::numbers::pi * static_cast<double>(k) / size);
    for (size_t k = 0; k <= size / 2; ++k) {
        const double at = static_cast<double>(k * bins) / (size / 2);
        const size_t low = std::min(static_cast<size_t>(at), bins - 1);
        spectrum[k] = spectrum[(size - k) % size] = ratio[low] + (at - static_cast<double>(low)) * (ratio[low + 1] - ratio[low]);
    }
    const auto transform = [&](const std::vector<Complex>& x, bool inverse) {
        std::vector<Complex> y(size);
        for (size_t k = 0; k < size; ++k)
            for (size_t j = 0; j < size; ++j)
                y[k] += x[j] * (inverse ? twiddle[k * j % size] : std::conj(twiddle[k * j % size]));
        if (inverse)
            for (auto& v : y) v /= static_cast<double>(size);
        return y;
    };
    auto cepstrum = transform(spectrum, true);
    for (size_t k = 1; k < size; ++k)
        cepstrum[k] *= k < size / 2 ? 2. : k == size / 2 ? 1. : 0.;
    auto minimum = transform(cepstrum, false);
    for (auto& v : minimum) v = std::exp(v);
    const auto impulse = transform(minimum, true);
    // Oldest sample first, and the last quarter faded out.
    std::vector<wdf::json::Value> kernel;
    for (size_t tap = taps; tap-- > 0;) {
        const double fade = tap < taps * 3 / 4 ? 1. : .5 + .5 * std::cos(std::numbers::pi * static_cast<double>(tap + 1 - taps * 3 / 4) / (taps / 4));
        kernel.emplace_back(impulse[tap].real() * fade);
    }
    wdf::json::Value layer(wdf::json::Type::Object), root(wdf::json::Type::Object);
    layer["layer_mode"] = "fir";
    layer["branch_gain"] = std::vector<wdf::json::Value>{1.};
    layer["branch_bias"] = std::vector<wdf::json::Value>{0.};
    layer["fir_taps"] = std::vector<wdf::json::Value>{wdf::json::Value(std::move(kernel))};
    root["branches"] = 1;
    root["kernel_size"] = static_cast<int>(taps);
    root["num_layers"] = 1;
    root["layers"] = std::vector<wdf::json::Value>{std::move(layer)};
    auto model = std::make_unique<Model>();
    model->fadeSamples = std::max(1, static_cast<int>(std::lround(.01 * rate)));
    if (!model->layers.load(root.serialize())) {
        error = "the correction did not load";
        return nullptr;
    }
    return model;
} catch (const std::exception& e) {
    error = e.what();
    return nullptr;
}

void EqLight::offer(const Model& model) {
    auto fresh = std::make_unique<Model>(model);
    const std::lock_guard lock(mutex_);
    std::swap(pending_, fresh);
    hasPending_.store(true, std::memory_order_release);
}

void EqLight::clear() {
    const std::lock_guard lock(mutex_);
    pending_.reset();
    current_.reset();
    next_.reset();
    hasPending_.store(false, std::memory_order_relaxed);
    fade_ = 0;
}

void EqLight::drop() {
    const std::lock_guard lock(mutex_);
    pending_.reset();
    hasPending_.store(false, std::memory_order_relaxed);
    drop_.store(true, std::memory_order_release);
}

void EqLight::take() noexcept {
    if (drop_.exchange(false, std::memory_order_acquire) && current_)
        leaving_ = current_->fadeSamples;
    if (fade_ == 0 && hasPending_.load(std::memory_order_acquire))
        if (const std::unique_lock lock(mutex_, std::try_to_lock); lock.owns_lock() && hasPending_.load(std::memory_order_relaxed)) {
            const bool first = !current_;
            std::swap(first ? current_ : next_, pending_);
            hasPending_.store(false, std::memory_order_relaxed);
            fade_ = first ? 0 : next_->fadeSamples;
            leaving_ = 0;
        }
}

// `volts` from the current model, `fresh` from the next one while it fades in.
double EqLight::step(double volts, double fresh) noexcept {
    if (fade_ > 0) {
        volts += (1. - static_cast<double>(fade_) / next_->fadeSamples) * (fresh - volts);
        if (--fade_ == 0)
            std::swap(current_, next_);
    }
    fullShare_ = leaving_ > 0 ? 1. - (leaving_ - 1.) / current_->fadeSamples : 0.;
    if (leaving_ > 0 && --leaving_ == 0) {
        if (const std::unique_lock lock(mutex_, std::try_to_lock); !lock.owns_lock() || pending_)
            leaving_ = 1;
        else
            std::swap(current_, pending_);
    }
    return volts;
}

std::optional<double> EqLight::process(double inputVolts) noexcept {
    take();
    if (!current_)
        return std::nullopt;
    const auto play = [&](Model& model) {
        return model.outputDc + model.step(inputVolts - model.inputDc);
    };
    const double volts = play(*current_);
    return step(volts, fade_ > 0 ? play(*next_) : 0.);
}

void EqLight::process(float* samples, int frames) noexcept {
    constexpr int chunk = SuperSimplePowerAmp::chunk;
    for (int at = 0; at < frames; at += chunk) {
        take();
        if (!current_)
            return;
        const int n = std::min(chunk, frames - at);
        float* const block = samples + at;
        std::array<float, chunk> dry, played, fresh;
        std::copy_n(block, n, dry.begin());
        const auto play = [&](Model& model, std::array<float, chunk>& out) {
            for (int i = 0; i < n; ++i)
                out[static_cast<size_t>(i)] = static_cast<float>(dry[static_cast<size_t>(i)] - model.inputDc);
            model.layers.process(out.data(), n);
        };
        const Model* const first = current_.get();
        play(*current_, played);
        if (fade_ > 0)
            play(*next_, fresh);
        // Once the fade ends the next model is current; once Full has taken over there is none.
        for (int i = 0; i < n && current_; ++i) {
            const auto& now = current_.get() == first ? played : fresh;
            const double volts = step(current_->outputDc + now[static_cast<size_t>(i)],
                                      fade_ > 0 ? next_->outputDc + fresh[static_cast<size_t>(i)] : 0.);
            block[i] = static_cast<float>(volts + fullShare_ * (dry[static_cast<size_t>(i)] - volts));
        }
    }
}

} // namespace livewdf

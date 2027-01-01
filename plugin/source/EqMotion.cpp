#include "EqMotion.h"

#include "EqLight.h"
#include "wdf/DenseSolve.h"
#include "wdf/Eigenvalues.h"
#include "wdf/Engine.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace livewdf {

std::shared_ptr<const EqMotion> EqMotion::of(const wdf::Circuit& circuit, double rate, const std::vector<Knob>& knobs, const Moves& pots, const Moves& varRes,
                                             const Moves& resistors, const std::vector<double>& sources, size_t input, int output, bool steps, bool warp, std::string& error) try {
    auto motion = std::make_shared<EqMotion>();
    std::vector<int> ports;
    const auto linearised = [&](wdf::Engine& engine) {
        if (!engine.setParametersByIndex(pots, varRes, resistors))
            return std::vector<double>{};
        engine.reset();
        motion->outputDc_ = engine.step(sources, 100, 1e-13)[static_cast<size_t>(output)];
        return engine.linearised(input, output, ports, sources, motion->standing_);
    };
    wdf::Engine engine(circuit, rate);
    for (const auto& knob : knobs) {
        Dial dial{knob, {}, {}, ports.size(), 0};
        const auto add = [&](const std::string& name) {
            ports.push_back(engine.resIndexByName(name));
            ++dial.ports;
        };
        if (knob.varRes)
            add((dial.rheostat = engine.varRes().at(static_cast<size_t>(knob.index))).name);
        else {
            dial.pot = engine.pots().at(static_cast<size_t>(knob.index));
            for (int k = 0; k < dial.pot.segmentCount(); ++k) add(dial.pot.segmentName(k));
        }
        motion->dials_.push_back(std::move(dial));
    }
    if (ports.empty() || std::ranges::find(ports, -1) != ports.end())
        return error = "a knob moves no resistor", nullptr;
    const size_t count = ports.size(), across = count + 1;
    // The transfers from the input and the ports to the output and the ports, by the states' Hessenberg form.
    std::vector<std::complex<float>> transfers;
    const auto read = [&](const std::vector<double>& matrix, double span) {
        const size_t width = static_cast<size_t>(std::lround(std::sqrt(matrix.size()))), n = width - across;
        std::vector<double> a, turned(across * n), out(across * n);
        for (size_t i = 0; i < n; ++i) {
            a.insert(a.end(), matrix.begin() + static_cast<std::ptrdiff_t>(i * width), matrix.begin() + static_cast<std::ptrdiff_t>(i * width + n));
            for (size_t k = 0; k < across; ++k) turned[k * n + i] = matrix[i * width + n + k], out[k * n + i] = matrix[(n + k) * width + i];
        }
        std::vector<double*> rows; // the reflections are orthogonal, so an input's column turns as an output's row does
        for (size_t k = 0; k < across; ++k) rows.insert(rows.end(), {&turned[k * n], &out[k * n]});
        std::vector<double> none(n), b(n * across);
        toHessenberg(a, none, rows, n);
        for (size_t i = 0; i < n; ++i)
            for (size_t k = 0; k < across; ++k) b[i * across + k] = turned[k * n + i];
        for (size_t bin = 0; bin <= bins; ++bin) {
            const auto x = wdf::resolvent(a, b, n, std::polar(1., std::numbers::pi * std::max(.5, static_cast<double>(bin)) / bins * span), 1);
            for (size_t r = 0; r < across; ++r)
                for (size_t c = 0; c < across; ++c) {
                    std::complex<double> h = matrix[(n + r) * width + n + c];
                    for (size_t i = 0; i < n; ++i) h += out[r * n + i] * x[i * across + c];
                    transfers.emplace_back(h);
                }
        }
    };
    const auto usable = [](const std::vector<double>& matrix) { return !matrix.empty() && std::ranges::all_of(matrix, [](double v) { return std::isfinite(v); }); };
    constexpr auto flat = "the circuit does not linearise around its operating point";
    if (warp) {
        const int over = std::max(2, static_cast<int>(std::lround(192000. / rate)));
        wdf::Engine finer(circuit, rate * over);
        const auto fine = linearised(finer);
        if (!usable(fine))
            return error = flat, nullptr;
        read(fine, 1. / over);
    }
    const auto matrix = linearised(engine);
    if (!usable(matrix))
        return error = flat, nullptr;
    if (warp) {
        read(matrix, 1.);
        // The log gain straight between the bins, and its even cosine series.
        std::vector<double> cosines(warpTaps * (bins + 1));
        for (size_t tap = 0; tap < warpTaps; ++tap)
            for (size_t k = 0; k <= 4 * bins; ++k) {
                const double weight = (k % (4 * bins) == 0 ? .5 : 1.) * (tap == 0 ? 1. : 2.) / (4 * bins) * std::cos(std::numbers::pi * static_cast<double>(k * tap) / (4 * bins));
                const size_t low = std::min(k / 4, bins - 1);
                const double share = static_cast<double>(k) / 4. - static_cast<double>(low);
                cosines[tap * (bins + 1) + low] += (1. - share) * weight;
                cosines[tap * (bins + 1) + low + 1] += share * weight;
            }
        motion->cepstrum_ = {cosines, static_cast<int>(bins + 1)};
        motion->ratio_.resize(bins + 1);
        motion->loaded_.resize(count * (count + 1));
    }
    motion->transfers_ = std::make_shared<const std::vector<std::complex<float>>>(std::move(transfers));
    const size_t width = static_cast<size_t>(std::lround(std::sqrt(matrix.size()))), inputs = width - count;
    if (steps) {
        motion->matrix_ = matrix;
        motion->states_ = inputs - 1;
        motion->inputDc_ = sources[input];
        for (size_t i = 0; i < static_cast<size_t>(engine.opAmpCount()); ++i) {
            motion->low_.push_back(engine.opAmpModel(i).railLow() - engine.opAmpPole(i));
            motion->high_.push_back(engine.opAmpModel(i).railHigh() - engine.opAmpPole(i));
        }
        motion->state_.resize(inputs + 1);
        motion->pivots_.resize(count), motion->factors_.resize(count * count);
        motion->currents_.resize((inputs + 1) * count), motion->folded_.resize(inputs * (inputs + 1));
    } else
        motion->outputDc_ = 0.;
    for (const int port : ports) motion->conductance_.push_back(1. / engine.resistors()[static_cast<size_t>(port)].value);
    for (const auto& move : resistors) motion->throws_.push_back(move.second);
    motion->delta_.resize(count);
    motion->knobs_.resize(knobs.size());
    return motion;
} catch (const std::exception& e) {
    error = e.what();
    return nullptr;
}

std::unique_ptr<EqMotion> EqMotion::lane() const {
    auto lane = std::make_unique<EqMotion>(*this);
    lane->active_.reserve(conductance_.size());
    lane->step_.reserve(static_cast<int>(state_.size()));
    return lane;
}

void EqMotion::start(std::span<const double> taps) noexcept {
    std::ranges::fill(state_, 0.);
    if (!state_.empty())
        state_.back() = 1.;
    past_.fill(0.);
    taps_.fill(0.);
    taps_.back() = 1.;
    if (taps.size() == warpTaps)
        std::ranges::copy(taps, taps_.begin());
    bin_ = 0, gliding_ = 0;
    since_ = wait_ = 0;
    turned_ = stale_ = true;
}

void EqMotion::turn(std::span<const double> knobs) noexcept {
    if (knobs.size() != knobs_.size() || std::ranges::equal(knobs, knobs_))
        return;
    std::ranges::copy(knobs, knobs_.begin());
    turned_ = stale_ = true;
}

void EqMotion::refresh() noexcept {
    active_.clear();
    for (size_t k = 0; k < dials_.size(); ++k) {
        auto& dial = dials_[k];
        if (knobs_[k] == dial.at.position)
            continue;
        std::array<double, 5> ohms{};
        if (dial.at.varRes)
            ohms[0] = wdf::VarRes::resistance(dial.rheostat.maxResistance, knobs_[k], dial.rheostat.taper, dial.rheostat.taperMid);
        else
            dial.pot.position = std::clamp(knobs_[k], 0., 1.), ohms = dial.pot.segments();
        for (size_t i = 0; i < dial.ports; ++i)
            if (const double delta = 1. / ohms[i] - conductance_[dial.port + i]; delta != 0.) {
                delta_[active_.size()] = delta;
                active_.push_back(dial.port + i);
            }
    }
    const size_t m = active_.size(), n = states_;
    since_ = 0;
    wait_ = m > 8 || m * m * m / 3 + (n + 2) * (m * m + (n + 1) * m) > 25000 ? 128 : 32;
    if (std::exchange(turned_, false) && states_ > 0)
        fold();
    if (ratio_.empty())
        stale_ = false;
    else
        correct();
}

// The moved ports' currents by the states, the input and 1, put back into the step.
void EqMotion::fold() noexcept {
    const size_t m = active_.size(), count = conductance_.size(), inputs = states_ + 1, columns = inputs + 1, width = inputs + count;
    const auto at = [&](size_t row, size_t column) { return matrix_[row * width + column]; };
    for (size_t i = 0; i < m; ++i)
        for (size_t j = 0; j < m; ++j)
            factors_[i * m + j] = (i == j ? 1. : 0.) + delta_[i] * at(inputs + active_[i], inputs + active_[j]);
    if (m > 0 && !wdf::detail::factorLUData(factors_.data(), pivots_.data(), static_cast<int>(m)))
        return; // the last position plays on
    for (size_t c = 0; c < columns; ++c) {
        double* const current = &currents_[c * count];
        for (size_t i = 0; i < m; ++i) current[i] = -delta_[i] * (c < inputs ? at(inputs + active_[i], c) : standing_[active_[i]]);
        if (m > 0)
            wdf::detail::solveLUData(factors_.data(), pivots_.data(), current, static_cast<int>(m));
        for (size_t row = 0; row < inputs; ++row) {
            double sum = c < inputs ? at(row, c) : 0.;
            for (size_t i = 0; i < m; ++i) sum += at(row, inputs + active_[i]) * current[i];
            folded_[row * columns + c] = sum;
        }
    }
    step_.assign(folded_, static_cast<int>(columns));
}

// As `EqLight::warpCorrection`, on fewer bins. Many knobs at once take several refreshes to get through them.
void EqMotion::correct() noexcept {
    if (gliding_ > 0)
        return;
    if (bin_ == 0)
        stale_ = false;
    using Complex = std::complex<double>;
    const size_t m = active_.size(), across = conductance_.size() + 1, width = m + 1;
    const auto times = [](Complex x, Complex y) { return Complex{x.real() * y.real() - x.imag() * y.imag(), x.real() * y.imag() + x.imag() * y.real()}; };
    const auto over = [&](Complex x, Complex y) { return times(x, std::conj(y)) / std::norm(y); };
    const auto power = [&](size_t rate) {
        const auto* const h = transfers_->data() + (rate * (bins + 1) + bin_) * across * across;
        const auto at = [&](size_t r, size_t c) { return Complex(h[r * across + c]); };
        // (I + delta Z) i = -delta v, the ports' currents in the last column.
        for (size_t i = 0; i < m; ++i) {
            for (size_t j = 0; j < m; ++j) loaded_[i * width + j] = (i == j ? 1. : 0.) + delta_[i] * at(active_[i] + 1, active_[j] + 1);
            loaded_[i * width + m] = -delta_[i] * at(active_[i] + 1, 0);
        }
        for (size_t k = 0; k < m; ++k) {
            size_t pivot = k;
            for (size_t i = k + 1; i < m; ++i)
                if (std::norm(loaded_[i * width + k]) > std::norm(loaded_[pivot * width + k])) pivot = i;
            for (size_t j = k; j < width; ++j) std::swap(loaded_[k * width + j], loaded_[pivot * width + j]);
            for (size_t i = k + 1; i < m; ++i) {
                const Complex f = over(loaded_[i * width + k], loaded_[k * width + k]);
                for (size_t j = k; j < width; ++j) loaded_[i * width + j] -= times(f, loaded_[k * width + j]);
            }
        }
        Complex out = at(0, 0);
        for (size_t i = m; i-- > 0;) {
            Complex sum = loaded_[i * width + m];
            for (size_t j = i + 1; j < m; ++j) sum -= times(loaded_[i * width + j], loaded_[j * width + m]);
            loaded_[i * width + m] = over(sum, loaded_[i * width + i]);
            out += times(at(0, active_[i] + 1), loaded_[i * width + m]);
        }
        return std::norm(out);
    };
    for (size_t work = 0; bin_ <= bins && work < 15000; ++bin_, work += (m + 2) * (m + 2) * (m + 2)) {
        const double log = .5 * std::log(power(0) / power(1));
        ratio_[bin_] = std::isfinite(log) ? std::clamp(log, -std::log(4.), std::log(4.)) : 0.;
    }
    if (bin_ <= bins)
        return;
    bin_ = 0;
    cepstrum_.apply(ratio_);
    // The minimum phase response from its cepstrum, a sample at a time (Oppenheim and Schafer).
    std::array<double, warpTaps> impulse, slope;
    impulse[0] = std::exp(cepstrum_.out[0]);
    for (size_t n = 1; n < warpTaps; ++n) {
        slope[n] = static_cast<double>(n) * cepstrum_.out[n];
        double sum = 0.;
        for (size_t k = 1; k <= n; ++k) sum += slope[k] * impulse[n - k];
        impulse[n] = sum / static_cast<double>(n);
    }
    gliding_ = warpTaps;
    for (size_t tap = 0; tap < warpTaps; ++tap) {
        const double fade = tap < warpTaps * 3 / 4 ? 1. : .5 + .5 * std::cos(std::numbers::pi * static_cast<double>(tap + 1 - warpTaps * 3 / 4) / (warpTaps / 4));
        auto& now = taps_[warpTaps - 1 - tap];
        glide_[warpTaps - 1 - tap] = (impulse[tap] * fade - now) / gliding_;
    }
}

double EqMotion::play(double volts) noexcept {
    if (++since_ >= wait_ && (turned_ || stale_ || bin_ > 0))
        refresh();
    if (states_ > 0) {
        state_[states_] = volts - inputDc_;
        step_.apply(state_);
        std::copy_n(step_.out.begin(), states_, state_.begin());
        const size_t poles = states_ - low_.size();
        for (size_t i = 0; i < low_.size(); ++i) state_[poles + i] = std::clamp(state_[poles + i], low_[i], high_[i]);
        volts = step_.out[states_];
    }
    past_[at_] = past_[at_ + warpTaps] = volts;
    at_ = (at_ + 1) % warpTaps;
    if (gliding_ > 0) {
        --gliding_;
        for (size_t i = 0; i < warpTaps; ++i) taps_[i] += glide_[i];
    }
    // The oldest sample meets the first tap. Four sums, so the compiler takes them together.
    std::array<double, 4> sum{};
    for (size_t i = 0; i < warpTaps; i += 4)
        for (size_t lane = 0; lane < 4; ++lane) sum[lane] += taps_[i + lane] * past_[at_ + i + lane];
    return outputDc_ + sum[0] + sum[1] + sum[2] + sum[3];
}

} // namespace livewdf

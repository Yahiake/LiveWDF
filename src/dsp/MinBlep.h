#pragma once

// Brandt's minimum-phase band-limited step (ICMC 2001), inserted as VCV Fundamental's VCO does: a step that happened
// a fraction of a sample ago adds the table's residual (band-limited step minus ideal step) to the coming samples.
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <numbers>
#include <vector>

namespace wdf {

class MinBlep {
public:
    static constexpr int kZeros = 16, kOver = 32, kTaps = 2 * kZeros;

    /// Add a step of `jump` that happened `late` samples (0..1) before the sample `next` returns.
    void insert(double late, double jump) noexcept {
        const auto& r = residual();
        for (int k = 0; k < kTaps; ++k) {
            const double at = (late + k) * kOver;
            const auto i = static_cast<size_t>(at);
            if (i + 1 >= r.size())
                break;
            const double w = at - static_cast<double>(i);
            ring_[(pos_ + static_cast<size_t>(k)) % kTaps] += jump * (r[i] + w * (r[i + 1] - r[i]));
        }
    }

    double next(double sample) noexcept {
        const double out = sample + ring_[pos_];
        ring_[pos_] = 0.0;
        pos_ = (pos_ + 1) % kTaps;
        return out;
    }

private:
    static void fft(std::vector<std::complex<double>>& x, bool inverse) {
        const size_t n = x.size();
        for (size_t i = 1, j = 0; i < n; ++i) {
            size_t bit = n >> 1;
            for (; j & bit; bit >>= 1)
                j ^= bit;
            j ^= bit;
            if (i < j)
                std::swap(x[i], x[j]);
        }
        for (size_t len = 2; len <= n; len <<= 1) {
            const auto w = std::polar(1.0, (inverse ? 2.0 : -2.0) * std::numbers::pi / static_cast<double>(len));
            for (size_t i = 0; i < n; i += len) {
                std::complex<double> wk = 1.0;
                for (size_t k = 0; k < len / 2; ++k, wk *= w) {
                    const auto a = x[i + k], b = x[i + k + len / 2] * wk;
                    x[i + k] = a + b;
                    x[i + k + len / 2] = a - b;
                }
            }
        }
        if (inverse)
            for (auto& v : x)
                v /= static_cast<double>(n);
    }

    // Windowed sinc, made minimum phase through the real cepstrum, integrated to a step, minus the ideal step.
    static const std::vector<double>& residual() {
        static const std::vector<double> table = [] {
            constexpr int n = kTaps * kOver;
            std::vector<std::complex<double>> x(8 * n);
            for (int i = 0; i <= n; ++i) {
                const double t = static_cast<double>(i - n / 2) / kOver, p = 2.0 * std::numbers::pi * i / n;
                const double sinc = t == 0.0 ? 1.0 : std::sin(std::numbers::pi * t) / (std::numbers::pi * t);
                x[static_cast<size_t>(i)] = sinc * (0.35875 - 0.48829 * std::cos(p) + 0.14128 * std::cos(2 * p) - 0.01168 * std::cos(3 * p));
            }
            fft(x, false);
            for (auto& v : x)
                v = std::log(std::max(std::abs(v), 1e-30));
            fft(x, true);
            const size_t half = x.size() / 2;
            for (size_t i = 1; i < x.size(); ++i)
                x[i] = i < half ? 2.0 * x[i].real() : i == half ? x[i].real() : 0.0;
            x[0] = x[0].real();
            fft(x, false);
            for (auto& v : x)
                v = std::exp(v);
            fft(x, true);
            std::vector<double> step(static_cast<size_t>(n) + 1);
            double sum = 0.0;
            for (size_t i = 0; i < step.size(); ++i)
                step[i] = sum += x[i].real();
            for (auto& v : step)
                v = v / sum - 1.0;
            return step;
        }();
        return table;
    }

    std::array<double, kTaps> ring_{};
    size_t pos_ = 0;
};

}  // namespace wdf

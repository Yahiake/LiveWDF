#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

namespace livewdf {

/// Every Lite is fitted at this rate. At another host rate its per-sample coefficients move there once, at load.
inline constexpr double fittedRate = 48000.;

/// A one-pole's state weight per sample at `rate`, for the same time constant.
inline double pole(double alpha, double rate) {
    return std::pow(std::max(alpha, 0.), fittedRate / rate);
}

/// A b/a biquad at `rate`: z^-1 at the fitted rate is the allpass (k + z^-1) / (1 + k z^-1) at `rate`, warped to keep the
/// section's centre in place. As tan(pi f / rate) the centre is the geometric mean of its poles' and zeros' natural
/// frequencies (the poles' alone when the zeros sit at DC or Nyquist), so an RBJ section lands on the RBJ design at `rate`.
template <typename Biquad>
void moveBiquad(Biquad& section, double rate) {
    const auto tan2 = [](double p0, double p1, double p2) { return (p0 + p1 + p2) / (p0 - p1 + p2); };
    const double poles = tan2(1., section.a1, section.a2), zeros = tan2(section.b0, section.b1, section.b2);
    double c = rate / fittedRate;
    if (poles > 0.) {
        const double centre = std::pow(zeros > 0. && std::isfinite(zeros) ? poles * zeros : poles * poles, .25);
        const double hz = std::clamp(fittedRate / std::numbers::pi * std::atan(centre), 1., .45 * rate);
        c = std::tan(std::numbers::pi * hz / fittedRate) / std::tan(std::numbers::pi * hz / rate);
    }
    const double k = (1. - c) / (1. + c);
    const auto map = [k](double p0, double p1, double p2) {
        return std::array{p0 + k * p1 + k * k * p2, 2. * k * (p0 + p2) + (1. + k * k) * p1, k * k * p0 + k * p1 + p2};
    };
    const auto b = map(section.b0, section.b1, section.b2), a = map(1., section.a1, section.a2);
    section.b0 = b[0] / a[0];
    section.b1 = b[1] / a[0];
    section.b2 = b[2] / a[0];
    section.a1 = a[1] / a[0];
    section.a2 = a[2] / a[0];
}

/// FIR taps, newest sample first, at `rate`: tap n delays n fitted samples, so it becomes a windowed-sinc delay of
/// n * rate / fittedRate samples. What spills past either end of the new kernel folds onto it, so the DC gain stays.
/// Going up the sinc cuts at the fitted Nyquist, or the kernel would mirror its passband above it.
/// Returns the new kernel size.
template <std::size_t Size>
int resampleTaps(std::array<float, Size>& taps, int size, double rate) {
    constexpr int reach = 16;
    const double ratio = rate / fittedRate;
    const double cut = std::min(1., 1. / ratio);
    const int resized = std::min(static_cast<int>(std::ceil(size * ratio)), static_cast<int>(Size));
    std::array<double, Size> moved{};
    for (int n = 0; n < size; ++n) {
        const double at = n * ratio;
        const int first = static_cast<int>(std::floor(at)) - reach + 1;
        std::array<double, 2 * reach> weights{};
        double total = 0.;
        for (int k = 0; k < 2 * reach; ++k) {
            const double x = std::numbers::pi * (first + k - at);
            weights[static_cast<std::size_t>(k)] = (x == 0. ? 1. : std::sin(x * cut) / (x * cut)) * (.5 + .5 * std::cos(x / reach));
            total += weights[static_cast<std::size_t>(k)];
        }
        for (int k = 0; k < 2 * reach; ++k)
            moved[static_cast<std::size_t>(std::clamp(first + k, 0, resized - 1))] +=
                taps[static_cast<std::size_t>(n)] * weights[static_cast<std::size_t>(k)] / total;
    }
    std::ranges::transform(moved, taps.begin(), [](double tap) { return static_cast<float>(tap); });
    return resized;
}

} // namespace livewdf

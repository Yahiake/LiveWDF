#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <span>
#include <utility>
#include <vector>

namespace wdf {

/// A function sampled at lo + k / scale: straight lines between the knots, or a cubic Hermite (`fill`'s cubic)
/// continued on the end tangents. `Values` owns the knots (std::vector) or reads them where they live (std::span: a
/// player's fixed array, a fitter's parameters).
template <class T = double, class Values = std::vector<T>>
struct UniformTable {
    /// One cubic segment in a cache line: the value and change per knot spacing at its start, and the Hermite terms.
    struct alignas(4 * sizeof(T)) Cubic { T p, m, c, d; };
    T lo = 0, scale = 1;
    Values value;
    std::vector<Cubic> hermite;

    /// Straight lines through `value` spread evenly over [from, to].
    static UniformTable over(Values value, T from, T to) { return {from, static_cast<T>(value.size() - 1) / (to - from), std::move(value), {}}; }

    T hi() const noexcept { return lo + static_cast<T>(value.size() - 1) / scale; }

    /// Load time: samples f(x, slope&) over [from, to], doubling the knots until the worst error at the
    /// segment midpoints is within `tolerance`, stops falling (rounding in f, which more knots cannot beat)
    /// or `maxKnots` is reached, and returns that worst error.
    template <class F>
    T fill(F&& f, T from, T to, T tolerance, bool cubic, int maxKnots = 1 << 20) {
        T previous = std::numeric_limits<T>::infinity();
        for (int segments = 16;; segments *= 2) {
            lo = from;
            scale = static_cast<T>(segments) / (to - from);
            value.resize(segments + 1);
            std::vector<T> slope(cubic ? segments + 1 : 0);
            T derivative, worst = 0;
            for (int k = 0; k <= segments; ++k) {
                value[k] = f(from + static_cast<T>(k) / scale, derivative);
                if (cubic) slope[k] = derivative / scale;
            }
            hermite.clear();
            for (int k = 0; k < static_cast<int>(slope.size()); ++k) {
                const T p0 = value[k], m0 = slope[k], p1 = k < segments ? value[k + 1] : p0, m1 = k < segments ? slope[k + 1] : m0;
                hermite.push_back({p0, m0, 3 * (p1 - p0) - 2 * m0 - m1, m0 + m1 - 2 * (p1 - p0)});
            }
            for (int k = 0; k < segments; ++k) {
                const T x = from + (static_cast<T>(k) + T(.5)) / scale;
                worst = std::max(worst, std::abs(at(x) - f(x, derivative)));
            }
            if (!(worst > tolerance) || !(worst < previous) || 2 * segments + 1 > maxKnots) return worst;
            previous = worst;
        }
    }

    T at(T x) const noexcept {
        T derivative;
        return at(x, derivative);
    }
    T at(T x, T& derivative) const noexcept {
        const T q = (x - lo) * scale;
        const int k = segment(q);
        const T t = q - static_cast<T>(k);
        if (hermite.empty()) {
            const T p0 = value[k], p1 = value[k + 1];
            derivative = (p1 - p0) * scale;
            return p0 + t * (p1 - p0);
        }
        if (!(t > 0) || t >= 1) {
            const int end = t >= 1 ? k + 1 : k;
            derivative = hermite[end].m * scale;
            return hermite[end].p + hermite[end].m * (q - static_cast<T>(end));
        }
        const Cubic& s = hermite[k];
        derivative = (s.m + t * (2 * s.c + 3 * t * s.d)) * scale;
        return s.p + t * (s.m + t * (s.c + t * s.d));
    }

    /// Straight lines only: adds w times at(x)'s derivatives by the knots, 1 - t and t on the two around x, into g.
    template <class G> void spread(T x, T w, G* g) const noexcept {
        const T q = (x - lo) * scale;
        const int k = segment(q);
        const T t = q - static_cast<T>(k);
        g[k] += w * (1 - t), g[k + 1] += w * t;
    }

    /// The segment q lies on, the end ones continued past the ends; min and max in this order send NaN to 0.
    int segment(T q) const noexcept { return static_cast<int>(std::min(std::max(T(0), q), static_cast<T>(value.size() - 2))); }
};

template <class T> using UniformTableView = UniformTable<T, std::span<const T>>;

} // namespace wdf

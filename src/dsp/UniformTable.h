#pragma once

#include <algorithm>
#include <cmath>
#include <span>
#include <utility>
#include <vector>

namespace wdf {

/// A function sampled at lo + k / scale: straight lines between the knots, a cubic Hermite (`fill`'s cubic) continued
/// on the end tangents, or (`monotone`) the knots' own monotone cubic Hermite: Fritsch-Butland harmonic-mean slopes
/// as PCHIP's on even spacing, the end secants at the ends, so past the ends it is the straight lines'. `Values` owns the knots (std::vector) or reads them where they live (std::span: a
/// player's fixed array, a fitter's parameters).
template <class T = double, class Values = std::vector<T>>
struct UniformTable {
    /// One cubic segment in a cache line: the value and change per knot spacing at its start, and the Hermite terms.
    struct alignas(4 * sizeof(T)) Cubic { T p, m, c, d; };
    T lo = 0, scale = 1;
    Values value;
    std::vector<Cubic> hermite;
    bool monotone = false;

    /// Straight lines through `value` spread evenly over [from, to].
    static UniformTable over(Values value, T from, T to) { return {from, static_cast<T>(value.size() - 1) / (to - from), std::move(value), {}, false}; }

    T hi() const noexcept { return lo + static_cast<T>(value.size() - 1) / scale; }

    /// Load time: samples f(x, slope&) over [from, to], doubling the knots until the worst error at the
    /// segment midpoints is within `tolerance` or within f's own rounding, which more knots cannot beat
    /// (1e-12 of its largest value), or `maxKnots` is reached, and returns that worst error.
    template <class F>
    T fill(F&& f, T from, T to, T tolerance, bool cubic, int maxKnots = 1 << 20) {
        for (int segments = 16;; segments *= 2) {
            lo = from;
            scale = static_cast<T>(segments) / (to - from);
            value.resize(segments + 1);
            std::vector<T> slope(cubic ? segments + 1 : 0);
            T derivative, worst = 0, peak = 0;
            for (int k = 0; k <= segments; ++k) {
                value[k] = f(from + static_cast<T>(k) / scale, derivative);
                peak = std::max(peak, std::abs(value[k]));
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
            if (!(worst > std::max(tolerance, T(1e-12) * peak)) || 2 * segments + 1 > maxKnots) return worst;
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
        if (hermite.empty() && (!monotone || !(t >= 0) || t >= 1)) {
            const T p0 = value[k], p1 = value[k + 1];
            derivative = (p1 - p0) * scale;
            return p0 + t * (p1 - p0);
        }
        if (hermite.empty()) {
            T da, db;
            const T p0 = value[k], p1 = value[k + 1], m0 = slope(k, da, db), m1 = slope(k + 1, da, db);
            const T c = 3 * (p1 - p0) - 2 * m0 - m1, d = m0 + m1 - 2 * (p1 - p0);
            derivative = (m0 + t * (2 * c + 3 * t * d)) * scale;
            return p0 + t * (m0 + t * (c + t * d));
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

    /// Straight lines or monotone: adds w times at(x)'s derivatives by the knots into g.
    template <class G> void spread(T x, T w, G* g) const noexcept {
        const T q = (x - lo) * scale;
        const int k = segment(q);
        const T t = q - static_cast<T>(k);
        if (!monotone || !(t >= 0) || t >= 1) {
            g[k] += w * (1 - t), g[k + 1] += w * t;
            return;
        }
        const T t2 = t * t, t3 = t2 * t, h10 = w * (t3 - 2 * t2 + t), h11 = w * (t3 - t2);
        g[k] += w * (2 * t3 - 3 * t2 + 1), g[k + 1] += w * (3 * t2 - 2 * t3);
        T da0, db0, da1, db1;
        slope(k, da0, db0), slope(k + 1, da1, db1);
        const auto secant = [&](int j, T by) { g[j] -= by, g[j + 1] += by; };  // d(value[j + 1] - value[j])
        if (k > 0)
            secant(k - 1, h10 * da0);
        secant(k, h10 * db0 + h11 * da1);
        if (k + 2 < static_cast<int>(value.size()))
            secant(k + 1, h11 * db1);
    }

    /// The monotone slope at knot j per knot spacing, and its derivatives by the secants before (da) and after (db) it.
    T slope(int j, T& da, T& db) const noexcept {
        const int last = static_cast<int>(value.size()) - 1;
        const T a = j > 0 ? value[j] - value[j - 1] : 0, b = j < last ? value[j + 1] - value[j] : 0;
        da = j == last, db = j == 0;
        if (j == 0 || j == last)
            return a + b;
        if (!(a * b > 0)) {
            da = db = 0;
            return 0;
        }
        const T s = a + b;
        da = 2 * b * b / (s * s), db = 2 * a * a / (s * s);
        return 2 * a * b / s;
    }

    /// The segment q lies on, the end ones continued past the ends; min and max in this order send NaN to 0.
    int segment(T q) const noexcept { return static_cast<int>(std::min(std::max(T(0), q), static_cast<T>(value.size() - 2))); }
};

template <class T> using UniformTableView = UniformTable<T, std::span<const T>>;

} // namespace wdf

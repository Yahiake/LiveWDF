#pragma once

// A net's trial for the tube solve, offered once per sample at outer step `after`: from the ten law ports' residual,
// Newton step, trial and voltages it places a trial of its own, and a second output says whether that one saves work.

#include "wdf/DenseTopology.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace wdf::solver {

struct Rescue {
    static constexpr int ports = 10, inputs = 4 * ports, hidden = 8;
    enum Gate { Always, Head, Residual, Never };
    std::array<int, ports> row{};
    int after = -1, gate = Head;
    float least = 0.f;  ///< a first residual under this converges by itself
    alignas(32) float scale[inputs], mu[inputs], sd[inputs], w1[inputs][hidden], b1[hidden], w2[hidden][ports], b2[ports],
        out[ports], smu[hidden], ssd[hidden], s1[hidden][hidden], sb1[hidden], s2[hidden], sb2[1];
    long long ran = 0, used = 0;
    bool took = false;
    std::vector<double> v, i, J, F;

    /// The ten law ports of two triodes and two pentodes.
    bool bind(const std::vector<RootDevice>& devices, int K) {
        size_t p = 0;
        for (const auto& d : devices)
            for (int k = 0; k < activePortCount(d); ++k, ++p)
                if (p < row.size())
                    row[p] = activePort(d, k);
        v.resize(size_t(K)), i.resize(size_t(K)), F.resize(size_t(K)), J.resize(size_t(K) * size_t(K));
        return p == row.size();
    }

    bool load(const std::string& text) {
        std::istringstream in(text);
        std::string key;
        const auto read = [&](const char* name, float* to, size_t n, size_t stride = 1, size_t rows = 1) {
            if (!(in >> key) || key != name)
                return false;
            for (size_t r = 0; r < rows; ++r)
                for (size_t c = 0; c < n; ++c)
                    if (!(in >> to[c * stride + r]))
                        return false;
            return true;
        };
        int at = 0;
        if (!(in >> key >> at >> least) || key != "rescuenet" || !read("scale", scale, inputs) || !read("mu", mu, inputs) ||
            !read("sd", sd, inputs) || !read("w1", w1[0], inputs, hidden, hidden) || !read("b1", b1, hidden) ||
            !read("w2", w2[0], hidden, ports, ports) || !read("b2", b2, ports) || !read("out", out, ports) ||
            !read("smu", smu, hidden) || !read("ssd", ssd, hidden) || !read("s1", s1[0], hidden, hidden, hidden) ||
            !read("sb1", sb1, hidden) || !read("s2", s2, hidden) || !read("sb2", sb2, 1))
            return false;
        after = at;
        return true;
    }

    template<size_t I, size_t O>
    static void dense(const float* x, const float (&w)[I][O], const float (&b)[O], float* y) noexcept {
        alignas(32) float sum[O];  // its own array: `y` may alias the weights, which stops the vectoriser
        std::copy_n(b, O, sum);
        for (size_t a = 0; a < I; ++a)
            for (size_t c = 0; c < O; ++c)
                sum[c] += x[a] * w[a][c];
        std::copy_n(sum, O, y);
    }

    /// `to`: the net's correction to the drives `RootNewton::tubeDrives` takes from the plain trial. `x`: residual, Newton step,
    /// those drives minus v, v. Returns the head's score, a saving when positive. Inputs and corrections run through Mitchell's
    /// piecewise linear log2 and its inverse.
    float infer(const float* x, float* to) const noexcept {
        alignas(32) float z[inputs], h[hidden], y[ports], g[hidden];
        for (int k = 0; k < inputs; ++k) {
            const float u = x[k] * scale[k];
            const float m = static_cast<float>(std::bit_cast<std::int32_t>(1.f + std::abs(u)) - 0x3f800000) * 0x1p-23f;
            z[k] = (std::copysign(m, u) - mu[k]) * sd[k];
        }
        dense(z, w1, b1, h);
        for (float& a : h)
            a = std::max(a, .1f * a);
        dense(h, w2, b2, y);
        for (int p = 0; p < ports; ++p)
            to[p] = out[p] * std::copysign(std::bit_cast<float>(static_cast<std::int32_t>(std::min(std::abs(y[p]), 20.f) * 0x1p23f) + 0x3f800000) - 1.f, y[p]);
        for (int k = 0; k < hidden; ++k)
            h[k] = (h[k] - smu[k]) * ssd[k];
        dense(h, s1, sb1, g);
        float saving = sb2[0];
        for (int k = 0; k < hidden; ++k)
            saving += std::max(g[k], 0.f) * s2[k];
        return saving;
    }

    /// Corrects the drives in `v`, false when the head expects no saving from it.
    bool propose(const double* at, const double* residual, const double* newton) noexcept {
        alignas(32) float x[inputs], to[ports];
        for (size_t p = 0; p < row.size(); ++p) {
            const int r = row[p];
            x[p] = float(residual[r]), x[ports + p] = float(newton[r]), x[2 * ports + p] = float(v[size_t(r)] - at[r]), x[3 * ports + p] = float(at[r]);
        }
        ++ran;
        const float saving = infer(x, to);
        if (gate == Never || (gate == Head && !(saving > 0.f)))
            return false;
        for (size_t p = 0; p < row.size(); ++p)
            v[size_t(row[p])] += double(to[p]);
        return true;
    }

    /// Training rows: the ten ports at the first and the fourth outer step of a solve, and its root with the root's drives.
    struct Log {
        std::FILE *rows = nullptr, *cost = nullptr;
        int piece = 0;
        bool pending[2]{};
        std::array<std::array<float, 64>, 2> at;
    } log;

    void stand(int which, const double* at, const double* residual, const double* newton, const double* drive) noexcept {
        auto& x = log.at[size_t(which)];
        size_t n = 4;
        for (const auto* part : {at, residual, newton, drive})
            for (int r : row)
                x[n++] = float(part[r]);
        log.pending[which] = true;
    }

    /// Every sample's outer steps, 256 more where the net's trial was taken, and evaluations; rows of every solve over five steps and of one easy one in sixteen.
    void record(long long sample, int steps, long long evals, bool converged, const double* root, const double* drive) {
        const std::uint16_t cost[] = {std::uint16_t(log.piece), std::uint16_t(sample), std::uint16_t(steps + (std::exchange(took, false) ? 256 : 0)), std::uint16_t(evals)};
        std::fwrite(cost, sizeof(cost[0]), 4, log.cost);
        for (size_t w = 0; w < 2; ++w) {
            if (!std::exchange(log.pending[w], false) || !log.rows || (steps <= 5 && sample % 16))
                continue;
            auto& x = log.at[w];
            x[0] = float(log.piece), x[1] = float(sample), x[2] = float(converged ? steps : -steps), x[3] = float(3 * w);
            for (size_t p = 0; p < row.size(); ++p)
                x[44 + p] = float(drive[row[p]]), x[54 + p] = float(root[row[p]]);
            std::fwrite(x.data(), sizeof(float), x.size(), log.rows);
        }
    }
};

}  // namespace wdf::solver

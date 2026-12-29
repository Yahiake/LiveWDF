#pragma once

// Four tube codes share the same two layers. Their mean predicts whether replacing the next Newton step pays.
#include "wdf/DenseTopology.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <string>

namespace wdf::solver {

struct SolveNet {
    static constexpr int after = 3;
    int row[10];
    struct Normalisers { float scale[30], mu[30], sd[30]; } input;
    struct Weights {
        float w1[10][8], b1[8], w2[16][8], b2[8], w3[8][3], b3[3];
    } net;
    float lo = 0.f, span = 1.f;  ///< the start is v + (lo + span * sigmoid) * step
    float smu[8], ssd[8], s1[8][8], sb1[8], s2[8][1], sb2[1];

    bool bind(const std::vector<RootDevice>& devices) {
        if (devices.size() != 4)
            return false;
        int p = 0;
        for (const auto& d : devices) {
            const bool triode = p < 4;
            if (d.kind != (triode ? DeviceKind::Triode : DeviceKind::Pentode) || d.numActiveRows != (triode ? 2 : 3))
                return false;
            for (int k = 0; k < d.numActiveRows; ++k)
                row[p++] = activePort(d, k);
        }
        return true;
    }

    bool load(const std::string& text, bool tune = false) {
        std::istringstream in(text);
        in.imbue(std::locale::classic());
        std::string key;
        const auto read = [&](const char* name, auto& values) {
            if (!(in >> key) || key != name)
                return false;
            for (float& x : values)
                if (!(in >> x) || !std::isfinite(x))
                    return false;
            return true;
        };
        const auto matrix = [&]<size_t I, size_t O>(const char* name, float (&w)[I][O]) {
            size_t i, o;
            if (!(in >> key >> o >> i) || key != name || i != I || o != O)
                return false;
            for (size_t r = 0; r < O; ++r)
                for (auto& col : w)
                    if (!(in >> col[r]) || !std::isfinite(col[r]))
                        return false;
            return true;
        };
        const auto positive = [](float x) { return x > 0; };
        int version;
        if (!(in >> key >> version) || key != "solvenet" || (version != 2 && version != 3) ||
            !read("scale", input.scale) || !read("mu", input.mu) || !read("sd", input.sd) ||
            !std::ranges::all_of(input.scale, positive) || !std::ranges::all_of(input.sd, positive))
            return false;
        if (version == 3)  // a long solve's root is often behind or well past the step
            lo = -1.f, span = 4.f;
        if (tune && (in >> std::ws).eof())
            return true;
        if (!matrix("w1", net.w1) || !read("b1", net.b1) || !matrix("w2", net.w2) ||
            !read("b2", net.b2) || !matrix("w3", net.w3) || !read("b3", net.b3))
            return false;
        return tune || (read("smu", smu) && read("ssd", ssd) && std::ranges::all_of(ssd, positive) &&
            matrix("s1", s1) && read("sb1", sb1) && matrix("s2", s2) && read("sb2", sb2));
    }

    template<size_t I, size_t O>
    static void dense(const float* x, const float (&w)[I][O], const float (&b)[O], float* y) noexcept {
        std::copy_n(b, O, y);
        for (size_t i = 0; i < I; ++i)
            for (size_t j = 0; j < O; ++j)
                y[j] += x[i] * w[i][j];
    }

    // Only the ten law ports move. A declined estimate leaves the ordinary Newton pass untouched.
    bool start(double* v, const double* prev, const double* F, const double* d) const noexcept {
        float x[4][10]{}, h[4][16]{}, code[4][8], mean[8]{}, gate[8], saving;
        constexpr int first[] = {0, 2, 4, 7, 10};
        for (int t = 0; t < 4; ++t) {
            x[t][9] = float(t >= 2);
            for (int p = first[t]; p < first[t+1]; ++p) {
                const int r = row[p];
                const double a[] = {F[r], d[r], v[r] - prev[r]};
                for (int j = 0; j < 3; ++j) {
                    const int i = j * 10 + p;
                    const float u = static_cast<float>(a[j]) / input.scale[i];
                    const float m = static_cast<float>(std::bit_cast<int32_t>(1.f + std::abs(u)) - 0x3f800000) * 0x1p-23f;
                    x[t][3*j + p - first[t]] = (std::copysign(m, u) - input.mu[i]) / input.sd[i];
                }
            }
            dense(x[t], net.w1, net.b1, h[t]);
            for (int i = 0; i < 8; ++i) {
                h[t][i] = std::max(h[t][i], .1f * h[t][i]);
                mean[i] += .25f * h[t][i];
            }
        }
        for (int t = 0; t < 4; ++t) {
            std::copy_n(mean, 8, h[t]+8);
            dense(h[t], net.w2, net.b2, code[t]);
            for (float& z : code[t])
                z = std::max(z, .1f*z);
        }
        for (int i = 0; i < 8; ++i)
            mean[i] = (.25f * (code[0][i]+code[1][i]+code[2][i]+code[3][i]) - smu[i]) / ssd[i];
        dense(mean, s1, sb1, gate);
        for (float& g : gate)
            g = std::max(0.f, g);
        dense(gate, s2, sb2, &saving);
        if (!(saving > 0.f))
            return false;
        for (int t = 0; t < 4; ++t) {
            float y[3];
            dense(code[t], net.w3, net.b3, y);
            for (int p = first[t]; p < first[t+1]; ++p)
                v[row[p]] += d[row[p]] * (lo + span / (1.f + std::exp(-y[p - first[t]])));
        }
        return true;
    }
};

}  // namespace wdf::solver

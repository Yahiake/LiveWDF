#pragma once

// A power section's step-fraction net (`<power Lite>.solvenet`, one per amp). Where the Newton pass from the linearised
// start misses after three steps, it maps the residual F, the Newton step d there and the move from the last root on
// the ten law ports to one fraction of d per port. Fitted on replayed solves (power-table-replay-2026-12-19, AGENT D):
// Mitchell's signed log2 of each input over its scale, standardised, one leaky-ReLU layer of 8, a sigmoid per port.

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace wdf::solver {

struct SolveNet {
    static constexpr int ports = 10, inputs = 3 * ports, hidden = 8, passSteps = 3;
    std::array<size_t, ports> rows{};  // the root rows of the law ports: triode plate and grid, pentode plate, grid, screen
    // Weights stored input-major so every layer's inner loop runs over its outputs and vectorises without reassociation.
    alignas(32) std::array<float, inputs> scale{}, mu{}, sd{};
    alignas(32) std::array<float, inputs * hidden> w1{};
    alignas(32) std::array<float, hidden> b1{};
    alignas(32) std::array<float, hidden * ports> w2{};
    alignas(32) std::array<float, ports> b2{};

    bool parse(const std::string& text) {
        std::map<std::string, std::vector<double>> field;
        std::istringstream lines(text);
        for (std::string line; std::getline(lines, line);) {
            std::istringstream words(line);
            std::string key;
            if (!(words >> key) || key[0] == '#')
                continue;
            auto& values = field[key];
            for (double value; words >> value;)
                values.push_back(value);
        }
        const auto is = [&](const char* key, std::vector<double> values) { return field[key] == values; };
        const auto fill = [&](const char* key, size_t skip, auto& to, int columns) {
            const auto& values = field[key];
            if (values.size() != skip + to.size())
                return false;
            const int rows = static_cast<int>(to.size()) / columns;
            for (int o = 0; o < rows; ++o)
                for (int i = 0; i < columns; ++i)
                    to[static_cast<size_t>(i * rows + o)] = static_cast<float>(values[skip + static_cast<size_t>(o * columns + i)]);
            return true;
        };
        return is("solvenet", {1}) && is("ports", {ports}) && is("x", {passSteps}) && is("safety", {12}) &&
               fill("scale", 0, scale, 1) && fill("mu", 0, mu, 1) && fill("sd", 0, sd, 1) &&
               field["w1"].size() > 2 && field["w1"][0] == hidden && field["w1"][1] == inputs && fill("w1", 2, w1, inputs) &&
               fill("b1", 0, b1, 1) && field["w2"].size() > 2 && field["w2"][0] == ports && field["w2"][1] == hidden &&
               fill("w2", 2, w2, hidden) && fill("b2", 0, b2, 1);
    }

    /// `in`: F, d and v - v_prev on the law ports; `alpha`: the fraction of d to take on each, in [0, 1].
    void alphas(const float* in, float* alpha) const noexcept {
        alignas(32) float z[inputs], h[hidden], y[ports];
        for (int i = 0; i < inputs; ++i) {
            const float u = in[i] / scale[i];
            z[i] = (std::copysign(static_cast<float>(std::bit_cast<std::int32_t>(1.f + std::abs(u)) - 0x3f800000) * 0x1p-23f, u) - mu[i]) / sd[i];
        }
        std::copy(b1.begin(), b1.end(), h);
        for (int i = 0; i < inputs; ++i)
            for (int o = 0; o < hidden; ++o)
                h[o] += w1[static_cast<size_t>(i * hidden + o)] * z[i];
        std::copy(b2.begin(), b2.end(), y);
        for (int i = 0; i < hidden; ++i)
            for (int o = 0; o < ports; ++o)
                y[o] += w2[static_cast<size_t>(i * ports + o)] * std::max(h[i], .1f * h[i]);
        // 1 / (1 + e^-y) with e^-y = 2^(n + f): n into the exponent bits, 2^f (|f| <= 1/2) by its series to f^6,
        // relative error under 2e-7; std::exp would stay scalar here.
        for (int o = 0; o < ports; ++o) {
            const float t = std::clamp(-y[o] * 1.44269504f, -125.f, 125.f);
            const int n = static_cast<int>(t + 127.5f);
            const float f = (t - static_cast<float>(n - 127)) * .693147181f;
            const float series = 1.f + f * (1.f + f * (.5f + f * (1.f / 6 + f * (1.f / 24 + f * (1.f / 120 + f * (1.f / 720))))));
            alpha[o] = 1.f / (1.f + std::bit_cast<float>(n << 23) * series);
        }
    }
};

}  // namespace wdf::solver

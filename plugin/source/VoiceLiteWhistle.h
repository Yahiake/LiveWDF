#pragma once

// What a filter's `whistle` rows are (Whistles in VoiceLiteOta4Fast.h), worked out from its circuit's numbers by harmonic balance.
// Only ratios enter, so they hold at any sample rate. For whoever writes a profile: the fitter and livewdf_voice_lite_test.

#include "VoiceLiteOta4Fast.h"
#include "VoiceLiteProphet.h"

#include <complex>

namespace livewdf::voicelite::fast {

/// How a loop of four stages whistles, by harmonic balance: its first three odd harmonics, each tanh taken over half a period.
struct Whistle {
    static constexpr size_t odd = 10, points = 64; // harmonics kept, and moments in half a period
    using Harmonics = std::array<std::complex<double>, odd>;
    double over = 1., level = 0., k = 0.; // its frequency over the cutoff, its volts at the output, and the feedback that holds it there
    double pull = 2.;                     // how far a step in level goes

    /// Finds the level `k` leads to, or with `held` the k that keeps the level. The first `saturated` stages have their tanh,
    /// across them or, in a transistor ladder, from each node to ground; `steady` as Square has it at the top.
    void solve(const Law<float>& law, int saturated, bool ladder, bool steady, double low, bool held) noexcept {
        constexpr std::complex<double> j{0., 1.};
        const auto tanhs = [&](const Harmonics& in, double per, double limit, double share) {
            const auto gain = [&](double x) {
                const double q = x * x * per * per;
                return std::min(q < fast::most ? fast::over(q) / fast::under(q) : 1. / std::sqrt(q), limit / std::max(std::abs(x), 1e-12));
            };
            if (steady)
                return Harmonics{in[0] * gain(std::sqrt(share) * std::abs(in[0]))};
            Harmonics out{};
            for (const auto& turn : turns()) {
                const double x = at(in, turn), y = x * gain(x) / (points / 2.);
                for (size_t h = 0; h < odd; ++h)
                    out[h] += y * std::conj(turn[h]);
            }
            return out;
        };
        std::array<Harmonics, 4> y{};
        y[3][0] = level;
        for (size_t i = 3; i-- > 0;)
            y[i][0] = y[i + 1][0] * (1. + j);
        double stride = 0., was = 0.;
        std::array<Harmonics, 4> cut{}; // by the rails
        for (int round = 0; round < 40; ++round) {
            Harmonics x;
            for (size_t h = 0; h < odd; ++h) {
                const auto s = j * over * (2. * static_cast<double>(h) + 1.);
                x[h] = -y[3][h] * (ladder ? k * s / (s + low) : 1.);
            }
            x = tanhs(x, ladder ? law.vs : law.kVs, ladder ? 1e9 : law.limit / k, driven);
            for (size_t i = 0; i < 4; ++i) {
                const double load = i ? 1. : law.c1;
                Harmonics across = y[i], through;
                for (size_t h = 0; h < odd; ++h)
                    across[h] = ladder ? y[i][h] : x[h] * (ladder || i ? 1. : k) - load * y[i][h];
                through = static_cast<int>(i) < saturated ? tanhs(across, law.vs, 1e9, saturated < 4 ? driven : light) : across;
                const auto pass = through[0] / across[0];
                for (size_t h = 0; h < odd; ++h) {
                    const auto s = j * over * (2. * static_cast<double>(h) + 1.), bent = through[h] - pass * across[h];
                    y[i][h] = ladder ? (x[h] - bent) / (s + pass) : (pass * x[h] * (i ? 1. : k) + bent + (low + pass * load) * cut[i][h]) / (s + low + pass * load);
                    x[h] = ladder ? pass * y[i][h] + bent : y[i][h];
                }
                if (!steady && law.rail < 1e6f) {
                    x = railed(y[i], law.rail);
                    for (size_t h = 0; h < odd; ++h)
                        cut[i][h] = y[i][h] - x[h];
                    y[i] = x;
                }
            }
            const double grown = std::log(std::abs(y[3][0]) / level), turned = std::arg(y[3][0]);
            over *= std::exp(.5 * turned);
            if (held)
                k *= std::exp(-grown);
            else {
                if (round && std::abs(stride) > 1e-9)
                    pull = (grown < was) == (stride > 0.) ? std::clamp(stride / (was - grown), .5, 8.) : 1.;
                was = grown, stride = std::clamp(pull * grown, -.7, .7), level *= std::exp(stride);
            }
            for (size_t h = 0; h < odd; ++h) {
                const auto back = std::polar(1., -turned * (2. * static_cast<double>(h) + 1.));
                for (size_t i = 0; i < 4; ++i)
                    y[i][h] *= back, cut[i][h] *= back;
            }
            y[3][0] = level;
            if (round > 2 && std::abs(grown) + std::abs(turned) < 1e-4)
                break;
        }
    }

private:
    static double at(const Harmonics& in, const Harmonics& turn) noexcept {
        double sum = 0.;
        for (size_t h = 0; h < odd; ++h)
            sum += in[h].real() * turn[h].real() - in[h].imag() * turn[h].imag();
        return sum;
    }

    /// A capacitor's volts, stopped at the rail and leaving it as soon as the current turns.
    static Harmonics railed(const Harmonics& in, double rail) noexcept {
        double was = at(in, turns()[0]), volts = std::clamp(was, -rail, rail), side = 1.;
        Harmonics out;
        for (int half = 0; half < 3; ++half, side = -side) {
            out = {};
            for (const auto& turn : turns()) {
                const double now = side * at(in, turn);
                volts = std::clamp(volts + now - was, -rail, rail), was = now;
                for (size_t h = 0; h < odd; ++h)
                    out[h] += side * volts / (points / 2.) * std::conj(turn[h]);
            }
        }
        return out;
    }
    static const std::array<Harmonics, points>& turns() noexcept {
        static const auto all = [] {
            std::array<Harmonics, points> at;
            for (size_t n = 0; n < points; ++n)
                for (size_t h = 0; h < odd; ++h)
                    at[n][h] = std::polar(1., (static_cast<double>(n) + .5) * (2. * static_cast<double>(h) + 1.) * std::numbers::pi / points);
            return at;
        }();
        return all;
    }
};

/// The rows of a module that has them, else null: the played loop may have fewer tanh than the circuit's four.
inline wdf::json::Value whistles(const wdf::json::Value& module) {
    using wdf::json::Value;
    constexpr double fs = 48000.;
    constexpr size_t steps = 64, every = 4; // solved in small steps, each from the last
    const std::string type = module["type"].asString();
    const auto& params = module["params"];
    const bool ladder = type == "ladder4-fast", one = type == "ota4-one", cem = type == "cem3320";
    Numbers numbers;
    Cem3320 prophet;
    if (!ladder && !one && !cem && type != "ota4-fast")
        return {};
    if (cem)
        prophet.load(module, fs);
    else
        numbers.load(params);
    const int saturated = ladder ? 0 : one ? 1 : 4;
    Value all(wdf::json::Type::Array);
    constexpr std::array bottom{0., double(hinge), double(bottomless)}; // the shares of the played cutoff that `low` is solved at
    std::array<Whistle, 3> last;
    for (size_t i = 0; i <= steps; ++i) {
        const double knob = static_cast<double>(i) / steps;
        auto circuit = cem ? prophet.law(knob) : numbers.law(knob, fs);
        if (ladder)
            circuit.low = static_cast<float>(std::numbers::pi * params["fh"].asDouble() / fs);
        const auto law = one ? circuit.alone() : circuit;
        const double per = ladder ? law.vs : law.kVs;
        std::array over{1., 1., 1.}, g{1., 1., 1.}, k{0., 0., 0.}; // k: over the circuit's
        double gSteady = 0., kSteady = 0.;
        for (size_t b = 0; b < (circuit.low > 0.f ? 3 : 1); ++b) {
            double low = bottom[b] * (b ? over[0] : 1.); // over the circuit's cutoff
            const auto found = [&](Whistle from, const Law<float>& loop, int with, bool steady, bool held) {
                from.k = circuit.kr, from.solve(loop, with, ladder, steady, low, held);
                return from;
            };
            if (circuit.kr < 1.f || found({1., 1e-3 / per}, circuit, 4, false, true).k >= circuit.kr)
                continue;
            auto& real = last[b];
            real = found(real.level > 0. ? real : Whistle{.9, 1.5 / (ladder ? per * law.kr : per)}, circuit, 4, false, false);
            auto played = found(real, law, saturated, false, true);
            const double own = low;
            for (int round = 0; b && round < 8; ++round) // over the played one's, which this moves
                low = own * played.over / real.over, played = found(real, law, saturated, false, true);
            const auto steady = found(real, law, saturated, true, true);
            over[b] = real.over, g[b] = 1. / played.over, k[b] = played.k - circuit.kr;
            if (b == 0)
                gSteady = 1. / steady.over - g[0], kSteady = steady.k - played.k;
        }
        if (i % every)
            continue;
        const auto bent = [&](double at0, double at1, double at2) {
            const double first = (at1 - at0) / bottom[1];
            return circuit.low > 0.f ? std::pair(first, (at2 - at1) / (bottom[2] - bottom[1]) - first) : std::pair(0., 0.);
        };
        const auto [gLow, gLower] = bent(g[0], over[1] / over[0] * g[1], over[2] / over[0] * g[2]);
        const auto [kLow, kLower] = bent(k[0], k[1], k[2]);
        Value row(wdf::json::Type::Array);
        for (const double x : {over[0], g[0], gSteady, gLow, gLower, k[0], kSteady, kLow, kLower})
            row.arrVal.emplace_back(std::round(x * 1e6) / 1e6);
        all.arrVal.push_back(row);
    }
    return all;
}

} // namespace livewdf::voicelite::fast

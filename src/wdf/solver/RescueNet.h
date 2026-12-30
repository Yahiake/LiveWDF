#pragma once

// A net's trial for the tube solve, offered once per sample at outer step `after`. One small piece per tube kind reads each
// tube's residual, Newton step, load line and voltages; one middle piece mixes the tubes through the circuit's port matrix; a
// chooser reads the middle and says whether the estimate would save work; only then does a second small piece per tube place
// the load lines.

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
    static constexpr int ports = 10, tubes = 4, each = 12, feats = 3, slice = 3, inputs = each * tubes, in = feats * tubes, mid = slice * tubes;
    static constexpr int first[tubes + 1] = {0, 2, 4, 7, 10};         ///< two triodes (plate, grid), two pentodes (plate, grid, screen)
    static constexpr int target[2][tubes] = {{0, 2, 5, 8}, {1, 3, 6, 9}};  ///< the drives it corrects: a plate pair's needs none
    enum Gate { Always, Head, Residual, Never, Both, Guard };
    std::array<int, ports> row{};
    std::vector<std::array<int, 2>> copies;  ///< a further power tube's port and the port it follows
    int after = -1, gate = Head;
    bool compares() const noexcept { return gate == Residual || gate == Both || gate == Guard; }
    /// How much more residual than the plain trial its own may leave: a good start often leaves some more, a wild one far more.
    double slack() const noexcept { return gate == Guard ? 4. : 1.; }
    float least = 0.f;  ///< a first residual under this converges by itself
    // Every small piece runs on the four tubes at once, a lane each, the two kinds' weights side by side.
    alignas(32) float scale[inputs], mu[inputs], sd[inputs], wi[each * feats][tubes], bi[feats][tubes], wo[(slice + feats) * 2][tubes], bo[2][tubes], out[2 * tubes];
    alignas(32) float m0[in][mid], mb0[mid], m[in][mid], mb[mid], c[mid][1], cb[1];  ///< the middle piece as trained and at this circuit's `Z`, the chooser
    // How much each entry of a tube pair's normalised port matrix moves that pair's block of `m`, by kinds (onto, from), itself or another.
    float tts[4][feats * slice], tto[4][feats * slice], tp[6][feats * slice], pt[6][feats * slice], pps[9][feats * slice], ppo[9][feats * slice],
        tz[2][slice], pz[3][slice];
    double diagonal[ports]{};
    long long ran = 0, used = 0;
    bool took = false;
    std::vector<double> v, i, J, F, at, step;

    /// The ten law ports of two triodes and two pentodes. More tubes on a side of the transformer play its first one's answer.
    bool bind(const std::vector<RootDevice>& devices, int K, const double* Z) {
        std::array<const RootDevice*, tubes> read{};
        size_t triodes = 0;
        for (const auto& d : devices) {
            const auto z = [&](const RootDevice& o) { return Z[size_t(d.portBase) * size_t(K) + size_t(o.portBase)]; };
            const size_t slot = d.kind == DeviceKind::Triode ? triodes++ : d.kind != DeviceKind::Pentode ? tubes : !read[2] || z(*read[2]) > 0. ? 2 : 3;
            if (slot >= size_t(tubes) || (d.kind == DeviceKind::Triode && slot > 1))
                return false;
            if (!read[slot])
                read[slot] = &d;
            else
                for (int k = 0; k < activePortCount(d); ++k)
                    copies.push_back({activePort(d, k), activePort(*read[slot], k)});
        }
        size_t p = 0;
        for (const auto* d : read)
            for (int k = 0; d && k < activePortCount(*d) && p < row.size(); ++k)
                row[p++] = activePort(*d, k);
        v.resize(size_t(K)), i.resize(size_t(K)), F.resize(size_t(K)), at.resize(size_t(K)), step.resize(size_t(K)), J.resize(size_t(K) * size_t(K));
        return p == row.size();
    }

    bool load(const std::string& text) {
        std::istringstream in(text);
        std::string key;
        const auto read = [&](const char* name, auto& array) {
            if (!(in >> key) || key != name)
                return false;
            float* w = reinterpret_cast<float*>(&array);
            return std::all_of(w, w + sizeof(array) / sizeof(float), [&](float& a) { return bool(in >> a); });
        };
        int at = 0;
        if (!(in >> key >> at >> least) || key != "tubenet" || !read("scale", scale) || !read("mu", mu) || !read("sd", sd) || !read("wi", wi) ||
            !read("bi", bi) || !read("wo", wo) || !read("bo", bo) || !read("out", out) || !read("m", m0) || !read("mb", mb0) || !read("c", c) ||
            !read("cb", cb) || !read("tts", tts) || !read("tto", tto) || !read("tp", tp) || !read("pt", pt) || !read("pps", pps) ||
            !read("ppo", ppo) || !read("tz", tz) || !read("pz", pz))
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

    template<size_t I, size_t O>
    static void lanes(const float* x, const float (&w)[I][tubes], const float (&b)[O][tubes], float* y) noexcept {
        for (size_t o = 0; o < O; ++o) {
            alignas(16) float sum[tubes];
            std::copy_n(b[o], tubes, sum);
            for (size_t a = 0; a < I / O; ++a)
                for (size_t t = 0; t < tubes; ++t)
                    sum[t] += x[a * tubes + t] * w[a * O + o][t];
            std::copy_n(sum, tubes, y + o * tubes);
        }
    }

    template<size_t O>
    static void leak(float (&h)[O]) noexcept {
        for (float& a : h)
            a = std::max(a, .1f * a);
    }

    /// `x`: residual, Newton step, the plain trial's `RootNewton::tubeDrives` minus v, v; `z`: Mitchell's piecewise linear log2 of
    /// each, standardised.
    void normalise(const float* x, float* z) const noexcept {
        for (int k = 0; k < inputs; ++k) {
            const float u = x[k] * scale[k];
            const float m = static_cast<float>(std::bit_cast<std::int32_t>(1.f + std::abs(u)) - 0x3f800000) * 0x1p-23f;
            z[k] = (std::copysign(m, u) - mu[k]) * sd[k];
        }
    }

    /// The port matrix between two law ports; a tube that follows another adds its column.
    double coupling(const double* Z, int K, size_t a, size_t b) const noexcept {
        const double* z = Z + size_t(row[a]) * size_t(K);
        double sum = z[row[b]];
        for (const auto& [copy, lead] : copies)
            if (lead == row[b])
                sum += z[copy];
        return sum;
    }

    /// Sets the middle piece for the port matrix, which only moves with a knob.
    void couple(const double* Z, int K) noexcept {
        const auto z = [&](int a, int b) { return coupling(Z, K, size_t(a), size_t(b)); };
        bool same = true;
        for (int p = 0; p < ports; ++p)
            same &= std::exchange(diagonal[p], z(p, p)) == z(p, p);
        if (same)
            return;
        std::copy_n(m0[0], size_t(in * mid), m[0]);
        std::copy_n(mb0, mid, mb);
        for (int t = 0; t < tubes; ++t) {
            for (int a = first[t]; a < first[t + 1]; ++a)
                for (int k = 0; k < slice; ++k)
                    mb[k * tubes + t] += float(std::log10(diagonal[a]) - 4.) * (t < 2 ? tz : pz)[a - first[t]][k];
            for (int s = 0; s < tubes; ++s) {
                const float(*w)[feats * slice] = t < 2 ? s < 2 ? s == t ? tts : tto : tp : s < 2 ? pt : s == t ? pps : ppo;
                int e = 0;
                for (int a = first[t]; a < first[t + 1]; ++a)
                    for (int b = first[s]; b < first[s + 1]; ++b, ++e) {
                        const float share = float(z(a, b) / std::sqrt(diagonal[a] * diagonal[b])), bent = std::copysign(std::sqrt(std::abs(share)), share);
                        for (int f = 0; f < feats; ++f)
                            for (int k = 0; k < slice; ++k)
                                m[f * tubes + s][k * tubes + t] += bent * w[e][f * slice + k];
                    }
            }
        }
    }

    struct State {
        alignas(32) float all[mid + in];  ///< the middle's slices, then the tubes' features: what the last piece reads
    };

    /// Positive where the estimate should save work.
    float score(const float* z, State& s) const noexcept {
        alignas(32) float tube[in], mixed[mid];
        lanes(z, wi, bi, tube), leak(tube);
        dense(tube, m, mb, mixed), leak(mixed);
        std::copy_n(tube, in, std::copy_n(mixed, mid, s.all));
        float saving;
        dense(mixed, c, cb, &saving);
        return saving;
    }

    /// The correction to the `target` drives.
    void estimate(const State& s, float (&drive)[2 * tubes]) const noexcept {
        lanes(s.all, wo, bo, drive);
        for (size_t k = 0; k < std::size(drive); ++k)
            drive[k] = out[k] * std::copysign(std::bit_cast<float>(static_cast<std::int32_t>(std::min(std::abs(drive[k]), 20.f) * 0x1p23f) + 0x3f800000) - 1.f, drive[k]);
    }

    /// Corrects the drives in `v`, false when the head expects no saving from it.
    bool propose(const double* at, const double* residual, const double* newton, const double* Z, int K) noexcept {
        alignas(32) float x[inputs]{}, z[inputs], drive[2 * tubes];
        State state;
        for (int t = 0; t < tubes; ++t)
            for (int p = first[t], n = t; p < first[t + 1]; ++p, n += tubes) {
                const int r = row[size_t(p)];
                x[n] = float(residual[r]), x[n + 12] = float(newton[r]), x[n + 24] = float(v[size_t(r)] - at[r]), x[n + 36] = float(at[r]);
            }
        ++ran;
        couple(Z, K);
        normalise(x, z);
        if (gate == Never || ((gate == Head || gate == Both || gate == Guard) && !(score(z, state) > 0.f)))
            return false;
        if (gate == Always || gate == Residual)
            score(z, state);
        estimate(state, drive);
        for (int k = 0; k < 2 * tubes; ++k) {
            const int port = row[size_t(target[k / tubes][k % tubes])];
            v[size_t(port)] += double(drive[k]);
            for (const auto& [copy, lead] : copies)
                if (lead == port)
                    v[size_t(copy)] += double(drive[k]);
        }
        return true;
    }

    /// Training rows: the ten ports at the first and the fourth outer step of a solve, and its root with the root's drives.
    struct Log {
        std::FILE *rows = nullptr, *cost = nullptr, *Z = nullptr;
        int piece = 0;
        bool pending[2]{};
        std::array<std::array<float, 64>, 2> at;
        std::array<double, ports * ports> last;
    } log;

    void stand(int which, const double* at, const double* residual, const double* newton, const double* drive) noexcept {
        auto& x = log.at[size_t(which)];
        size_t n = 4;
        for (const auto* part : {at, residual, newton, drive})
            for (int r : row)
                x[n++] = float(part[r]);
        log.pending[which] = true;
    }

    /// Every sample's outer steps, 256 more where the net's trial was taken and 512 where the solve did not finish, and evaluations; rows of every solve over five steps and of one easy one in sixteen.
    void record(long long sample, int steps, long long evals, bool converged, const double* root, const double* drive, const double* Z, int K) {
        const std::uint16_t cost[] = {std::uint16_t(log.piece), std::uint16_t(sample), std::uint16_t(steps + (std::exchange(took, false) ? 256 : 0) + (converged ? 0 : 512)), std::uint16_t(evals)};
        std::fwrite(cost, sizeof(cost[0]), 4, log.cost);
        if (log.Z) {  // piece, sample and the port matrix from there on, at every change
            std::array<double, ports * ports> now;
            for (size_t a = 0; a < size_t(ports); ++a)
                for (size_t b = 0; b < size_t(ports); ++b)
                    now[a * ports + b] = coupling(Z, K, a, b);
            if (now != log.last) {
                log.last = now;
                const double at[] = {double(log.piece), double(sample)};
                std::fwrite(at, sizeof(double), 2, log.Z), std::fwrite(now.data(), sizeof(double), now.size(), log.Z);
            }
        }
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

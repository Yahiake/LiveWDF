#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <utility>
#include <vector>

namespace wdf::solver {

/// The pieces of its law each device stood on in this sample, by its first port. One that would go back to a piece it
/// left takes one of the two at once, drawn by its visits, and is held there: the solve then ends on a solution of the
/// circuit with that device on that piece. Exchanging every device at once can cycle, so active set solvers fall back
/// to one at a time (Judice and Pires 1994, Kim and Park 2011), which has no bound a sample could pay for.
struct PiecePicks {
    static constexpr unsigned char kFree = 255;
    bool on = true;
    bool oneByOne = true;  ///< from the first return one device changes per solve; the draw waits for the last two
    bool ampsOnly = true;  ///< Newton passes a smooth law's regions twice on its way to a solution; holding one there loses it
    bool returned = false;  ///< with `oneByOne`: a device came back in this sample
    int picks = 0;

    void reserve(int ports) {
        visits.assign(static_cast<size_t>(ports), {}), last.assign(static_cast<size_t>(ports), kFree), held = last;
        slopes.assign(static_cast<size_t>(ports) * static_cast<size_t>(ports), 0.);
    }
    void begin() noexcept {
        std::ranges::fill(visits, std::array<unsigned char, 4>{});
        std::ranges::fill(last, kFree), std::ranges::fill(held, kFree);
        picks = 0, returned = false;
    }
    void stand(int port, int piece) noexcept {
        if (std::exchange(last[static_cast<size_t>(port)], static_cast<unsigned char>(piece)) != piece)
            ++visits[static_cast<size_t>(port)][static_cast<size_t>(piece)];
    }
    bool holds(int port) const noexcept { return held[static_cast<size_t>(port)] != kFree; }
    int piece(int port) const noexcept { return held[static_cast<size_t>(port)]; }
    /// The piece a device on `from` takes that asks for `to`.
    int go(int port, int from, int to, int stepsLeft) noexcept {
        const auto& seen = visits[static_cast<size_t>(port)];
        if (holds(port))
            return piece(port);
        if (!on || from == to || !seen[static_cast<size_t>(to)])
            return to;
        returned = true;
        if (oneByOne && stepsLeft > 2)
            return to;
        seed ^= seed << 13, seed ^= seed >> 7, seed ^= seed << 17;
        const unsigned there = seen[static_cast<size_t>(to)], here = std::max<unsigned>(seen[static_cast<size_t>(from)], 1);
        ++picks;
        return held[static_cast<size_t>(port)] = static_cast<unsigned char>(seed % (here + there) < there ? to : from);
    }

    std::vector<double> slopes;  ///< room for a held device's own where only its currents are asked

private:
    std::vector<std::array<unsigned char, 4>> visits;
    std::vector<unsigned char> last, held;
    std::uint64_t seed = 0x9e3779b97f4a7c15;
};

} // namespace wdf::solver

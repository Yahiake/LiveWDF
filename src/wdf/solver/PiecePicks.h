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
    static constexpr std::uint64_t kSeed = 0x9e3779b97f4a7c15;
    std::uint64_t seed = kSeed;  ///< a reset starts the draws over, so a second render is the first one again
    bool returned = false;  ///< a device came back in this sample: from then on those that go back change one per solve

    void reserve(int ports) {
        visits.assign(static_cast<size_t>(ports), {}), last.assign(static_cast<size_t>(ports), kFree), held = last;
    }
    void begin() noexcept {
        std::ranges::fill(visits, std::array<unsigned char, 4>{});
        std::ranges::fill(last, kFree), std::ranges::fill(held, kFree);
        returned = false;
    }
    void stand(int port, int piece) noexcept {
        if (std::exchange(last[static_cast<size_t>(port)], static_cast<unsigned char>(piece)) != piece)
            ++visits[static_cast<size_t>(port)][static_cast<size_t>(piece)];
    }
    bool holds(int port) const noexcept { return held[static_cast<size_t>(port)] != kFree; }
    int piece(int port) const noexcept { return held[static_cast<size_t>(port)]; }
    bool seen(int port, int piece) const noexcept { return visits[static_cast<size_t>(port)][static_cast<size_t>(piece)]; }
    /// The piece a device on `from` takes that asks for `to`.
    int go(int port, int from, int to, int stepsLeft) noexcept {
        const auto& seen = visits[static_cast<size_t>(port)];
        if (holds(port))
            return piece(port);
        if (from == to || !seen[static_cast<size_t>(to)])
            return to;
        returned = true;
        if (stepsLeft > 2)
            return to;
        seed ^= seed << 13, seed ^= seed >> 7, seed ^= seed << 17;
        const unsigned there = seen[static_cast<size_t>(to)], here = std::max<unsigned>(seen[static_cast<size_t>(from)], 1);
        return held[static_cast<size_t>(port)] = static_cast<unsigned char>(seed % (here + there) < there ? to : from);
    }

private:
    std::vector<std::array<unsigned char, 4>> visits;
    std::vector<unsigned char> last, held;
};

} // namespace wdf::solver

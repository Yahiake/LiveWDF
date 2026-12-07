#include <catch2.hpp>

#include <cmath>
#include <initializer_list>

#include "spice/Circuit.h"

// Pot tapers are a front-end contract: end points must not create zero
// conductances, the two legs must conserve the declared resistance, and the
// wiper must move monotonically. Deterministic sweep, no random data.

TEST_CASE("pot tapers clamp endpoints and conserve total resistance", "[potcontract]") {
    constexpr double kTotal = 100e3;
    for (wdf::PotTaper taper : {wdf::PotTaper::Linear, wdf::PotTaper::Log, wdf::PotTaper::RevLog}) {
        double previous = -1.0;
        for (int i = 0; i <= 100; ++i) {
            const double position = static_cast<double>(i) / 100.0;
            const auto legs = wdf::Pot::resistances(kTotal, position, taper);
            REQUIRE(std::isfinite(legs.first));
            REQUIRE(std::isfinite(legs.second));
            REQUIRE(legs.first >= wdf::Pot::kEps);
            REQUIRE(legs.second >= wdf::Pot::kEps);
            REQUIRE(legs.first + legs.second == Approx(kTotal).epsilon(1e-12));
            REQUIRE(legs.second >= previous - 1e-6);
            previous = legs.second;
        }
    }
}

TEST_CASE("maker audio tapers follow the 10A and 15A catalogue tracks", "[potcontract]") {
    constexpr double total = 100e3;
    for (const auto& [mid, position, fraction] : {
             std::array{0.10, 0.10, 0.002},
             std::array{0.10, 0.75, 0.44},
             std::array{0.15, 0.10, 0.004},
             std::array{0.15, 0.75, 0.56},
         }) {
        const auto [r1, r2] = wdf::Pot::resistances(total, position, wdf::PotTaper::Log, mid);
        CHECK(r2 / total == Approx(fraction).margin(0.02));
        CHECK(r1 + r2 == Approx(total));
    }
    CHECK(wdf::makerAudioTaper(0.5, 0.10) == Approx(0.10));
    CHECK(wdf::makerAudioTaper(0.5, 0.15) == Approx(0.15));
}

TEST_CASE("taperPosition turns every taper's fraction back into its rotation", "[potcontract]") {
    for (const auto taper : {wdf::PotTaper::Linear, wdf::PotTaper::Log, wdf::PotTaper::RevLog, wdf::PotTaper::W})
        for (const double mid : {0.0, 0.15})
            for (int i = 0; i <= 100; ++i) {
                const double position = i / 100.0;
                CHECK(wdf::taperPosition(wdf::taperFraction(position, taper, mid), taper, mid) == Approx(position).margin(1e-9));
            }
}

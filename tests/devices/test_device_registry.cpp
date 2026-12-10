#include <catch2.hpp>

#include <cmath>

#include "devices/QuadricTriode.h"
#include "devices/Triode.h"

TEST_CASE("12AX7 fit reproduces the datasheet at its bias point")
{
    // Vgk = -2 V, Vpk = 250 V is the operating point the paper's Table 3 fit
    // was checked against, and it is where a 12AX7 datasheet quotes ~1.2 mA.
    // The 12AX7 entry uses that fit; check that it lands in the same place --
    // this is what proves the transcription kept kP/kP2/kPg in the right slots
    // rather than merely preserving the digits.
    const auto* p = wdf::quadricTriodeByName("12AX7");
    REQUIRE(p != nullptr);

    const auto ss = wdf::quadricSmallSignal(*p, 250.0, -2.0);
    REQUIRE(ss.ip == Approx(1.2e-3).margin(2.0e-4));  // ~1.2 mA
    REQUIRE(ss.gm > 0.0);                            // dIp/dVgk > 0
    REQUIRE(ss.gds > 0.0);                           // dIp/dVpk > 0

    // `mu = gm/gds` is *exactly* kPg/(2*kP2) for the quadric law (gm = kPg*q,
    // gds = 2*kP2*q, and q cancels), so the table's coefficients must reproduce
    // each tube's published amplification factor. This is the check that proves
    // kP/kP2/kPg landed in the right slots -- far stronger than comparing raw
    // digits, and it catches any transposed pair.
    struct KnownMu {
        const char* name;
        double published;
    };
    const KnownMu known[] = {
        {"12AX7", 100.0}, {"12AT7", 60.0}, {"12AU7", 17.5}, {"12AY7", 44.0},
    };
    for (const auto& k : known) {
        const auto* t = wdf::quadricTriodeByName(k.name);
        REQUIRE(t != nullptr);

        const auto kss = wdf::quadricSmallSignal(*t, 250.0, -2.0);
        REQUIRE(kss.gds > 0.0);
        const double mu = kss.gm / kss.gds;

        // The identity holds exactly, at any bias point.
        REQUIRE(mu == Approx(t->kPg / (2.0 * t->kP2)));
        // And it lands on the datasheet figure.
        REQUIRE(mu == Approx(k.published).margin(0.20 * k.published));
    }

    // mu is monotone across the family: 12AX7 (100) > 12AT7 (60) > 12AU7 (17.5).
    const double muAX7 = wdf::quadricTriodeByName("12AX7")->kPg / (2.0 * wdf::quadricTriodeByName("12AX7")->kP2);
    const double muAT7 = wdf::quadricTriodeByName("12AT7")->kPg / (2.0 * wdf::quadricTriodeByName("12AT7")->kP2);
    const double muAU7 = wdf::quadricTriodeByName("12AU7")->kPg / (2.0 * wdf::quadricTriodeByName("12AU7")->kP2);
    REQUIRE(muAX7 > muAT7);
    REQUIRE(muAT7 > muAU7);

    // Below cutoff the law is flat and both derivatives vanish.
    const auto off = wdf::quadricSmallSignal(*p, 250.0, -300.0);
    REQUIRE(off.ip == 0.0);
    REQUIRE(off.gm == 0.0);
    REQUIRE(off.gds == 0.0);
}


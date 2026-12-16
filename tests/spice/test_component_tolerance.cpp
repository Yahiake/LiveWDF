#include <catch2.hpp>

#include <cmath>

#include "spice/Tolerance.h"

using namespace wdf;

TEST_CASE("component tolerance is off by default and a deterministic, bounded pass",
          "[tolerance]") {
    Circuit c;
    c.addRes("a", "b", 1000.0, "R1");
    c.addPot("0", "w", "n", 100000.0, 0.5, PotTaper::Linear, "P1");

    Circuit off = c;
    applyComponentTolerance(off, {});
    CHECK(off.res[0].value == c.res[0].value);
    CHECK(off.pots[0].totalResistance == c.pots[0].totalResistance);

    ComponentTolerance t;
    t.enabled = true;
    t.seed = 7;
    Circuit a = c, b = c;
    applyComponentTolerance(a, t);
    applyComponentTolerance(b, t);
    CHECK(a.res[0].value == b.res[0].value);
    CHECK(a.res[0].value != c.res[0].value);
    CHECK(std::fabs(a.res[0].value / 1000.0 - 1.0) <= t.resistor + 1e-12);

    // The pot total moves and its derived resistors are re-expanded to match,
    // so a later knob move keeps the tolerance.
    const double total = a.pots[0].totalResistance;
    CHECK(total != 100000.0);
    CHECK(a.res[1].value + a.res[2].value == Approx(total));
}

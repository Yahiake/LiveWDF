#include <catch2.hpp>
#include "devices/Jfet.h"

using namespace wdf;

TEST_CASE("New JFET presets are valid and evaluate at representative operating points", "[jfets][presets]") {
    const char* names[] = {"2N5459","LSK170A","LSK170B","LSK170C",
                           "LSK189A","LSK189B","LSK189C","JFE150"};
    for (const char* n : names) {
        const JfetEntry* e = findJfetByName(n);
        REQUIRE(e != nullptr);
        REQUIRE(e->model.valid());
        REQUIRE(std::isfinite(e->model.p.Is0));
        REQUIRE(e->model.p.Is0 > 0.0);
        REQUIRE(e->model.p.Vp < 0.0);
        REQUIRE(e->model.p.lambda >= 0.0);
        auto s = e->model.evaluate(0.0, 5.0);
        REQUIRE(s.valid);
        REQUIRE(s.id >= 0.0);
        auto c = e->model.evaluate(-5.0, 2.0);
        REQUIRE(c.valid);
        REQUIRE((c.region == JfetRegion::Cutoff || c.id == 0.0));
    }
}

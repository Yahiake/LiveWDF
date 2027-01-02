#include <catch2.hpp>

#include "core/Layout.h"

#include <fstream>
#include <iterator>

using namespace livewdf::view;

TEST_CASE("Placing a look alone says what lies under a point") {
    std::ifstream file(LIVEWDF_LOOKS, std::ios::binary);
    const Look look = loadLooks({std::istreambuf_iterator<char>(file), {}}).at("roland-sh-101");
    const std::vector<ControlInfo> controls{{.name = "Volume"}, {.name = "VCF Freq"}};
    const auto measure = [](const std::string& text, const Font& font) { return Size{0.6 * font.height * double(text.size()), 1.2 * font.height}; };
    const Layout layout = place(look, controls, {1400, 776}, measure, Crop::Whole);
    const auto under = [&](double x, double y) {
        const int hit = hitAt(layout, layout.toView.map(Point{look.size.w * x, look.size.h * y}));
        return hit < 0 ? Hit{-1, -1, -1, false, {}, Cursor::Hand} : layout.hits[std::size_t(hit)];
    };
    CHECK(under(0.0514, 0.5393).control == 0);
    CHECK(under(0.6, 0.2749).control == 1);
    CHECK(under(0.2371 + 0.74 / 19 * 0.5, 0.9).part == 53);
    CHECK(under(0.2371 + 0.74 / 19, 0.5).part == 54);  // the black key over two white ones
    CHECK(under(0.5, 0.45).placed == -1);
}

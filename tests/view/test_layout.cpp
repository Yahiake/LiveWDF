#include <catch2.hpp>

#include "core/Layout.h"

#include <fstream>
#include <iterator>

using namespace livewdf::view;

namespace {
const Look& synth() {
    std::ifstream file(LIVEWDF_LOOKS, std::ios::binary);
    static const Look look = loadLooks({std::istreambuf_iterator<char>(file), {}}).at("roland-sh-101");
    return look;
}
Size measured(const std::string& text, const Font& font) { return {0.6 * font.height * double(text.size()), 1.2 * font.height}; }
}  // namespace

TEST_CASE("Placing a look alone says what lies under a point") {
    const Look& look = synth();
    const std::vector<ControlInfo> controls{{.name = "Volume"}, {.name = "VCF Freq"}};
    const Layout layout = place(look, controls, {1400, 776}, measured, Crop::Whole);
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

TEST_CASE("At its readable size a crowded look has no lettering or hit area over another") {
    std::vector<ControlInfo> controls;
    for (const Item& item : synth().items)
        for (const std::string& name : item.controls)
            controls.push_back({.name = name});
    const Layout layout = place(synth(), controls, readableSize(synth(), controls, measured, Crop::Whole), measured, Crop::Whole);
    CHECK(layout.crowded.empty());
    std::vector<Rect> texts, hits;
    for (const Placed& placed : layout.items)
        if (placed.kind == Kind::Legend)
            texts.push_back(placed.box);
    for (const Hit& hit : layout.hits)
        if (layout.items[std::size_t(hit.placed)].kind != Kind::Key)
            hits.push_back(hit.box);
    for (const auto& boxes : {texts, hits})
        for (std::size_t i = 0; i < boxes.size(); ++i)
            for (std::size_t j = 0; j < i; ++j)
                CHECK_FALSE(boxes[i].grown(-0.001, -0.001).intersects(boxes[j]));
}

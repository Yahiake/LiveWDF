#include <catch2.hpp>

#include "format/MidiCv.h"

#include <cstdint>
#include <vector>

TEST_CASE("A note moves pitch and gate at its sample offset") {
    wdf::LiveWDFDocument doc;
    doc.instrument = decltype(doc.instrument)::value_type{};
    wdf::SchematicComponent pitch, gate;
    pitch.id = "KEY";
    gate.id = "GATE";
    pitch.type = gate.type = "src";
    pitch.properties["cv"] = "pitch";
    pitch.values = {{"refNote", 36.}, {"refVolts", 0.}};
    gate.properties["cv"] = "gate";
    doc.components = {pitch, gate};
    std::vector<wdf::Src> sources(2);
    sources[0].name = "GATE";
    sources[1].name = "KEY";
    sources[1].dc = -1.;
    wdf::MidiCv cv(doc, sources, 48000.);
    REQUIRE(cv.ports().size() == 2);
    const std::uint8_t on[] = {0x90, 60, 100};
    cv.play(37, on, 3);
    cv.finish(64);
    const auto& key = cv.ports()[0].buffer;
    const auto& high = cv.ports()[1].buffer;
    CHECK(cv.ports()[0].source == 1);
    CHECK(key[36] == -1.f);
    CHECK(key[37] == 2.f); // two octaves above the reference at 1 V/octave
    CHECK(high[36] == 0.f);
    CHECK(high[37] == 5.f);
}

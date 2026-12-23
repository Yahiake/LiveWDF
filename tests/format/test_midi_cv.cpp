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

TEST_CASE("A Hz per volt keyboard doubles its volts every octave") {
    wdf::LiveWDFDocument doc;
    doc.instrument = decltype(doc.instrument)::value_type{};
    wdf::SchematicComponent pitch;
    pitch.id = "KEY";
    pitch.type = "src";
    pitch.properties["cv"] = "pitch";
    pitch.values = {{"hzPerVolt", 220.}};
    doc.components = {pitch};
    std::vector<wdf::Src> sources(1);
    sources[0].name = "KEY";
    wdf::MidiCv cv(doc, sources, 48000.);
    const std::uint8_t low[] = {0x90, 69, 100}, high[] = {0x90, 81, 100};
    cv.play(0, low, 3);
    cv.play(1, high, 3);
    cv.finish(64);
    CHECK(cv.ports()[0].buffer[0] == 2.f);
    CHECK(cv.ports()[0].buffer[1] == 4.f);
}

TEST_CASE("A noise source holds the share of each sample its shift register's output spent high") {
    wdf::LiveWDFDocument doc;
    doc.instrument = decltype(doc.instrument)::value_type{};
    wdf::SchematicComponent noise;
    noise.id = "NOISE";
    noise.type = "src";
    noise.properties["cv"] = "noise";
    noise.values = {{"clockHz", 96000.}};
    doc.components = {noise};
    std::vector<wdf::Src> sources(1);
    sources[0].name = "NOISE";
    wdf::MidiCv cv(doc, sources, 48000.);
    cv.finish(256);
    wdf::MidiCv::ShiftRegister reference;
    for (int n = 0; n < 1 << 17; ++n)
        reference.clock();
    for (int s = 0; s < 256; ++s) {
        const double first = reference.high();
        reference.clock();
        CHECK(cv.ports()[0].buffer[static_cast<size_t>(s)] == static_cast<float>(15. * (first + reference.high()) / 2.));
        reference.clock();
    }
}

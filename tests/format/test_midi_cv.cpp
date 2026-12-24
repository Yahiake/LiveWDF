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

TEST_CASE("A note played over a held one slides, and a loud note is accented") {
    wdf::LiveWDFDocument doc;
    doc.instrument = decltype(doc.instrument)::value_type{};
    doc.instrument->retrigger = false;
    wdf::SchematicComponent slide, accent;
    slide.id = "SLIDE";
    accent.id = "ACCENT";
    slide.type = accent.type = "src";
    slide.properties["cv"] = "slide";
    accent.properties["cv"] = "accent";
    doc.components = {slide, accent};
    std::vector<wdf::Src> sources(2);
    sources[0].name = "SLIDE";
    sources[1].name = "ACCENT";
    wdf::MidiCv cv(doc, sources, 48000.);
    const std::uint8_t soft[] = {0x90, 60, 99}, loud[] = {0x90, 62, 100}, off[] = {0x80, 60, 0};
    cv.play(0, soft, 3);
    cv.play(10, loud, 3);
    cv.play(20, off, 3);
    cv.finish(30);
    const auto& s = cv.ports()[0].buffer;
    const auto& a = cv.ports()[1].buffer;
    CHECK((s[5] == 0.f && a[5] == 0.f));
    CHECK((s[15] == 5.f && a[15] == 5.f));
    CHECK((s[25] == 5.f && a[25] == 5.f)); // the off of the note slid from changes nothing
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

TEST_CASE("The second voltage spans the held keys and falls with the last") {
    wdf::LiveWDFDocument doc;
    doc.instrument = decltype(doc.instrument)::value_type{};
    doc.instrument->priority = "low";
    wdf::SchematicComponent second;
    second.id = "SECOND";
    second.type = "src";
    second.properties["cv"] = "second";
    second.values = {{"volts", 1.}};
    doc.components = {second};
    std::vector<wdf::Src> sources(1);
    sources[0].name = "SECOND";
    wdf::MidiCv cv(doc, sources, 48000.);
    const std::uint8_t messages[][3] = {{0x90, 60, 100}, {0x90, 72, 100}, {0x80, 60, 0}, {0x80, 72, 0}};
    for (int i = 0; i < 4; ++i)
        cv.play(i + 1, messages[i], 3);
    cv.finish(8);
    CHECK(std::vector(cv.ports()[0].buffer.begin(), cv.ports()[0].buffer.begin() + 5) == std::vector{0.f, 0.f, 1.f, 0.f, 0.f});
}

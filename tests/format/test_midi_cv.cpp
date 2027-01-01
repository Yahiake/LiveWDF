#include <catch2.hpp>

#include "format/Keyboard.h"
#include "format/MidiCv.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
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

TEST_CASE("A key priority switch thrown with keys held plays the key it now picks") {
    wdf::LiveWDFDocument doc;
    doc.instrument = decltype(doc.instrument)::value_type{};
    wdf::SchematicComponent pitch;
    pitch.id = "KEY";
    pitch.type = "src";
    pitch.properties = {{"cv", "pitch"}, {"lastKeyAt", "Trigger"}};
    doc.components = {pitch};
    std::vector<wdf::Src> sources(1);
    sources[0].name = "KEY";
    wdf::MidiCv cv(doc, sources, 48000.);
    const std::uint8_t low[] = {0x90, 60, 100}, high[] = {0x90, 72, 100};
    cv.play(0, low, 3);
    cv.play(0, high, 3);
    cv.finish(1);
    CHECK(cv.ports()[0].buffer[0] == 1.f);
    cv.setKnob("Trigger", .5);
    cv.finish(1);
    CHECK(cv.ports()[0].buffer[0] == 0.f);
}

TEST_CASE("The Juno-106's envelope peaks and falls 20 dB after the loops its CPU's tables take") {
    wdf::LiveWDFDocument doc;
    std::string error;
    REQUIRE(wdf::LiveWDFDocument::loadFromFile("schematics/synths/Roland Juno-106.livewdf", doc, error));
    for (const auto [slider, toPeak, toTenth] : {std::array{.25, 63., 77.}, {.5, 128., 528.}, {.75, 315., 1057.}}) {
        wdf::MidiCv cv(doc, doc.toCircuit().src, 48000.);
        cv.setKnob("Attack", slider), cv.setKnob("Decay", slider), cv.setKnob("Sustain", 0.);
        const auto& env = *std::ranges::find(cv.ports(), wdf::MidiCv::Kind::adsr, &wdf::MidiCv::Port::kind);
        const std::uint8_t on[] = {0x90, 60, 100};
        cv.play(0, on, 3);
        int at = 0, peak = -1, tenth = -1;
        for (; tenth < 0 && at < 400000; ++at) {
            cv.finish(1);
            if (peak < 0 && env.buffer[0] == 5.f)
                peak = at;
            else if (peak >= 0 && env.buffer[0] <= .5f)
                tenth = at;
        }
        CHECK(std::abs(peak - toPeak * 4.2335 * 48.) <= 1.);
        CHECK(std::abs(tenth - peak - toTenth * 4.2335 * 48.) <= 1.);
    }
}

TEST_CASE("The Juno-106's portamento and LFO take the loops its CPU's tables take") {
    wdf::LiveWDFDocument doc;
    std::string error;
    REQUIRE(wdf::LiveWDFDocument::loadFromFile("schematics/synths/Roland Juno-106.livewdf", doc, error));
    constexpr double loop = 4.2335 * 48.;
    struct Loops { double slider, octave, cycle, silent, full; };
    for (const auto& [slider, octave, cycle, silent, full] : {Loops{.25, 3072. / 49., 100., 64., 189.}, {.5, 3072. / 13., 52., 130., 385.}, {.75, 3072. / 7., 32., 316., 571.}}) {
        wdf::MidiCv cv(doc, doc.toCircuit().src, 48000.);
        cv.setKnob("Portamento", 1.), cv.setKnob("Portamento Time", slider), cv.setKnob("LFO Rate", slider), cv.setKnob("LFO Delay", slider);
        const auto& lfo = *std::ranges::find(cv.ports(), wdf::MidiCv::Kind::lfo, &wdf::MidiCv::Port::kind);
        CHECK(std::abs(48000. / lfo.hz - cycle * loop) < 1.);
        CHECK(std::abs(lfo.shut / lfo.opens - silent * loop) < 1.);
        CHECK(std::abs(1. / lfo.opens - full * loop) < 1.);
        const auto& key = *std::ranges::find(cv.ports(), wdf::MidiCv::Kind::pitch, &wdf::MidiCv::Port::kind);
        const std::uint8_t low[] = {0x90, 60, 100}, high[] = {0x90, 72, 100};
        cv.play(0, low, 3), cv.play(0, high, 3);
        int at = 0;
        for (; at < 200000; ++at) {
            cv.finish(1);
            if (key.buffer[0] == 1.f)
                break;
        }
        CHECK(std::abs(at - octave * loop) <= 2.);
    }
}

TEST_CASE("A keyboard steps its arpeggio by the clock whatever the blocks, and lifts the pedal off a mono synth without a new note") {
    wdf::LiveWDFDocument doc;
    doc.instrument = decltype(doc.instrument)::value_type{};
    doc.instrument->keys = {"", "Arpeggio", "Mode", "Range", "Rate", 20., 600., 75};
    const auto steps = [&](int mode, int block) {
        wdf::Keyboard keyboard(doc, 48000.);
        keyboard.setKnob("Arpeggio", 1.);
        keyboard.setKnob("Mode", mode);
        keyboard.setKnob("Range", 1.);
        keyboard.setKnob("Rate", 1.); // 960 samples
        std::vector<std::pair<int, int>> on;
        for (int from = 0; from < 7680; from += block) {
            const auto send = [&](int offset, const std::uint8_t* bytes, int) {
                if (bytes[0] == 0x90)
                    on.emplace_back(from + offset, bytes[1]);
            };
            keyboard.start(-1, send);
            for (const int note : {67, 60, 64})
                if (const std::uint8_t key[] = {0x90, static_cast<std::uint8_t>(note), 100}; from == 0)
                    keyboard.play(0, key, 3, -1, send);
            keyboard.finish(block, send);
        }
        return on;
    };
    const auto expect = [](std::initializer_list<int> notes) {
        std::vector<std::pair<int, int>> on;
        for (const int note : notes)
            on.emplace_back(960 * static_cast<int>(on.size()), note);
        return on;
    };
    CHECK(steps(0, 64) == expect({60, 64, 67, 72, 64, 67, 60, 64})); // the keyboard ends at 75, so 76 and 79 repeat the octave below
    CHECK(steps(1, 7680) == expect({60, 64, 67, 72, 64, 67, 64, 72}));
    CHECK(steps(2, 480) == expect({67, 64, 72, 67, 64, 60, 67, 64}));

    doc.instrument->priority = "low";
    std::vector<wdf::Src> sources(2);
    for (const auto* cv : {"pitch", "gate"}) {
        auto& part = doc.components.emplace_back();
        part.id = sources[doc.components.size() - 1].name = cv;
        part.type = "src";
        part.properties["cv"] = cv;
    }
    for (const std::uint8_t lift : {64, 121}) {
        doc.instrument->retrigger = lift == 64;
        wdf::Keyboard keyboard(doc, 48000.);
        wdf::MidiCv cv(doc, sources, 48000.);
        const auto play = [&](int offset, std::uint8_t status, std::uint8_t data, std::uint8_t value) {
            const std::uint8_t bytes[] = {status, data, value};
            keyboard.play(offset, bytes, 3, cv.held(), [&](int at, const std::uint8_t* out, int size) { cv.play(at, out, size); });
        };
        play(0, 0xb0, 64, 127);
        for (const std::uint8_t note : {67, 60, 64})
            play(0, 0x90, note, 100), play(1, 0x80, note, 0);
        play(100, 0x90, 60, 100); // again under the pedal: a single-trigger synth stays legato
        cv.finish(200);
        CHECK(cv.ports()[1].buffer[100] == (doc.instrument->retrigger ? 0.f : 5.f));
        CHECK(cv.ports()[1].buffer[199] == 5.f);
        play(0, 0x80, 60, 0);
        play(10, 0xb0, lift, 0);
        cv.finish(200);
        const auto &pitch = cv.ports()[0].buffer, &gate = cv.ports()[1].buffer;
        CHECK(std::all_of(pitch.begin(), pitch.begin() + 200, [](float volts) { return volts == 0.f; }));
        CHECK(std::all_of(gate.begin(), gate.begin() + 10, [](float volts) { return volts == 5.f; }));
        CHECK(std::all_of(gate.begin() + 10, gate.begin() + 200, [](float volts) { return volts == 0.f; }));
    }
}

TEST_CASE("A second key strikes, its release strikes the key still held, and the last release ends the note") {
    wdf::LiveWDFDocument doc;
    doc.instrument = decltype(doc.instrument)::value_type{};
    wdf::SchematicComponent pitch, gate;
    pitch.id = "KEY";
    gate.id = "GATE";
    pitch.type = gate.type = "src";
    pitch.properties["cv"] = "pitch";
    gate.properties["cv"] = "gate";
    gate.values["widthMs"] = 0.; // the gap is then one sample
    doc.components = {pitch, gate};
    std::vector<wdf::Src> sources(2);
    sources[0].name = "KEY";
    sources[1].name = "GATE";
    wdf::MidiCv cv(doc, sources, 48000.);
    const std::uint8_t keys[][3] = {{0x90, 60, 100}, {0x90, 72, 100}, {0x80, 72, 0}, {0x80, 60, 0}};
    for (int k = 0; k < 4; ++k)
        cv.play(10 * k, keys[k], 3);
    cv.finish(40);
    const auto& key = cv.ports()[0].buffer;
    const auto& high = cv.ports()[1].buffer;
    CHECK((high[9] == 5.f && high[10] == 0.f && high[11] == 5.f && key[11] == 1.f));
    CHECK((high[19] == 5.f && high[20] == 0.f && high[21] == 5.f && key[21] == 0.f));
    CHECK((high[30] == 0.f && high[39] == 0.f));
}

TEST_CASE("Modern keys play and strike the last one on a keyboard that holds the lowest") {
    wdf::LiveWDFDocument doc;
    doc.instrument = decltype(doc.instrument)::value_type{};
    doc.instrument->priority = "low";
    doc.instrument->retrigger = false;
    wdf::SchematicComponent pitch, gate;
    pitch.id = "KEY";
    gate.id = "GATE";
    pitch.type = gate.type = "src";
    pitch.properties["cv"] = "pitch";
    gate.properties["cv"] = "gate";
    gate.values["widthMs"] = 0.;
    doc.components = {pitch, gate};
    std::vector<wdf::Src> sources(2);
    sources[0].name = "KEY";
    sources[1].name = "GATE";
    const std::uint8_t keys[][3] = {{0x90, 60, 100}, {0x90, 72, 100}, {0x80, 72, 0}};
    for (const bool modern : {false, true}) {
        wdf::MidiCv cv(doc, sources, 48000.);
        cv.setModern(modern);
        for (int k = 0; k < 3; ++k)
            cv.play(10 * k, keys[k], 3);
        cv.finish(30);
        const auto& key = cv.ports()[0].buffer;
        const auto& high = cv.ports()[1].buffer;
        CHECK((key[15] == (modern ? 1.f : 0.f) && key[25] == 0.f));
        CHECK((high[10] == (modern ? 0.f : 5.f) && high[15] == 5.f && high[20] == (modern ? 0.f : 5.f) && high[25] == 5.f));
    }
}

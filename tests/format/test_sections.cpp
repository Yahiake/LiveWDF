#include <catch2.hpp>

#include "format/LiveWDFFile.h"

#include <algorithm>
#include <iostream>
#include <set>
#include <string>

namespace {

wdf::LiveWDFDocument load(const std::string& path) {
    wdf::LiveWDFDocument doc;
    std::string error;
    REQUIRE(wdf::LiveWDFDocument::loadFromFile(path, doc, error));
    return doc;
}

wdf::ProfileSection found(const std::vector<wdf::ProfileSection>& sections, const std::string& type) {
    const auto section = std::ranges::find_if(sections, [&](const auto& s) { return s.type == type && !s.parts.empty(); });
    REQUIRE(section != sections.end());
    return *section;
}

bool has(const wdf::ProfileSection& section, const std::string& id) {
    return std::ranges::find(section.parts, id) != section.parts.end();
}

std::string netOf(const wdf::LiveWDFDocument& doc, const std::string& part, const std::string& pin) {
    return std::ranges::find(doc.components, part, &wdf::SchematicComponent::id)->pins.at(pin);
}

} // namespace

TEST_CASE("The Major's drawn tap is a clean cut with its feedback loop inside the power section", "[format][sections]") {
    const auto doc = load("schematics/amps/Marshall Major 1967.livewdf");
    const auto detected = doc.detectedSections();
    const auto power = found(detected, "power-amp");
    const auto preamp = found(detected, "preamp");
    for (const auto* id : {"Feedback", "V2A", "PRESENCE"}) {
        CHECK(has(power, id));
        CHECK_FALSE(has(preamp, id));
        CHECK(std::ranges::find(doc.components, id, &wdf::SchematicComponent::id)->properties.contains("powerAmp"));
    }
    CHECK_FALSE(doc.sections().front().note.starts_with("the drawn tap is no clean cut"));
}

TEST_CASE("No section takes a jack", "[format][sections]") {
    const auto doc = load("schematics/amps/Marshall JCM800 2203.livewdf");
    for (const auto& section : doc.sections())
        for (const auto* jack : {"IN1", "OUT1"})
            CHECK_FALSE(doc.inSection(*std::ranges::find(doc.components, jack, &wdf::SchematicComponent::id), section));
}

TEST_CASE("An eq section's fingerprint follows its network and nothing outside it", "[format][sections]") {
    auto doc = load("schematics/pedals_fx/Boss GE-7 Equalizer.livewdf");
    const auto eq = doc.sections().front();
    REQUIRE(eq.ports.size() == 2);
    const auto before = doc.sectionFingerprint(eq);
    auto inside = std::ranges::find_if(doc.components, [&](const auto& p) { return p.type == "cap" && has(eq, p.id); });
    auto outside = std::ranges::find_if(doc.components, [&](const auto& p) { return p.type == "res" && !has(eq, p.id); });
    outside->values["value"] *= 2.;
    CHECK(doc.sectionFingerprint(eq) == before);
    inside->values["value"] *= 2.;
    CHECK(doc.sectionFingerprint(eq) != before);
}

TEST_CASE("A Lite fitted before a wire moved inside its section is refused", "[format][sections]") {
    auto doc = load("schematics/pedals_fx/MXR Phase 90 Script.livewdf");
    const auto section = doc.sections().front();
    REQUIRE(section.fingerprint == doc.sectionFingerprint(section));
    auto part = std::ranges::find_if(doc.components, [&](const auto& p) { return p.type == "cap" && doc.inSection(p, section); });
    REQUIRE(part != doc.components.end());
    part->pins.begin()->second = std::prev(part->pins.end())->second;
    CHECK(section.fingerprint != doc.sectionFingerprint(section));
}

TEST_CASE("A rig saved with an older factory amp plays the factory file and its Lites", "[format][sections]") {
    const auto drawn = load("schematics/amps/Fender Twin Reverb AB763.livewdf");
    auto saved = drawn;
    std::erase_if(saved.components, [](const auto& p) { return p.id == "BRIGHT"; });
    saved.profileSections.resize(2);
    for (auto& section : saved.profileSections)
        section.fingerprint = "0b6bf53f6a3b9781";
    saved.followFactory(drawn);
    for (const auto& section : saved.sections()) {
        CHECK((section.fingerprint.empty() || section.fingerprint == saved.sectionFingerprint(section)));
        CHECK(saved.sectionSwitchedAsFitted(section));
    }
    CHECK(saved.sections().size() == drawn.sections().size());
}

TEST_CASE("A session from when the Pultec's rotaries were toggles opens at the toggle that played", "[format][sections]") {
    const auto drawn = load("schematics/studio/eq/Pultec EQP-1A Program Equalizer.livewdf");
    auto saved = drawn;
    std::erase_if(saved.components, [](const auto& p) { return p.type == "switch_res" && p.id != "SW2A" && p.id != "SW2B"; });
    for (const auto* id : {"SW3A-2", "SW3A-3", "SW3A-4", "SW4-2"}) {
        auto& toggle = saved.components.emplace_back();
        toggle.id = id;
        toggle.type = "switch_res";
    }
    std::ranges::find(saved.components, "SW3A-2", &wdf::SchematicComponent::id)->properties["select"] = "1";
    std::ranges::find(saved.components, "SW3A-3", &wdf::SchematicComponent::id)->properties["select"] = "1";
    saved.followFactory(drawn);
    const auto position = [&](const char* id) { return wdf::switchResPosition(*std::ranges::find(saved.components, id, &wdf::SchematicComponent::id)); };
    CHECK(position("SW3A") == 2);
    CHECK(position("SW4") == 0);
    CHECK(position("SW1") == 0);
}

TEST_CASE("A section fitted at a moved switch plays in place of the drawn one", "[format][sections]") {
    auto doc = load("schematics/amps/Mesa Boogie Dual Rectifier.livewdf");
    for (auto& part : doc.components)
        if (const auto label = part.properties.find("label"); label != part.properties.end() && label->second == "RED")
            part.properties["select"] = "1", part.properties["drawnSelect"] = "0";
    const auto sections = doc.sections();
    const auto preamp = std::ranges::find(sections, "preamp", &wdf::ProfileSection::type);
    CHECK(preamp->modelFile == "mesa-boogie-dual-rectifier-red-1-preamp.json");
    CHECK(doc.sectionSwitchedAsFitted(*preamp));
    CHECK_FALSE(doc.sectionSwitchedAsFitted(*std::ranges::find(sections, "power-amp", &wdf::ProfileSection::type)));
}

TEST_CASE("The LA-2A sidechain is found as the pilot cut it", "[format][sections]") {
    const auto doc = load("schematics/studio/dynamics/Teletronix-LA-2A.livewdf");
    const auto dynamics = found(doc.sections(), "dynamics");
    for (const auto* id : {"V3A", "V3B", "V4", "EL+", "EL-", "D1", "D2"})
        CHECK(has(dynamics, id));
    const auto control = std::ranges::find(dynamics.ports, std::string("control"), &wdf::ProfileSection::Port::role);
    REQUIRE(control != dynamics.ports.end());
    CHECK(netOf(doc, control->part, control->pin) == netOf(doc, "RE", "a"));
}

TEST_CASE("Two switch throws or two swapped equal pots are different circuits to the probes", "[format][compiled]") {
    wdf::LiveWDFDocument doc;
    const auto add = [&](const char* id, const char* type, std::map<std::string, std::string> pins, std::map<std::string, double> values) {
        wdf::SchematicComponent part;
        part.id = id, part.type = type, part.pins = std::move(pins), part.values = std::move(values);
        doc.components.push_back(part);
    };
    add("S1", "switch_res", {{"in", "a"}, {"outA", "b"}, {"outB", "c"}}, {});
    add("P1", "pot", {{"high", "a"}, {"wiper", "b"}, {"low", "c"}}, {{"totalR", 1e5}, {"pos", .25}});
    add("P2", "pot", {{"high", "b"}, {"wiper", "c"}, {"low", "a"}}, {{"totalR", 1e5}, {"pos", .75}});
    const auto drawn = doc.compiledKey();
    doc.components[0].properties["select"] = "1";
    CHECK(doc.compiledKey() != drawn);
    doc.components[0].properties["select"] = "0";
    std::swap(doc.components[1].values["pos"], doc.components[2].values["pos"]);
    CHECK(doc.compiledKey() != drawn);
}

TEST_CASE("Only an answer found by this engine at this position is used", "[format][compiled]") {
    auto doc = load("schematics/pedals_fx/Boss BD-2 Blues Driver.livewdf");
    const auto drawn = doc.toCircuit();
    const auto answer = [](const wdf::Circuit& circuit) {
        return wdf::ProbeCache::decide(circuit, "plan", 48000., 0, {}, [] { return std::string("probed"); });
    };
    doc.compiled->add({{"plan", wdf::ProbeCache::key(drawn, 48000., 0, {}, "another engine"), "stored"}});
    CHECK(answer(drawn) == "probed");
    doc.compiled->add({{"plan", wdf::ProbeCache::key(drawn, 48000., 0, {}), "stored"}});
    CHECK(answer(drawn) == "stored");
    std::ranges::find(doc.components, "pot", &wdf::SchematicComponent::type)->values["pos"] = .123;
    CHECK(answer(doc.toCircuit()) == "probed");
}

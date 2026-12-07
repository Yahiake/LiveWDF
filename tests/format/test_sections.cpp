#include <catch2.hpp>

#include "format/LiveWDFFile.h"

#include <algorithm>
#include <filesystem>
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
    const auto doc = load("schematics/amps/Marshall Major 1967 - Jumped.livewdf");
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
    const auto doc = load("schematics/amps/Marshall JCM800 2203 - High Input.livewdf");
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
    // A rig saved before its factory amp was rewired keeps the old wiring, checked against the factory file's.
    const auto drawn = load("schematics/amps/Marshall 2555 Silver Jubilee - Lead.livewdf");
    auto rig = drawn;
    auto& preamp = *std::ranges::find(rig.profileSections, "preamp", &wdf::ProfileSection::type);
    REQUIRE(preamp.fingerprint.empty());
    auto cap = std::ranges::find_if(rig.components, [&](const auto& p) { return p.type == "cap" && rig.inSection(p, preamp); });
    cap->pins.begin()->second = std::prev(cap->pins.end())->second;
    rig.fingerprintSectionsAs(drawn);
    const auto sections = rig.sections();
    const auto& played = *std::ranges::find(sections, "preamp", &wdf::ProfileSection::type);
    CHECK(played.fingerprint == drawn.sectionFingerprint(played));
    CHECK(played.fingerprint != rig.sectionFingerprint(played));
}

TEST_CASE("A device saved before its Lite shipped takes the factory file's Lite", "[format][sections]") {
    const auto drawn = load("schematics/pedals_fx/Boss DS-2 Turbo Distortion.livewdf");
    auto saved = drawn;
    saved.profileSections.clear();
    saved.fingerprintSectionsAs(drawn);
    const auto sections = saved.sections();
    const auto drive = std::ranges::find(sections, "drive", &wdf::ProfileSection::type);
    REQUIRE(drive != sections.end());
    CHECK(drive->fingerprint == saved.sectionFingerprint(*drive));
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

TEST_CASE("Print the sections of every factory schematic", "[.][sections]") {
    std::set<std::filesystem::path> files;
    for (const auto& file : std::filesystem::recursive_directory_iterator("schematics"))
        if (file.path().extension() == ".livewdf")
            files.insert(file.path());
    for (const auto& file : files) {
        const auto doc = load(file.string());
        const auto detected = doc.detectedSections();
        std::cout << "DEVICE\t" << file.parent_path().filename().string() << '\t' << doc.name << '\n';
        for (const auto& section : doc.sections()) {
            std::size_t members = 0;
            for (const auto& part : doc.components)
                members += part.type != "gnd" && part.type != "net_label" && doc.inSection(part, section);
            std::cout << "SECTION\t" << doc.name << '\t' << section.type << '\t' << (section.detected ? "detected" : "drawn") << '\t' << members << '\t';
            for (const auto& port : section.ports)
                std::cout << port.role << '=' << port.part << '.' << port.pin << ' ';
            std::cout << '\t';
            for (const auto& name : section.switches)
                std::cout << name << "; ";
            std::cout << '\t' << (section.lowPriority ? "low" : "") << '\t' << section.note << '\t';
            // How the nets alone would draw a section the file draws.
            const auto same = std::ranges::find_if(detected, [&](const auto& s) { return s.type == section.type && !s.parts.empty(); });
            if (!section.detected && same != detected.end()) {
                std::size_t drawnOnly = 0, detectedOnly = 0;
                for (const auto& part : doc.components) {
                    const bool drawn = doc.inSection(part, section), nets = has(*same, part.id);
                    drawnOnly += drawn && !nets && part.type != "gnd" && part.type != "net_label";
                    detectedOnly += nets && !drawn;
                }
                std::cout << "nets: -" << drawnOnly << " +" << detectedOnly;
            }
            std::cout << '\n';
        }
        for (const auto& refused : detected)
            if (refused.parts.empty())
                std::cout << "REFUSED\t" << doc.name << '\t' << refused.type << '\t' << refused.note << '\n';
    }
}

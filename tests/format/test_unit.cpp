#include <catch2.hpp>

#include "format/Calibrate.h"

#include <algorithm>
#include <tuple>

// Saved rigs and capture fits name units by serial, so a serial must draw the same parts on every build, every
// platform and in any part order; other tools reproduce this draw (unit-variation.md).
TEST_CASE("A unit's serial draws the same parts forever, whatever their order", "[format][unit]") {
    wdf::LiveWDFDocument doc;
    doc.tolerances = {{"res", "5% gauss2"}, {"pot", "20% unif"}};
    for (const auto& [id, type, key, nominal] : {std::tuple{"R1", "res", "value", 1e4}, {"C1", "cap", "value", 1e-6}, {"POT1", "pot", "totalR", 1e5}}) {
        auto& part = doc.components.emplace_back();
        part.id = id, part.type = type, part.values[key] = nominal;
    }
    doc.components[1].properties["tol"] = "-20%/+80%";
    doc.components[2].values["pos"] = .5;
    auto reversed = doc;
    std::ranges::reverse(reversed.components);
    for (const auto& drawn : {doc, reversed}) {
        const auto unit = wdf::withUnit(drawn, wdf::Unit::parse("4711"));
        const auto value = [&](const char* id, const char* key) {
            return std::ranges::find(unit.components, std::string(id), &wdf::SchematicComponent::id)->values.at(key);
        };
        CHECK(value("R1", "value") == Approx(10103.442206622682).epsilon(1e-12));
        CHECK(value("C1", "value") == Approx(1.7789076341658509e-06).epsilon(1e-12));
        CHECK(value("POT1", "totalR") == Approx(101010.12106708359).epsilon(1e-12));
        CHECK(value("POT1", "pos") == Approx(.5));
    }
}

TEST_CASE("Calibrate moves a trimmer to its nominal only when its test point reads outside the manual's figure", "[format][unit]") {
    wdf::LiveWDFDocument doc;
    auto& rail = doc.components.emplace_back();
    rail.id = "V1", rail.type = "rail", rail.pins["pos"] = "top", rail.values["dc"] = 10.;
    auto& trim = doc.components.emplace_back();
    trim.id = "Trim", trim.type = "pot", trim.values = {{"totalR", 1e4}, {"pos", .5}};
    trim.pins = {{"high", "top"}, {"wiper", "w"}, {"low", "0"}};
    trim.properties = {{"internal", "true"}, {"calibrate", "W 3..4 at Trim.wiper"}};
    const auto set = wdf::calibrated(doc, {}, 48000.);
    CHECK(wdf::testPointVolts(doc, set, "Trim.wiper", 48000.) == Approx(3.5).margin(1e-3));
    doc.components[1].values["pos"] = .35;
    CHECK(wdf::calibrated(doc, {}, 48000.).set.empty());
}

// A unit file is anyone's text, so what it pins must stay inside what the solver takes before it plays.
TEST_CASE("A unit file pinning huge, zero or negative values plays inside the solver's limits", "[format][unit]") {
    wdf::LiveWDFDocument doc;
    for (const auto* id : {"R1", "R2"}) {
        auto& part = doc.components.emplace_back();
        part.id = id, part.type = "res", part.values["value"] = 1e3;
    }
    CHECK(wdf::Unit::parse(R"({"serial": 7, "set": {"R1.value": 1e999}})").ideal());
    const auto unit = wdf::limited(doc, wdf::Unit::parse(R"({"serial": 1e300, "set": {"R1.value": 0, "R2.value": -1}})"));
    CHECK(unit.serial == 1ull << 53);
    CHECK(unit.set.at("R1.value") == 100.);
    CHECK(unit.set.at("R2.value") == 100.);
}

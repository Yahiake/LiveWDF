// The Input and Output terminals, and the questions the document answers about
// them (U4.2).
//
// **What these are.** The Input is where the audio enters the circuit and the
// Output is where it leaves. They are *parts*, not conventions: the user places
// them, wires them, and the plugin finds them by looking.
//
// Before this, the plugin had to *guess* where the signal went in: it looked
// for a source called "Vin", or one with a non-zero AC amplitude, and fell back
// to the first source. The signal source -- a DC voltage the circuit is built
// around -- was wearing the input's hat, and a document with two sources had no
// way to say which one the audio belonged to.
//
// **What the document answers.** `inputNet()`, `outputNet()`,
// `outputFullScaleVolts()` -- the three things the editor and the plugin both
// need, asked of the one thing they already share. They live on
// `LiveWDFDocument` rather than in the editor *and* the plugin because two
// copies of one answer is two answers.
//
// **The output voltage.** The Output terminal carries the volts the circuit
// makes at full input, and the plugin divides by it. That is LiveSPICE's
// `Speaker.V0dBFS` -- "Voltage of the full signal level at this component" --
// and it is what keeps a preamp that makes 100 volts from handing 100 to the
// audio buffer.

#include <catch2.hpp>

#include "format/ControlGroups.h"
#include "format/LiveWDFFile.h"
#include "format/PortImpedance.h"

#include <limits>
#include <string>

namespace {

/// A document with an Input terminal, a resistor and an Output terminal.
wdf::LiveWDFDocument terminalDocument(double fullScaleVolts = 1.0) {
    wdf::LiveWDFDocument doc;

    wdf::SchematicComponent in;
    in.id = "IN1";
    in.type = "in";
    in.pins = {{"sig", "audio"}};
    doc.components.push_back(in);

    wdf::SchematicComponent res;
    res.id = "R1";
    res.type = "res";
    res.pins = {{"a", "audio"}, {"b", "out"}};
    res.values = {{"value", 1000.0}};
    doc.components.push_back(res);

    wdf::SchematicComponent out;
    out.id = "OUT1";
    out.type = "out";
    out.pins = {{"sig", "out"}};
    out.values = {{"fullScaleVolts", fullScaleVolts}};
    doc.components.push_back(out);

    return doc;
}

}  // namespace

TEST_CASE("The document says where the signal goes in and out") {
    const auto doc = terminalDocument();

    CHECK(doc.inputNet() == "audio");
    CHECK(doc.outputNet() == "out");
    CHECK(doc.inputId() == "IN1");
}

TEST_CASE("A document with no terminals falls back to the named nodes") {
    // A hand-written file, or one written before the terminals existed, has no
    // Input or Output part. The old `io` names are then the answer, and the
    // plugin keeps working on it.
    wdf::LiveWDFDocument doc;
    doc.inputNode = "in";
    doc.outputNode = "out";

    CHECK(doc.inputNet() == "in");
    CHECK(doc.outputNet() == "out");
    CHECK(doc.inputId().empty());
}

TEST_CASE("The Input terminal becomes a source named after the part") {
    // The only way a WDF engine can have a signal injected is through a
    // *source*, so the Input converts to one. Naming it after the part is what
    // lets the plugin find *this* source rather than guess which of the
    // document's sources the audio belongs to.
    const auto doc = terminalDocument();
    const auto circuit = doc.toCircuit();

    REQUIRE(circuit.src.size() == 1);
    CHECK(circuit.src[0].name == "IN1");
    CHECK(circuit.src[0].a == "audio");
    CHECK(circuit.src[0].b == "0");
}

TEST_CASE("The Output terminal stamps nothing into the circuit") {
    // It is a marker that names the node to read. The node exists because some
    // other part's pin is on it.
    const auto doc = terminalDocument();
    const auto circuit = doc.toCircuit();

    // One source -- the Input. No source for the Output, and no extra
    // resistance or anything else.
    CHECK(circuit.src.size() == 1);
    CHECK(circuit.res.size() == 1);
}

TEST_CASE("The Output terminal carries the voltage the circuit makes at full input") {
    // The number the user writes so the plugin does not hand them 100 volts.
    CHECK(terminalDocument(1.0).outputFullScaleVolts() == 1.0);
    CHECK(terminalDocument(240.0).outputFullScaleVolts() == 240.0);
    CHECK(terminalDocument(12.5).outputFullScaleVolts() == 12.5);
}

TEST_CASE("A document that has not said what its output is gets the output as it is") {
    // No Output terminal, or one with no number: the honest answer is 1, which
    // scales nothing.
    wdf::LiveWDFDocument bare;
    CHECK(bare.outputFullScaleVolts() == 1.0);

    wdf::LiveWDFDocument doc = terminalDocument();
    doc.components[2].values.clear();
    CHECK(doc.outputFullScaleVolts() == 1.0);
}

TEST_CASE("A nonsense output voltage is not obeyed") {
    // A zero or negative target would divide by zero, or flip the signal's
    // sign. A document that says something impossible gets the honest answer
    // rather than a NaN in the audio path.
    CHECK(terminalDocument(0.0).outputFullScaleVolts() == 1.0);
    CHECK(terminalDocument(-5.0).outputFullScaleVolts() == 1.0);
}

TEST_CASE("Calibrated mic drive is explicit and survives reopening", "[format][terminals]") {
    auto doc = terminalDocument();
    auto& input = doc.components.front().values;
    input["fullScaleVolts"] = .01;
    REQUIRE(doc.inputVoltsPerFullScale() == 1.);
    input["referenceMillivoltsRms"] = -.1;
    REQUIRE(doc.inputVoltsPerFullScale() == 1.);
    input["referenceMillivoltsRms"] = 7.74;
    wdf::LiveWDFDocument back;
    std::string error;
    REQUIRE(wdf::LiveWDFDocument::fromJson(doc.toJson(), back, error));
    CHECK(back.inputVoltsPerFullScale() == Approx(.08694727161927697));
}

TEST_CASE("The Input and Output terminals survive a save and reopen") {
    // The file format is what carries them between the editor and the plugin,
    // so a terminal that does not survive the round trip is a terminal the
    // plugin cannot find.
    const auto doc = terminalDocument(240.0);
    const auto json = doc.toJson();

    wdf::LiveWDFDocument back;
    std::string error;
    REQUIRE(wdf::LiveWDFDocument::fromJson(json, back, error));

    REQUIRE(back.components.size() == 3);
    // **The reopen names the net the terminal is, not the name the sheet used to
    // carry it.** A `.livewdf` file stores no net names, so the one name the
    // reopen has for the Input's net is the one the terminal itself gives it --
    // `in`, `out`, `0` -- and the hand-written `"audio"` above is a name that
    // only ever existed inside one in-memory document.
    CHECK(back.inputNet() == "in");
    CHECK(back.outputNet() == "out");
    CHECK(back.outputFullScaleVolts() == 240.0);
}

TEST_CASE("A document permits Preview input padding only when explicitly saved") {
    auto document = terminalDocument();
    const auto existing = document.toJson();
    document.allowPreviewInputPad = true;
    wdf::LiveWDFDocument loaded;
    std::string error;
    REQUIRE(wdf::LiveWDFDocument::fromJson(document.toJson(), loaded, error));
    CHECK(loaded.allowPreviewInputPad);
    REQUIRE(wdf::LiveWDFDocument::fromJson(existing, loaded, error));
    CHECK_FALSE(loaded.allowPreviewInputPad);
}

TEST_CASE("Manual Preview pad is optional, bounded and independent of automatic padding", "[format][terminals]") {
    auto doc = terminalDocument();
    CHECK(doc.toJson().find("previewPadDb") == std::string::npos);
    wdf::LiveWDFDocument loaded;
    std::string error;
    for (const double db : {12.5, 24.}) {
        doc.previewPadDb = db;
        REQUIRE(wdf::LiveWDFDocument::fromJson(doc.toJson(), loaded, error));
        CHECK(loaded.previewPadDb == db);
        CHECK_FALSE(loaded.allowPreviewInputPad);
    }
    for (const std::string value : {"0", "-1", "25", "\"12\""}) {
        REQUIRE(wdf::LiveWDFDocument::fromJson("{\"version\":3,\"previewPadDb\":" + value + "}", loaded, error));
        CHECK(loaded.previewPadDb == 0.);
    }
    doc.previewPadDb = std::numeric_limits<double>::infinity();
    const auto withoutPad = doc.toJson();
    CHECK(withoutPad.find("previewPadDb") == std::string::npos);
    loaded.previewPadDb = 12.;
    REQUIRE(wdf::LiveWDFDocument::fromJson(withoutPad, loaded, error));
    CHECK(loaded.previewPadDb == 0.);
}

TEST_CASE("External impedance ranges are optional per terminal and round-trip in ohms", "[format][terminals]") {
    auto doc = terminalDocument();
    CHECK_FALSE(wdf::portImpedanceRange(doc, true));
    CHECK_FALSE(wdf::portImpedanceRange(doc, false));
    auto& values = doc.components.front().values;
    values["externalMinOhms"] = 100.;
    values["externalMaxOhms"] = 100000.;
    wdf::LiveWDFDocument saved;
    std::string error;
    REQUIRE(wdf::LiveWDFDocument::fromJson(doc.toJson(), saved, error));
    const auto range = wdf::portImpedanceRange(saved, true);
    REQUIRE(range);
    CHECK_FALSE(wdf::portImpedanceRange(saved, false));
    CHECK(range->ohmsAt(1.) == Approx(100000.));
    for (double ohms : {100., 1000., 10000., 100000.})
        CHECK(range->ohmsAt(range->positionForOhms(ohms)) == Approx(ohms));
    values["externalDefaultOhms"] = 5900.;
    const auto preset = wdf::portImpedanceRange(doc, true);
    REQUIRE(preset);
    CHECK(preset->ohmsAt(static_cast<float>(preset->defaultPosition)) == 5900.);
    values["externalDefaultOhms"] = 200000.;
    CHECK(wdf::portImpedanceRange(doc, true)->defaultPosition == 0.);
    values["externalMaxOhms"] = 50.;
    CHECK_FALSE(wdf::portImpedanceRange(doc, true));
}

TEST_CASE("An amp channel document contains only its preamp and the shared section", "[format][channels]") {
    auto doc = terminalDocument();
    doc.channels = {{"Clean", {"Old Clean"}, false, false, 0., 2., .9, 1.1, {}, {}},
                    {"Lead", {"Old Lead"}, true, true, 12., 4., .8, 1.2, {}, {}}};
    doc.components[1].properties["channel"] = "Clean";
    auto lead = doc.components[1];
    lead.id = "R2";
    lead.properties["channel"] = "Lead";
    doc.components.push_back(lead);
    auto channelSwitch = doc.components[1];
    channelSwitch.id = "S1";
    channelSwitch.type = "switch_res";
    channelSwitch.properties = {{"label", "CHANNEL"}, {"select", "0"}};
    doc.components.push_back(channelSwitch);
    channelSwitch.id = "S2";
    channelSwitch.visual.x += 10.f;
    doc.components.push_back(channelSwitch);
    doc.channels[0].switchPositions["CHANNEL"] = 0;
    doc.channels[1].switchPositions["CHANNEL"] = 1;
    doc.channels[1].legacySwitchPositions["OLD CHANNEL"] = 1;

    wdf::LiveWDFDocument saved;
    std::string error;
    REQUIRE(wdf::LiveWDFDocument::fromJson(doc.toJson(), saved, error));
    REQUIRE(saved.channels.size() == 2);
    CHECK(saved.channels[1].legacyPresets == std::vector<std::string>{"Old Lead"});
    CHECK(saved.channels[1].legacySwitchPositions == std::map<std::string, int>{{"OLD CHANNEL", 1}});
    CHECK(saved.channels[1].experimental);

    wdf::LiveWDFDocument selected;
    REQUIRE(saved.makeChannelDocument(1, selected, error));
    CHECK(selected.channels.empty());
    CHECK(selected.components.size() == 5);
    CHECK(std::ranges::none_of(selected.components, [](const auto& part) { return part.id == "R1"; }));
    CHECK(std::ranges::any_of(selected.components, [](const auto& part) { return part.id == "R2"; }));
    const auto selectedSwitch = std::ranges::find(selected.components, "S1", &wdf::SchematicComponent::id);
    REQUIRE(selectedSwitch != selected.components.end());
    CHECK(selectedSwitch->properties.at("select") == "1");
    CHECK(selectedSwitch->properties.at("channelFixed") == "1");
    CHECK(selected.components[4].properties.at("channelFixed") == "1");
    CHECK(wdf::switchControlGroups(selected).empty());
    const auto circuit = selected.toCircuit();
    CHECK(std::ranges::none_of(circuit.res, [](const auto& r) { return r.name == "S1_A"; }));
    CHECK(std::ranges::any_of(circuit.res, [](const auto& r) {
        return r.name == "S1_B" && r.value == Approx(0.01);
    }));
    CHECK(selected.outputFullScaleVolts() == 4.);
    CHECK(selected.outputTrim(false) == .8);
    CHECK(selected.outputTrim(true) == 1.2);
    CHECK(selected.allowPreviewInputPad);
    CHECK(selected.previewPadDb == 12.);
}

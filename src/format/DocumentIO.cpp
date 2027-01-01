#include "format/Document.h"

#include "format/Json.h"

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <map>
#include <optional>
#include <queue>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

// The pin frame and the drawing's own nets: a `.livewdf` file stores geometry,
// and the connectivity it means is derived on load -- see the version note in
// `Document.h` and the derivation in `format/SchematicNets.h`.
#include "format/PartLibrary.h"
#include "format/SchematicNets.h"

namespace wdf {

std::string LiveWDFDocument::toJson() const {
    json::Value root(extra);
        root["version"] = version;
        root["name"] = name;
        root["category"] = category;
        root["author"] = author;
        root["description"] = description;
        if (!powerAmpProfile.empty())
            root["powerAmpProfile"] = powerAmpProfile;
        if (!profileSections.empty()) {
            json::Value sectionsJson(json::Type::Array);
            for (const auto& section : profileSections) {
                json::Value entry(json::Type::Object);
                entry["id"] = section.id;
                entry["type"] = section.type;
                json::Value ports(json::Type::Array), held(json::Type::Array);
                for (const auto& port : section.ports) {
                    json::Value portJson(json::Type::Object);
                    portJson["role"] = port.role;
                    portJson["part"] = port.part;
                    portJson["pin"] = port.pin;
                    ports.arrVal.push_back(std::move(portJson));
                }
                for (const auto& rail : section.held)
                    held.arrVal.push_back(json::Value(rail));
                if (!ports.arrVal.empty())
                    entry["ports"] = std::move(ports);
                if (!held.arrVal.empty())
                    entry["held"] = std::move(held);
                if (!section.modelFile.empty())
                    entry["model"]["file"] = section.modelFile;
                if (!section.modelInline.empty())
                    entry["model"]["inline"] = section.modelInline;
                if (!section.fingerprint.empty())
                    entry["fingerprint"] = section.fingerprint;
                for (const auto& [name, position] : section.when)
                    entry["when"][name] = position;
                if (const auto& trem = section.tremolo; !trem.sw.empty()) {
                    entry["tremolo"]["switch"] = trem.sw;
                    entry["tremolo"]["gain"] = trem.gain;
                    if (!trem.bias.empty())
                        entry["tremolo"]["bias"] = trem.bias;
                    json::Value parts(json::Type::Array);
                    for (const auto& part : trem.parts)
                        parts.arrVal.push_back(json::Value(part));
                    entry["tremolo"]["parts"] = std::move(parts);
                }
                sectionsJson.arrVal.push_back(std::move(entry));
            }
            root["profileSections"] = std::move(sectionsJson);
        }
        if (instrument) {
            root["instrument"]["priority"] = instrument->priority;
            root["instrument"]["retrigger"] = instrument->retrigger;
            if (!instrument->fullReady)
                root["instrument"]["fullReady"] = false;
            std::vector<json::Value> sets;
            for (const auto& set : instrument->voices) {
                json::Value entry;
                entry["count"] = set.count;
                entry["assign"] = set.rotate ? "rotate" : "oldest";
                if (!set.unison.empty())
                    entry["unison"] = set.unison;
                entry["notes"] = std::vector<json::Value>(set.notes.begin(), set.notes.end());
                entry["out"] = set.out;
                entry["in"] = std::vector<json::Value>(set.in.begin(), set.in.end());
                entry["parts"] = std::vector<json::Value>(set.parts.begin(), set.parts.end());
                sets.push_back(std::move(entry));
            }
            if (!sets.empty())
                root["instrument"]["voices"] = std::move(sets);
        }
        if (allowPreviewInputPad)
            root["allowPreviewInputPad"] = true;
        if (previewPadDb > 0. && validPreviewPadDb(previewPadDb))
            root["previewPadDb"] = previewPadDb;
        if (oversampling > 1)
            root["oversampling"] = oversampling;
        for (const auto& [key, spec] : tolerances)
            root["tolerances"][key] = spec;

        json::Value io(json::Type::Object);
        io["inputNode"] = inputNode;
        io["outputNode"] = outputNode;
        io["groundNode"] = groundNode;
        root["io"] = io;

        json::Value comps(json::Type::Array);
        for (const auto& c : components) {
            json::Value jc(json::Type::Object);
            jc["id"] = c.id;
            jc["type"] = c.type;

            // **No `pins`.** What a pin is joined to is where it is drawn, and
            // the wires below are the drawing; a stored map of pin names is a
            // second account of the same thing, which is how a file came to be
            // able to name a net it had not drawn (a floating node) or claim one
            // net for two conflicting rails. `DocumentIO` derives the answer on
            // load instead, and refuses a file that still carries one.
            //
            // Likewise no `properties["node"]`: a rail used to name the net it
            // drives, and it feeds whatever net it is drawn onto.

            json::Value vals(json::Type::Object);
            for (const auto& [k, v] : c.values)
                vals[k] = v;
            jc["values"] = vals;

            json::Value props(json::Type::Object);
            for (const auto& [k, s] : c.properties) {
                // **The rail's `node` is not written.** It names the net a
                // source drives, and a source feeds whatever net it is drawn
                // onto -- the field is a display label, kept in memory so the
                // inspector can show it next to the rail's value. It is not the
                // answer to anything electrical, so a file that carried it
                // would be carrying a name beside a pin again: the same lie the
                // refusal gate below exists to catch. The label survives a
                // reopen anyway, because it is the part's id.
                if (k == "node")
                    continue;
                props[k] = s;
            }
            jc["properties"] = props;

            json::Value vis(json::Type::Object);
            vis["x"] = c.visual.x;
            vis["y"] = c.visual.y;
            vis["rotation"] = c.visual.rotation;
            vis["flipped"] = c.visual.flipped;
            jc["visual"] = vis;

            comps.arrVal.push_back(std::move(jc));
        }
        root["components"] = comps;

        json::Value wiresArr(json::Type::Array);
        for (const auto& w : wires) {
            json::Value jw(json::Type::Object);

            // **No `net`.** A wire's net is the net its points are drawn on, and
            // the points below are the drawing. Storing the name as well is what
            // let a wire say it belonged to a net its ends do not touch.
            json::Value pts(json::Type::Array);
            for (const auto& pt : w.points) {
                json::Value jpt(json::Type::Object);
                jpt["x"] = pt.x;
                jpt["y"] = pt.y;
                pts.arrVal.push_back(std::move(jpt));
            }
            jw["points"] = pts;
            wiresArr.arrVal.push_back(std::move(jw));
        }
        root["wires"] = wiresArr;

        // **No `probes`.** A probe is a `scope` part on the sheet, which is part
        // of the drawing above; `allProbes()` answers where they are. What a
        // `probes` array stored instead was a net *name*, a reference into
        // connectivity by string. A document that brings one still gets one at
        // build time (a caller that already knows the net it wants), and a file
        // that carries one non-empty is refused below.

        if (!potOrder.empty() || !switchOrder.empty()) {
            json::Value layout(json::Type::Object);
            if (!potOrder.empty()) {
                json::Value pArr(json::Type::Array);
                for (const auto& p : potOrder)
                    pArr.arrVal.push_back(json::Value(p));
                layout["pots"] = pArr;
            }
            if (!switchOrder.empty()) {
                json::Value sArr(json::Type::Array);
                for (const auto& s : switchOrder)
                    sArr.arrVal.push_back(json::Value(s));
                layout["switches"] = sArr;
            }
            root["layout"] = layout;
        }

        return root.serialize(2);}

// Released files name variants that are now the one card of their part.
static std::string renamedModel(const std::string& name) {
    static const std::map<std::string, std::string> renamed{
        {"AC128-DAFx-Cap", "AC128"}, {"OC44-DAFx-Cap", "OC44"},
        {"2N3904-MiSTer", "2N3904"}, {"2N3906-MiSTer", "2N3906"},
        {"2N3904-MiSTer-IKF", "2N3904"}, {"2N3906-MiSTer-IKF", "2N3906"}, {"1N34A-MiSTer", "1N34A"},
        {"2N3904-onsemi", "2N3904"}, {"2N3906-onsemi", "2N3906"},
        {"1N914-Nexperia", "1N914"}, {"1N914-Nexperia-LowLeakage", "1N914"},
        {"1S2075-LowLeakage", "1S2075"}, {"1N4002-LowLeakage", "1N4002"},
        {"RC4558-Class-AB", "RC4558"}, {"NJM4558-Class-AB", "JRC4558"},
        {"TL082-Class-AB", "TL082"}, {"LM741-Class-AB", "LM741"},
        {"12AX7A", "12AX7"}, {"12AX7ASYL", "12AX7"}, {"7025", "12AX7"}, {"ECC83", "12AX7"}, {"ECC81", "12AT7"},
        {"KOREN-EL34", "EL34"}, {"KOREN-EL34PAIR", "EL34PAIR"}, {"KOREN-6L6GC", "6L6GC"},
        {"KOREN-6L6GCPAIR", "6L6GCPAIR"}, {"KOREN-EL84", "EL84"}, {"KOREN-6V6S", "6V6S"}, {"Koren-6V6S", "6V6S"}};
    const auto it = renamed.find(name);
    return it == renamed.end() ? name : it->second;
}

bool LiveWDFDocument::fromJson(const std::string& jsonStr, LiveWDFDocument& doc, std::string& error) {
    json::Value root;
        if (!json::Value::parse(jsonStr, root, error))
            return false;

        static const std::set<std::string> known{"version", "name", "category", "author", "description", "powerAmpProfile", "profileSections",
            "instrument", "allowPreviewInputPad", "previewPadDb", "oversampling", "tolerances", "io", "inputNode", "outputNode", "groundNode",
            "probes", "components", "wires", "layout"};
        doc.extra.clear();
        for (const auto& [key, block] : root.objVal)
            if (!known.contains(key))
                doc.extra[key] = block;

        doc.version = root["version"].asInt(1);
        doc.name = root["name"].asString("Untitled Circuit");
        doc.category = root["category"].asString("Custom");
        doc.author = root["author"].asString("");
        doc.description = root["description"].asString("");
        doc.powerAmpProfile = root["powerAmpProfile"].asString("");
        doc.allowPreviewInputPad = root["allowPreviewInputPad"].asBool(false);
        doc.instrument.reset();
        if (const auto& instrument = std::as_const(root)["instrument"]; instrument.isObject())
        {
            doc.instrument = Instrument{instrument["priority"].asString("last"), instrument["retrigger"].asBool(true), {}, instrument["fullReady"].asBool(true)};
            for (const auto& entry : instrument["voices"].arrVal) {
                auto& set = doc.instrument->voices.emplace_back();
                set.count = std::max(1, entry["count"].asInt(1));
                set.rotate = entry["assign"].asString("oldest") == "rotate";
                set.unison = entry["unison"].asString();
                for (const auto& note : entry["notes"].arrVal)
                    set.notes.push_back(note.asInt());
                set.out = entry["out"].asString();
                for (const auto& net : entry["in"].arrVal)
                    set.in.push_back(net.asString());
                for (const auto& part : entry["parts"].arrVal)
                    set.parts.push_back(part.asString());
            }
        }
        const double padDb = root["previewPadDb"].asDouble();
        doc.previewPadDb = validPreviewPadDb(padDb) ? padDb : 0.;
        const int oversampling = root["oversampling"].asInt(1);
        doc.oversampling = oversampling == 2 || oversampling == 4 ? oversampling : 1;
        for (const auto& [key, spec] : root["tolerances"].objVal)
            doc.tolerances[key] = spec.asString();

        // ==========================================================================
        // **A version-3 document is a drawing, and a file that *names*
        // connectivity is not one.**
        //
        // Nets come from the geometry below, by `format/SchematicNets.h` -- the
        // way Celine's `Schematic::extractNets()` and LiveSPICE's `RebuildNodes()`
        // read a sheet. Versions 1 and 2 stored connectivity as strings beside
        // the parts instead: a `pins` map on every component, a `net` on every
        // wire, a `probes` array of net names. That is a second account of the
        // same drawing, and a second account can *lie* -- a pin named onto a net
        // it was drawn nowhere near (a floating node), or two rails claiming one
        // net for conflicting values. Such a file is refused, and not quietly
        // re-read: running something the user did not draw, with no way to see
        // the difference, is how "it worked when I opened it" becomes a bug hunt
        // with no suspect. A legacy sheet is migrated by stripping the names
        // down to the drawing, where the difference can be seen and compared one
        // file at a time -- not decided at every open.
        //
        // The shape is checked as well as the version number, because a file can
        // claim a version and still carry the fields only old versions wrote.
        // ==========================================================================

        const json::Value& sheet = root; // reading must not add keys to the tree

        const auto hasKey = [](const json::Value& obj, const std::string& key) {
            return obj.isObject() && obj.objVal.find(key) != obj.objVal.end();
        };

        const auto refuseLegacy = [&](const std::string& what) {
            error = "This build reads a `.livewdf` file as a drawing (version " +
                    std::to_string(kLiveWDFVersion) + "); " + what +
                    " stores connectivity as names, which is a second account of the drawing "
                    "and can say something the drawing does not -- a part named onto a net it "
                    "was not drawn on, or two supplies claiming one net for different values. "
                    "Keep the geometry and drop the names to load it: the drawing is the circuit.";
            return false;
        };

        if (doc.version < kLiveWDFVersion)
            return refuseLegacy("a document of version " + std::to_string(doc.version));

        if (sheet["components"].isArray())
            for (std::size_t i = 0; i < sheet["components"].arrVal.size(); ++i) {
                const json::Value& jc = sheet["components"].arrVal[i];
                if (hasKey(jc, "pins"))
                    return refuseLegacy("component \"" +
                        (jc["id"].asString().empty() ? "entry " + std::to_string(i) : jc["id"].asString()) +
                        "\" carries a `pins` map");
            }

        if (sheet["wires"].isArray())
            for (std::size_t i = 0; i < sheet["wires"].arrVal.size(); ++i)
                if (hasKey(sheet["wires"].arrVal[i], "net"))
                    return refuseLegacy("wire entry " + std::to_string(i) + " carries a `net` name");

        if (sheet["probes"].isArray() && !sheet["probes"].arrVal.empty())
            return refuseLegacy("a `probes` array (a probe that watches the drawing is a `scope` part, and the drawing is above)");

        doc.loadWarnings.clear();

        const auto& io = root["io"];
        doc.inputNode = io["inputNode"].asString("in");
        doc.outputNode = io["outputNode"].asString("out");
        doc.groundNode = io["groundNode"].asString("0");

        doc.components.clear();
        const auto& comps = root["components"];
        if (comps.isArray()) {
            for (const auto& jc : comps.arrVal) {
                SchematicComponent c;
                c.id = jc["id"].asString();
                c.type = jc["type"].asString();

                // **No `pins` read.** The field the refusal above exists for: a
                // stored map of pin names is connectivity as strings, which is
                // how a file came to be able to name a net the drawing never
                // made. `c.pins` is filled from the drawing at the end of this
                // function, which is the one place the answer is decided.

                const auto& vals = jc["values"];
                if (vals.isObject()) {
                    for (const auto& [k, v] : vals.objVal)
                        c.values[k] = v.asDouble();
                }

                const auto& props = jc["properties"];
                if (props.isObject()) {
                    for (const auto& [k, v] : props.objVal)
                        c.properties[k] = k == "model" ? renamedModel(v.asString()) : v.asString();
                }
                if (const auto wave = props["wave"].asString("triangle"); props["cv"].asString() == "lfo" && wave != "triangle" && wave != "saw" && wave != "square") {
                    error = "LFO \"" + c.id + "\" has an unknown wave \"" + wave + "\": it is triangle, saw or square";
                    return false;
                }

                const auto& vis = jc["visual"];
                if (vis.isObject()) {
                    c.visual.x = static_cast<float>(vis["x"].asDouble());
                    c.visual.y = static_cast<float>(vis["y"].asDouble());
                    c.visual.rotation = vis["rotation"].asInt();
                    c.visual.flipped = vis["flipped"].asBool();
                }
                doc.components.push_back(std::move(c));
            }
        }

        // **There is no rail shift any more.**
        //
        // Version 2 moved a DC rail's pin from the right-hand lead to the centre
        // of its line, and the old reader moved every version-1 rail by two grids
        // at load so its drawn wire stayed joined -- which moved the part out
        // from under the artwork it was drawn with, and made a file mean two
        // different things depending on who read it. Both halves are gone: where
        // a rail's pin sits is a table fact (`format/PartLibrary.h`) that the
        // symbol and the reader both ask, so the symbol and the join can never
        // disagree; and a document whose rails were drawn against the *old*
        // symbol is a legacy document, refused above rather than moved behind
        // the user's back.

        doc.wires.clear();
        const auto& wires = root["wires"];
        if (wires.isArray()) {
            for (const auto& jw : wires.arrVal) {
                SchematicWire w;

                // **No `net` read** -- the wire's net is the net its points are
                // drawn on, and the refusal above turned down the file that
                // stored one. `w.net` is filled from the drawing below.
                const auto& pts = jw["points"];
                if (pts.isArray()) {
                    for (const auto& jpt : pts.arrVal) {
                        w.points.push_back({ static_cast<float>(jpt["x"].asDouble()),
                                             static_cast<float>(jpt["y"].asDouble()) });
                    }
                }
                doc.wires.push_back(std::move(w));
            }
        }

        doc.probes.clear();

        // **No probes read.** A probe that watches what is drawn is a `scope`
        // part on the sheet, and `allProbes()`/`probeNet()` answer it from that
        // part's `probe` pin; what a `probes` array stored instead was a net
        // *name*, a reference into connectivity by string. A file that brings
        // one non-empty was refused above, so there is nothing to read here --
        // and a document built in memory can still carry probes, where naming a
        // net is not a lie about a drawing.

        doc.profileSections.clear();
        for (const auto& entry : sheet["profileSections"].arrVal) {
            ProfileSection section;
            section.id = entry["id"].asString();
            section.type = entry["type"].asString();
            for (const auto& port : entry["ports"].arrVal)
                section.ports.push_back({port["role"].asString(), port["part"].asString(), port["pin"].asString()});
            for (const auto& rail : entry["held"].arrVal)
                section.held.push_back(rail.asString());
            section.modelFile = entry["model"]["file"].asString();
            section.modelInline = entry["model"]["inline"].asString();
            section.fingerprint = entry["fingerprint"].asString();
            for (const auto& [name, position] : entry["when"].objVal)
                section.when[name] = position.asInt();
            const auto& trem = entry["tremolo"];
            section.tremolo = {trem["switch"].asString(), trem["gain"].asString(), trem["bias"].asString(), {}};
            for (const auto& part : trem["parts"].arrVal)
                section.tremolo.parts.push_back(part.asString());
            if (section.id.empty() || (section.type != "power-amp" && section.type != "preamp" && section.type != "amp" && section.type != "eq" && section.type != "dynamics" && section.type != "drive" && section.type != "modulation" && section.type != "voice")) {
                error = "Profile section \"" + section.id + "\" needs an id and a type of power-amp, preamp, amp, eq, dynamics, drive, modulation or voice";
                return false;
            }
            if (section.modelInline.size() > 16384) {
                error = "Profile section \"" + section.id + "\" carries an inline model over 16 kB";
                return false;
            }
            doc.profileSections.push_back(std::move(section));
        }

        doc.potOrder.clear();
        doc.switchOrder.clear();
        const auto& layout = root["layout"];
        if (layout.isObject()) {
            const auto& pots = layout["pots"];
            if (pots.isArray()) {
                for (const auto& p : pots.arrVal)
                    doc.potOrder.push_back(p.asString());
            }
            const auto& switches = layout["switches"];
            if (switches.isArray()) {
                for (const auto& s : switches.arrVal)
                    doc.switchOrder.push_back(s.asString());
            }
        }

        // ==========================================================================
        // The nets the drawing makes, filled into the fields every reader asks.
        //
        // `toCircuit()`, `inputNet()`, `unconnectedPins()`, the plugin and the
        // scope all read these, so deriving them here is the one place the
        // answer is decided -- and it is decided from the parts' positions and
        // the wires, which is the only answer that cannot disagree with the
        // drawing. Two nets sharing one name is not a collision here: every
        // ground symbol names its net by the document's ground name, and
        // `Circuit` maps nodes by name, so grounding a pin in two places
        // connects them with no wire drawn across the sheet. That is how ground
        // is meant to work, and it is Celine's and LiveSPICE's mechanism.
        // ==========================================================================

        const DerivedNets nets = deriveNets(doc);

        for (std::size_t e = 0; e < doc.components.size(); ++e) {
            SchematicComponent& c = doc.components[e];
            const livewdf::editor::PartSpec* spec = livewdf::editor::findPart(c.type);

            if (spec == nullptr) {
                // A type this build does not have was *drawn*, so it keeps its
                // place -- but it has no pins to place, so nothing can join
                // through it. Saying so is the alternative to inventing a
                // position, which is what used to connect a part to something
                // it was never drawn on.
                doc.loadWarnings.push_back("Part \"" + c.id + "\" is of type \"" + c.type +
                    "\" which this build does not have: it stays where it was drawn, but it has no pins, so nothing joins through it.");
                continue;
            }

            const auto& pins = livewdf::editor::partPins(c);
            const std::vector<int>& pinNets = nets.netOfPin[e];
            for (std::size_t pi = 0; pi < pins.size() && pi < pinNets.size(); ++pi)
                if (pinNets[pi] >= 0)
                    c.pins[pins[pi]] = nets.netNames[static_cast<std::size_t>(pinNets[pi])];
        }

        for (std::size_t w = 0; w < doc.wires.size() && w < nets.netOfWire.size(); ++w)
            if (nets.netOfWire[w] >= 0)
                doc.wires[w].net = nets.netNames[static_cast<std::size_t>(nets.netOfWire[w])];

        for (const char* terminal : {"in", "out"})
            if (!doc.components.empty() && doc.terminal(terminal) == nullptr && !(doc.instrument && terminal[0] == 'i')) {
                error = std::string("This sheet has no `") + terminal + "` terminal: draw an `" + terminal + "` part where the signal "
                        + (terminal[0] == 'i' ? "enters." : "leaves.");
                return false;
            }
        return true;
}

namespace {
bool isPowerAmpPart(const SchematicComponent& part) {
    const auto mode = part.properties.find("powerAmp");
    return mode != part.properties.end() && mode->second == "1";
}
} // namespace

const SchematicComponent* LiveWDFDocument::preampTap() const {
    if (terminal("out") == nullptr)
        return nullptr;
    for (const auto& part : components) {
        const auto tap = part.properties.find("preampTap");
        if (tap == part.properties.end() || isPowerAmpPart(part))
            continue;
        const auto pin = part.pins.find(tap->second);
        if (pin != part.pins.end() && !pin->second.empty() && pin->second != groundNode)
            return &part;
    }
    return nullptr;
}

std::vector<ProfileSection> LiveWDFDocument::sections() const {
    // A section fitted at other switch throws plays in place of the drawn one while its switches sit there, also where
    // no drawn one was fitted.
    std::vector<ProfileSection> result;
    for (const auto& entry : profileSections) {
        if (std::ranges::find(result, entry.type, &ProfileSection::type) != result.end())
            continue;
        const auto variant = std::ranges::find_if(profileSections, [&](const ProfileSection& section) {
            return !section.when.empty() && section.type == entry.type && sectionSwitchedAsFitted(section);
        });
        const auto drawn = std::ranges::find_if(profileSections, [&](const ProfileSection& section) {
            return section.when.empty() && section.type == entry.type;
        });
        if (variant != profileSections.end() || drawn != profileSections.end())
            result.push_back(variant != profileSections.end() ? *variant : *drawn);
    }
    const auto* tap = preampTap();
    if (result.empty() && !powerAmpProfile.empty()) {
        // A dynamics device names its fitted sidechain in powerAmpProfile too, and has no tap.
        ProfileSection legacy;
        legacy.id = "power";
        legacy.type = tap != nullptr ? "power-amp" : "dynamics";
        legacy.modelFile = powerAmpProfile;
        for (const auto& part : components)
            if (part.values.contains("preampDc"))
                legacy.held.push_back(part.id);
        result.push_back(legacy);
    }
    for (auto& found : detectedSections()) {
        if (found.parts.empty())
            continue;
        const auto drawn = std::ranges::find(result, found.type, &ProfileSection::type);
        if (drawn == result.end()) {
            // A drawn power amp ends the preamp at its tap, wherever the nets would cut.
            if (found.type == "preamp" && tap != nullptr)
                found.parts.clear(), found.ports.clear();
            result.push_back(std::move(found));
            continue;
        }
        if (drawn->type == "eq" || drawn->type == "dynamics") {
            if (std::ranges::none_of(components, [&](const SchematicComponent& part) {
                    const auto member = part.properties.find("section");
                    return member != part.properties.end() && member->second == drawn->id;
                })) {
                if (found.id == found.type)
                    drawn->parts = found.parts;
                else  // a second sidechain
                    drawn->parts.insert(drawn->parts.end(), found.parts.begin(), found.parts.end());
            }
            if (drawn->ports.empty())
                drawn->ports = found.ports;
        }
        drawn->lowPriority = found.lowPriority;
        drawn->note = found.note;
    }
    for (auto& section : result) {
        if (section.ports.empty() && tap != nullptr && section.type == "power-amp")
            section.ports = {{"in", tap->id, tap->properties.at("preampTap")}};
        if (section.ports.empty() && tap != nullptr && section.type == "preamp")
            section.ports = {{"in", inputId(), "sig"}, {"out", tap->id, tap->properties.at("preampTap")}};
        section.switches.clear();
        for (const auto& part : components) {
            const auto label = part.properties.find("label");
            const auto& name = label != part.properties.end() && !label->second.empty() ? label->second : part.id;
            if (part.type == "switch_res" && !part.properties.contains("enabledBy") && inSection(part, section) &&
                std::ranges::find(section.switches, name) == section.switches.end())
                section.switches.push_back(name);
        }
    }
    return result;
}

bool LiveWDFDocument::inSection(const SchematicComponent& part, const ProfileSection& section) const {
    if (part.type == "in" || part.type == "out")
        return false;
    // The whole amp is fitted at the drawn throws, so it holds what the drawn preamp and power sections hold.
    if (section.type == "amp" && section.parts.empty())
        return std::ranges::any_of(profileSections, [&](const ProfileSection& drawn) {
            return drawn.when.empty() && (drawn.type == "preamp" || drawn.type == "power-amp") && inSection(part, drawn);
        });
    if (const auto member = part.properties.find("section"); member != part.properties.end())
        return member->second == section.id;
    if (!section.parts.empty())
        return std::ranges::find(section.parts, part.id) != section.parts.end();
    // An eq, dynamics, drive or modulation section nothing was found for stands for the whole sheet.
    return section.type == "power-amp" ? isPowerAmpPart(part)
         : section.type == "preamp"    ? !isPowerAmpPart(part) && !part.properties.contains("enabledBy")
                                       : section.type == "eq" || section.type == "dynamics" || section.type == "drive"
                                         || section.type == "modulation";
}

bool LiveWDFDocument::partEnabled(const SchematicComponent& part) const {
    const auto gate = part.properties.find("enabledBy");
    if (gate == part.properties.end())
        return true;
    const bool whileOff = gate->second.starts_with('!');
    const auto sw = std::ranges::find(components, whileOff ? gate->second.substr(1) : gate->second, &SchematicComponent::id);
    if (const auto at = part.properties.find("enabledAt"); at != part.properties.end() && sw != components.end())
        return ('|' + at->second + '|').find('|' + std::to_string(switchResPosition(*sw)) + '|') != std::string::npos;
    return sw != components.end() && switchResSelectsB(*sw) != whileOff;
}

bool LiveWDFDocument::sectionSwitchedAsFitted(const ProfileSection& section) const {
    // A preamp or power section fitted at the throws now set means the whole amp, fitted as drawn, was not.
    if (section.type == "amp" && std::ranges::any_of(profileSections, [&](const ProfileSection& variant) {
            return !variant.when.empty() && sectionSwitchedAsFitted(variant);
        }))
        return false;
    const auto fittedAt = [&](const SchematicComponent& part) {
        const auto label = part.properties.find("label");
        return section.when.find(label != part.properties.end() && !label->second.empty() ? label->second : part.id);
    };
    // The parts a `when` switch gates were fitted as its throw switches them.
    const auto gatedByWhen = [&](const SchematicComponent& part) {
        const auto gate = part.properties.find("enabledBy");
        if (gate == part.properties.end())
            return false;
        const auto sw = std::ranges::find(components, gate->second.substr(gate->second.starts_with('!')), &SchematicComponent::id);
        return sw != components.end() && fittedAt(*sw) != section.when.end();
    };
    return std::ranges::all_of(components, [&](const SchematicComponent& part) {
        if (const auto fitted = fittedAt(part); part.type == "switch_res" && fitted != section.when.end())
            return fitted->second < 0 || fitted->second == switchResPosition(part);
        if (part.type == "switch_res" && !part.properties.contains("liteGain")
            && (gatedByWhen(part) ? partEnabled(part) : !part.properties.contains("enabledBy") && inSection(part, section))) {
            const auto drawn = part.properties.find("drawnSelect");
            return drawn == part.properties.end() || drawn->second == std::to_string(switchResPosition(part));
        }
        return section.type == "power-amp" || !part.properties.contains("enabledBy") || isPowerAmpPart(part) || gatedByWhen(part)
            || partEnabled(part) == inSection(part, section) || part.properties.at("enabledBy") == section.tremolo.sw;
    });
}

double LiveWDFDocument::liteGain() const {
    double gain = 1.;
    for (const auto& part : components)
        if (const auto gains = part.properties.find("liteGain"); gains != part.properties.end()) {
            std::istringstream throws(gains->second);
            std::string at;
            for (int i = 0; i <= switchResPosition(part); ++i)
                std::getline(throws, at, '|');
            gain *= std::strtod(at.c_str(), nullptr);
        }
    return gain;
}

std::string LiveWDFDocument::sectionFingerprint(const ProfileSection& section) const {
    std::ostringstream text;
    text << std::setprecision(17);
    // Wiring by what each pin meets rather than by net name, so a wire moved elsewhere leaves the section's alone.
    std::map<std::string, std::set<std::string>> nets;
    for (const auto& part : components)
        for (const auto& [pin, net] : part.pins)
            nets[net].insert(part.id + '.' + pin);
    for (const auto& part : components) {
        if (!inSection(part, section))
            continue;
        text << part.id << ' ' << part.type;
        for (const auto& [pin, net] : part.pins)
            for (const auto& other : nets[net])
                text << ' ' << pin << '-' << other;
        // A knob's position is how it is played, not what was drawn.
        for (const auto& [key, value] : part.values)
            if (key != "pos")
                text << ' ' << key << '=' << value;
        if (const auto model = part.properties.find("model"); model != part.properties.end())
            text << ' ' << model->second;
        text << '\n';
    }
    for (const auto& port : section.ports) {
        std::string net;
        if (const auto part = std::ranges::find(components, port.part, &SchematicComponent::id); part != components.end())
            if (const auto pin = part->pins.find(port.pin); pin != part->pins.end())
                net = pin->second;
        text << port.role << ' ' << net << '\n';
    }
    std::uint64_t hash = 14695981039346656037ull;  // FNV-1a
    for (const unsigned char c : text.str())
        hash = (hash ^ c) * 1099511628211ull;
    std::ostringstream hex;
    hex << std::hex << std::setw(16) << std::setfill('0') << hash;
    return hex.str();
}

void LiveWDFDocument::followFactory(const LiveWDFDocument& drawn) {
    auto played = drawn;
    const auto label = [](const SchematicComponent& part) {
        const auto it = part.properties.find("label");
        return it != part.properties.end() ? it->second : part.id;
    };
    for (auto& part : played.components) {
        std::optional<int> position;
        const auto saved = std::ranges::find(components, part.id, &SchematicComponent::id);
        const auto toggles = part.properties.find("toggles");
        if (saved != components.end() && saved->properties.contains("select") && (toggles == part.properties.end()
                || (switchResThrowCount(*saved) == switchResThrowCount(part) && label(*saved) == label(part))))
            position = switchResPosition(*saved);
        else if (toggles != part.properties.end()) {
            // A selector once drawn as toggles: the last position whose toggles ("+" joins them) were all on, else
            // the empty entry's.
            std::istringstream entries(toggles->second);
            int index = 0;
            std::optional<int> off;
            bool seen = false;
            for (std::string entry; std::getline(entries, entry, '|'); ++index) {
                bool on = !entry.empty();
                std::istringstream ids(entry);
                for (std::string id; std::getline(ids, id, '+');) {
                    const auto toggle = std::ranges::find(components, id, &SchematicComponent::id);
                    seen = seen || toggle != components.end();
                    on = on && toggle != components.end() && switchResPosition(*toggle) == 1;
                }
                if (on)
                    position = index;
                else if (entry.empty())
                    off = index;
            }
            if (seen && !position)
                position = off;
        }
        if (position) {
            part.properties.try_emplace("drawnSelect", std::to_string(switchResPosition(part)));
            part.properties["select"] = std::to_string(*position);
        }
    }
    std::ranges::copy_if(profileSections, std::back_inserter(played.profileSections),
                         [](const ProfileSection& section) { return !section.modelInline.empty(); });
    *this = std::move(played);
}

LiveWDFDocument LiveWDFDocument::chosenOnFactory() const {
    LiveWDFDocument chosen;
    chosen.name = name;
    if (instrument)
        chosen.instrument = Instrument{};
    std::ranges::copy_if(components, std::back_inserter(chosen.components),
                         [](const SchematicComponent& part) {
        return part.type == "in" || part.type == "out" || part.properties.contains("select") || part.properties.contains("added");
    });
    std::ranges::copy_if(profileSections, std::back_inserter(chosen.profileSections),
                         [](const ProfileSection& section) { return !section.modelInline.empty(); });
    return chosen;
}

bool LiveWDFDocument::hasAcPowerSupply() const {
    return std::ranges::any_of(components, [](const auto& part) {
        return isPowerAmpPart(part) && (part.type == "src" || part.type == "rail") &&
               sourceModeOf(part) == SourceMode::AC;
    });
}

bool LiveWDFDocument::makePreampDocument(LiveWDFDocument& preamp, std::string& error) const {
    const auto* tap = preampTap();
    if (tap == nullptr) {
        error = "The circuit has no preamp output";
        return false;
    }
    const auto* spec = livewdf::editor::findPart(tap->type);
    if (spec == nullptr) {
        error = "The preamp output part is unavailable";
        return false;
    }
    const auto& pins = livewdf::editor::partPins(*tap);
    const auto pin = std::find(pins.begin(), pins.end(), tap->properties.at("preampTap"));
    if (pin == pins.end()) {
        error = "The preamp output pin is unavailable";
        return false;
    }
    const auto position = livewdf::editor::pinAt(*tap, static_cast<int>(pin - pins.begin()));
    auto drawing = *this;
    auto& out = drawing.components[terminal("out") - components.data()];
    const auto output = livewdf::editor::pinAt(out, 0);
    out.visual.x += static_cast<float>(position.x - output.x);
    out.visual.y += static_cast<float>(position.y - output.y);
    out.values.clear();
    out.properties.clear();
    const auto level = tap->values.find("preampFullScaleVolts");
    if (level != tap->values.end())
        out.values["fullScaleVolts"] = level->second;
    for (auto& part : drawing.components) {
        part.properties.erase("preampOnly");
        if (part.type != "rail")
            continue;
        const auto dc = part.values.find("preampDc");
        if (dc != part.values.end())
            part.values["dc"] = dc->second;
    }
    std::erase_if(drawing.components, isPowerAmpPart);
    return fromJson(drawing.toJson(), preamp, error);
}

bool LiveWDFDocument::makeDynamicsLightDocument(const std::vector<std::string>& removed, const std::string& controlPart,
                                                int controlPin, double volts, const std::string& railId,
                                                LiveWDFDocument& light, std::string& error) const {
    const auto control = std::ranges::find(components, controlPart, &SchematicComponent::id);
    if (control == components.end()) {
        error = "The Lite control pin is unavailable";
        return false;
    }
    auto drawing = *this;
    std::erase_if(drawing.components, [&](const auto& part) { return std::ranges::find(removed, part.id) != removed.end(); });
    SchematicComponent rail;
    rail.id = railId;
    rail.type = "rail";
    rail.values["dc"] = volts;
    const auto position = livewdf::editor::pinAt(*control, controlPin);
    rail.visual.x = static_cast<float>(position.x);
    rail.visual.y = static_cast<float>(position.y);
    drawing.components.push_back(std::move(rail));
    return fromJson(drawing.toJson(), light, error);
}

bool LiveWDFDocument::makeVoiceDocuments(LiveWDFDocument& shared, std::vector<LiveWDFDocument>& voices, std::string& error) const {
    const auto both = [](const SchematicComponent& part) { return part.type == "rail" || part.type == "gnd" || part.type == "net_label"; };
    const auto make = [](std::string id, std::string type) {
        SchematicComponent part;
        part.id = std::move(id);
        part.type = std::move(type);
        return part;
    };
    const auto place = [](SchematicComponent& part, int x, int y) {
        part.visual.x = part.visual.y = 0.f;
        const auto pin = livewdf::editor::pinAt(part, 0);
        part.visual.x = static_cast<float>(x - pin.x);
        part.visual.y = static_cast<float>(y - pin.y);
    };
    // A part away from the drawing, its first pin on a label named `net` and its second, if any, grounded.
    const auto attach = [&](LiveWDFDocument& drawing, SchematicComponent part, const std::string& net, bool grounded) {
        const int at = -10000 - 40 * static_cast<int>(drawing.components.size());
        auto label = make(part.id + "_NET", "net_label"), ground = make(part.id + "_GND", "gnd");
        label.properties["name"] = net;
        place(part, at, -10000);
        place(label, at, -10000);
        const auto neg = livewdf::editor::pinAt(part, 1);
        place(ground, neg.x, neg.y);
        drawing.components.push_back(std::move(label));
        if (grounded)
            drawing.components.push_back(std::move(ground));
        drawing.components.push_back(std::move(part));
    };
    auto sharedDrawing = *this;
    voices.clear();
    for (size_t k = 0; k < instrument->voices.size(); ++k) {
        const auto& set = instrument->voices[k];
        const auto inSet = [&](const SchematicComponent& part) { return std::ranges::find(set.parts, part.id) != set.parts.end(); };
        auto voice = *this;
        voice.instrument->voices.clear();
        std::erase_if(voice.components, [&](const auto& part) { return !inSet(part) && !both(part); });
        std::erase_if(sharedDrawing.components, inSet);
        attach(voice, make("VOICE_OUT", "out"), set.out, false);
        for (const auto& net : set.in) {
            auto in = make("SHARED_" + net, "src");
            in.properties["cv"] = "shared";
            attach(voice, std::move(in), net, true);
        }
        auto sum = make("VOICES_" + std::to_string(k), "src");
        sum.properties["cv"] = "voices";
        attach(sharedDrawing, std::move(sum), set.out, true);
        if (!fromJson(voice.toJson(), voices.emplace_back(), error))
            return false;
    }
    return fromJson(sharedDrawing.toJson(), shared, error);
}

void LiveWDFDocument::keepHeardParts(std::set<std::string> heard) {
    std::set<std::string> supply{groundNode};
    heard.insert(outputNet());
    for (const auto& part : components)
        if (part.type == "rail")
            for (const auto& [pin, net] : part.pins)
                supply.insert(net);
    const auto reached = [&](const SchematicComponent& part) { return std::ranges::any_of(part.pins, [&](const auto& pin) { return heard.contains(pin.second); }); };
    for (size_t before = 0; before != heard.size();) {
        before = heard.size();
        for (const auto& part : components)
            if (reached(part))
                for (const auto& [pin, net] : part.pins)
                    if (!supply.contains(net))
                        heard.insert(net);
    }
    std::erase_if(components, [&](const auto& part) { return part.type != "rail" && part.type != "gnd" && !reached(part); });
}

LiveWDFDocument LiveWDFDocument::linkedStereo() const {
    const auto shared = [](const SchematicComponent& part) { return part.type == "rail" || onChannel(part, "both"); };
    std::set<std::string> common{groundNode};
    for (const auto& part : components)
        if (shared(part))
            for (const auto& [pin, net] : part.pins)
                common.insert(net);
    auto linked = *this;
    for (const auto& part : components) {
        if (shared(part))
            continue;
        auto& right = linked.components.emplace_back(part);
        right.id += "_R";
        for (auto& [pin, net] : right.pins)
            if (!net.empty() && !common.contains(net))
                net += "_R";
        if (part.type == "in" || part.type == "out")
            right.properties["channel"] = "R";
        // A control gangs by its label, so an unlabelled one takes its left twin's id.
        if (part.type == "pot" || part.type == "varres" || part.type == "switch_res")
            right.properties.try_emplace("label", part.id);
    }
    return linked;
}

std::optional<LiveWDFDocument> LiveWDFDocument::linkedLane(std::vector<std::string>& drives) const {
    const auto linked = linkedStereo();
    const auto amplifies = [](const SchematicComponent& part) { return part.type == "opamp" || part.type == "idealopamp" || part.type == "vcvs"; };
    // These pins draw no current, and a gain cell's controls are read a sample late in the joint circuit too.
    const auto controls = [](const std::string& pin) { return pin == "control" || pin == "ecPlus" || pin == "ecMinus" || pin == "vcc" || pin == "vee"; };
    const auto reads = [&](const SchematicComponent& part, const std::string& pin) { return controls(pin) || (amplifies(part) && pin != "out"); };
    std::set<std::string> stiff{groundNode, ""}, fed, held;
    for (const auto& part : components)
        if (part.type == "rail")
            for (const auto& [pin, net] : part.pins)
                stiff.insert(net);
    for (const auto& part : components)
        if (part.type != "rail" && onChannel(part, "both"))
            for (const auto& [pin, net] : part.pins)
                if (!stiff.contains(net))
                    fed.insert(net);
    std::vector<const SchematicComponent*> right, twins;
    for (size_t i = components.size(); i < linked.components.size(); ++i)
        if (linked.partEnabled(linked.components[i]))
            right.push_back(&linked.components[i]);
    const auto any = [](const SchematicComponent& part, auto&& test) { return std::ranges::any_of(part.pins, [&](const auto& pin) { return test(pin.first, pin.second); }); };
    const auto isTwin = [&](const auto* part) { return std::ranges::find(twins, part) != twins.end(); };
    std::set<std::string> driven;
    for (size_t before = size_t(-1); before != twins.size();) {
        before = twins.size();
        for (const auto* part : right) {
            // An amplifier that reads a shared net and drives a part on it closes its loop within the sample.
            const bool closes = amplifies(*part) && any(*part, [&](const auto& pin, const auto& net) { return pin != "out" && fed.contains(net); })
                && std::ranges::any_of(twins, [&](const auto* twin) { return any(*twin, [&](const auto&, const auto& net) { return net == part->pins.at("out"); }); });
            if (!isTwin(part) && (closes || any(*part, [&](const auto& pin, const auto& net) { return !reads(*part, pin) && fed.contains(net); })))
                twins.push_back(part);
        }
        driven.clear();
        for (const auto* part : twins)
            for (const auto& [pin, net] : part->pins)
                if (!stiff.contains(net) && !fed.contains(net)) {
                    const bool stiffly = std::ranges::any_of(right, [&](const auto* other) { return amplifies(*other) && !isTwin(other) && other->pins.at("out") == net; });
                    (stiffly || reads(*part, pin) ? driven : fed).insert(net);
                }
        std::erase_if(driven, [&](const auto& net) { return fed.contains(net); });
    }
    if (std::ranges::any_of(twins, [](const auto* part) { return part->type == "in" || part->type == "out"; }))
        return {};
    // The loop from a shared net round a lane and back must be slow: every way passes a capacitor to ground or a gain cell's control.
    for (const auto& part : linked.components)
        if (part.type == "cap" && part.values.contains("value") && part.values.at("value") >= 1e-7
            && any(part, [&](const auto&, const auto& net) { return stiff.contains(net); }))
            for (const auto& [pin, net] : part.pins)
                held.insert(net);
    auto reached = fed;
    for (size_t before = 0; before != reached.size();) {
        before = reached.size();
        for (const auto* part : right)
            if (!isTwin(part) && any(*part, [&](const auto& pin, const auto& net) { return !controls(pin) && reached.contains(net) && !held.contains(net); }))
                for (const auto& [pin, net] : part->pins)
                    if (!controls(pin) && !stiff.contains(net))
                        reached.insert(net);
    }
    if (std::ranges::any_of(driven, [&](const auto& net) { return reached.contains(net) && !held.contains(net); }))
        return {};
    auto lane = *this;
    for (const auto* part : twins)
        lane.components.push_back(*part);
    drives.clear();
    for (const auto& net : driven) {
        auto& rail = lane.components.emplace_back();
        rail.id = "LINK_" + std::to_string(drives.size());
        rail.type = "rail";
        rail.pins["pos"] = net;
        drives.push_back(net.substr(0, net.size() - 2));
    }
    return lane;
}

bool LiveWDFDocument::makePowerAmpDocument(LiveWDFDocument& powerAmp, std::string& error, bool positionLevel) const {
    const auto* tap = preampTap();
    if (tap == nullptr) {
        error = "The circuit has no preamp output";
        return false;
    }
    const auto* spec = livewdf::editor::findPart(tap->type);
    if (spec == nullptr) {
        error = "The preamp output part is unavailable";
        return false;
    }
    const auto& pins = spec->pins;
    const auto pin = std::find(pins.begin(), pins.end(), tap->properties.at("preampTap"));
    if (pin == pins.end()) {
        error = "The preamp output pin is unavailable";
        return false;
    }
    auto tapPin = static_cast<int>(pin - pins.begin());
    const auto* handoff = tap;
    if (tap->type != "cap" && tap->properties.contains("preampOnly")) {
        // Without the preamp-only load the power stage sets the tap's DC, so hand
        // off through the coupling capacitor that feeds it instead of clamping it.
        const auto& net = tap->pins.at(*pin);
        const auto coupling = std::ranges::find_if(components, [&](const auto& part) {
            return part.type == "cap" && !isPowerAmpPart(part) && part.pins.size() == 2 &&
                   std::ranges::any_of(part.pins, [&](const auto& p) { return p.second == net; });
        });
        if (coupling != components.end()) {
            handoff = &*coupling;
            tapPin = handoff->pins.at(livewdf::editor::findPart("cap")->pins[0]) == net ? 0 : 1;
        }
    }
    const auto inputPin = handoff->type == "cap" ? 1 - tapPin : tapPin;
    const auto position = livewdf::editor::pinAt(*handoff, inputPin);
    auto drawing = *this;
    auto& input = drawing.components[terminal("in") - components.data()];
    const auto inputPosition = livewdf::editor::pinAt(input, 0);
    input.visual.x += static_cast<float>(position.x - inputPosition.x);
    input.visual.y += static_cast<float>(position.y - inputPosition.y);
    input.values.clear();
    input.properties.clear();
    const auto level = tap->values.find("preampFullScaleVolts");
    if (level != tap->values.end())
        input.values["referenceMillivoltsRms"] = level->second * kReferenceMillivolts;
    auto& out = drawing.components[terminal("out") - components.data()];
    for (const auto& [own, shared] : {std::pair{"powerAmpFullScaleVolts", "fullScaleVolts"},
                                      std::pair{"powerAmpPreviewTrim", "previewTrim"}})
        if (const auto value = out.values.find(own); positionLevel && value != out.values.end())
            out.values[shared] = value->second;
    if (handoff->type == "cap") {
        // The preamp hand-off has already crossed this coupling capacitor. Keep
        // a transparent DC block so the input source does not clamp the PI bias.
        auto& coupling = drawing.components[handoff - components.data()];
        coupling.values["value"] = std::max(coupling.values["value"], 1.e-3);
    }

    std::set<std::string> targetNets, railNets, supplyParts, controls;
    for (const auto& part : components) {
        if (isPowerAmpPart(part)) {
            for (const auto& [_, net] : part.pins)
                if (net != groundNode) targetNets.insert(net);
            if (const auto gate = part.properties.find("enabledBy"); gate != part.properties.end())
                controls.insert(gate->second.starts_with('!') ? gate->second.substr(1) : gate->second);
        }
        if (part.type == "rail")
            for (const auto& [_, net] : part.pins)
                if (net != groundNode) railNets.insert(net);
    }
    struct SupplyStep { std::string previous, part; };
    std::map<std::string, SupplyStep> reached;
    std::queue<std::string> pending;
    for (const auto& net : railNets) {
        reached.emplace(net, SupplyStep{});
        pending.push(net);
    }
    const auto supplyEdge = [](const auto& part) {
        return part.type == "res" || part.type == "cap" || part.type == "ind" || part.type == "diode";
    };
    while (!pending.empty()) {
        const auto net = pending.front();
        pending.pop();
        for (const auto& part : components) {
            if (isPowerAmpPart(part) || !supplyEdge(part) || part.pins.size() != 2)
                continue;
            const auto first = part.pins.begin();
            const auto second = std::next(first);
            if (first->second == groundNode || second->second == groundNode)
                continue;
            const auto* next = first->second == net ? &second->second : second->second == net ? &first->second : nullptr;
            if (next != nullptr && reached.emplace(*next, SupplyStep{net, part.id}).second)
                pending.push(*next);
        }
    }
    std::set<std::string> supplyNets = railNets;
    for (const auto& target : targetNets) {
        auto step = reached.find(target);
        while (step != reached.end() && !step->second.part.empty()) {
            supplyNets.insert(step->first);
            supplyParts.insert(step->second.part);
            step = reached.find(step->second.previous);
        }
    }
    for (const auto& part : components)
        if (supplyEdge(part) && std::ranges::any_of(part.pins, [&](const auto& pin) {
                return pin.second == groundNode;
            }) && std::ranges::any_of(part.pins, [&](const auto& pin) {
                return supplyNets.contains(pin.second);
            }))
            supplyParts.insert(part.id);

    std::erase_if(drawing.components, [&](const auto& part) {
        return part.id != tap->id && part.id != handoff->id && !supplyParts.contains(part.id) &&
               !controls.contains(part.id) && !isPowerAmpPart(part) &&
               part.type != "in" && part.type != "out" && part.type != "gnd" && part.type != "rail" &&
               part.type != "net_label";
    });
    LiveWDFDocument candidate;
    if (!fromJson(drawing.toJson(), candidate, error))
        return false;
    bool pruned;
    do {
        std::map<std::string, size_t> connections;
        for (const auto& part : candidate.components)
            for (const auto& [_, net] : part.pins)
                if (!net.empty() && part.type != "net_label") ++connections[net];
        pruned = std::erase_if(candidate.components, [&](const auto& part) {
            const bool passive = part.type == "res" || part.type == "cap" || part.type == "ind" ||
                                 part.type == "pot" || part.type == "varres";
            // A pot with one free leg is a rheostat, so a part dangles once fewer than two pins connect.
            return part.id != tap->id && part.id != handoff->id && passive && std::ranges::count_if(part.pins, [&](const auto& pin) {
                return pin.second == candidate.groundNode || connections[pin.second] != 1;
            }) < 2;
        }) != 0;
        if (pruned && !fromJson(candidate.toJson(), candidate, error))
            return false;
    } while (pruned);
    powerAmp = std::move(candidate);
    return true;
}

bool LiveWDFDocument::saveToFile(const std::string& filepath) const {
    std::ofstream f(filepath);
        if (!f.is_open()) return false;
        f << toJson();
        return true;
}

bool LiveWDFDocument::loadFromFile(const std::string& filepath, std::string& error) {
    return loadFromFile(filepath, *this, error);
}

bool LiveWDFDocument::loadFromFile(const std::string& filepath, LiveWDFDocument& doc, std::string& error) {
    std::ifstream f(filepath);
        if (!f.is_open()) {
            error = "Could not open file: " + filepath;
            return false;
        }
        std::stringstream ss;
        ss << f.rdbuf();
        return fromJson(ss.str(), doc, error);
}

} // namespace wdf

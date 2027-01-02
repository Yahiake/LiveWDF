#include "Look.h"

#include <format/Json.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <stdexcept>

namespace livewdf::view {
namespace {

using wdf::json::Value;

std::optional<Colour> colour(const Value& value) {
    std::string hex = value.asString();
    if (hex.empty() || hex[0] != '#')
        return {};
    hex.erase(0, 1);
    if (hex.size() == 3)
        hex = {hex[0], hex[0], hex[1], hex[1], hex[2], hex[2]};
    return argb(unsigned(std::stoul(hex.size() == 6 ? "ff" + hex : hex, nullptr, 16)));
}

std::vector<std::string> strings(const Value& value) {
    std::vector<std::string> all;
    for (const Value& one : value.isArray() ? value.arrVal : std::vector{value})
        if (one.isString())
            all.push_back(one.strVal);
    return all;
}

Size sizeOf(const Value& look) {
    static const std::map<std::string, Size> sizes{
        {"mini", {39, 94}},         {"small", {60, 112}}, {"medium", {67, 122}},    {"boss", {73, 129}},         {"wide", {120, 150}},       {"bb", {94, 119}},
        {"round", {150, 150}},      {"wah", {255, 90}},   {"combo", {622, 445}},    {"combo-small", {470, 390}}, {"combo-wide", {680, 520}},
        {"combo-4x10", {600, 670}}, {"head", {740, 300}}, {"module500", {38, 133}}, {"strip", {45, 400}}};
    if (const Value& size = look["size"]; size.isArray())
        return {size[0].asDouble(), size[1].asDouble()};
    const std::string form = look["form"].asString();
    if (form == "rack")
        return {483, 44.45 * look["u"].asDouble(1)};
    const auto found = sizes.find(form);
    return found == sizes.end() ? sizes.at("boss") : found->second;
}

Kind kindOf(const std::string& type) {
    static const std::map<std::string, Kind> kinds{
        {"knob", Kind::Knob},   {"slider", Kind::Slider}, {"toggle", Kind::Toggle}, {"button", Kind::Button}, {"led", Kind::Lamp},  {"jewel", Kind::Lamp},
        {"vu", Kind::Meter},    {"wheel", Kind::Wheel},   {"keys", Kind::Keyboard}, {"text", Kind::Legend},   {"rect", Kind::Plate},
        {"rocker", Kind::Rocker}, {"stomp", Kind::Stomp}, {"pad", Kind::Pad}, {"jack", Kind::Jack}, {"cable", Kind::Cable}, {"grille", Kind::Grille},
        {"cone", Kind::Cone},   {"lines", Kind::Lines},   {"wedge", Kind::Wedge},   {"plug", Kind::Plug}};
    const auto found = kinds.find(type);
    return found == kinds.end() ? Kind::Unsupported : found->second;
}

double diameter(const Value& look, const Value& item, Kind kind) {
    const Value& d = item["d"];
    if (kind != Kind::Knob || d.isNumber())
        return d.asDouble(kind == Kind::Lamp ? 3 : kind == Kind::Toggle ? 7 : kind == Kind::Jack || kind == Kind::Cable ? 12 : kind == Kind::Cone ? 300 : 11);
    const std::size_t size = d.asString() == "s" ? 0 : d.asString() == "l" ? 2 : 1;
    return look["knobSizes"][size].asDouble(std::array{11., 16., 23.}[size]);
}

void readScale(Item& item, const Value& scale) {
    for (std::size_t i = 0; i < scale.arrVal.size(); ++i) {
        const Value& mark = scale[i];
        if (mark.isString())
            item.words.push_back(mark.strVal);
        else if (mark[1].isString())
            item.stop = mark[1].strVal;
        else
            item.scale.push_back(mark.isArray() ? Point{mark[0].asDouble(), mark[1].asDouble()} : Point{double(i), mark.asDouble()});
    }
}

Item itemOf(const Value& look, Size size, const Value& it) {
    Item item;
    item.type = it["t"].asString();
    item.kind = kindOf(item.type);
    const Value& at = it[item.kind == Kind::Cable ? "from" : item.kind == Kind::Wedge ? "apex" : "at"];
    item.at = {size.w * at[0].asDouble(0.5), size.h * at[1].asDouble(0.5)};
    item.end = item.kind == Kind::Plug ? Point{it["dx"].asDouble(-1), it["dy"].asDouble()} * it["len"].asDouble(24) : Point{size.w * it["to"][0].asDouble(), size.h * it["to"][1].asDouble()};
    item.radius = size.w * it["r"].asDouble(0.46), item.from = it["from"].asDouble(), item.to = it["to"].asDouble(90);
    item.pointed = it["at"].isArray();
    item.d = diameter(look, it, item.kind);
    const Value& r = it["rect"];
    item.box = r.isArray() ? Rect{size.w * r[0].asDouble(), size.h * r[1].asDouble(), size.w * r[2].asDouble(), size.h * r[3].asDouble()}
                           : Rect::around(item.at, item.d, item.d);
    item.length = it["len"].asDouble(25), item.width = it["w"].asDouble(5), item.height = it["h"].asDouble(7);
    item.corner = it["r"].asDouble(item.kind == Kind::Grille ? 2 : 0), item.lineWidth = it["lw"].asDouble(item.kind == Kind::Lines ? 0.3 : 0.6);
    if (const Value& v = it["v"]; v.isNumber())
        item.rest = item.kind == Kind::Knob ? v.numVal / 10 : (v.numVal + 1) / 2;
    item.horizontal = it["horizontal"].asBool(), item.raised = it["raised"].asBool(), item.reversed = it["reversed"].asBool();
    item.down = it["down"].asBool(), item.lit = it["lit"].asBool(true), item.preset = it["preset"].asBool();
    if (it["on"].isBool())
        item.on = it["on"].boolVal;
    item.count = it["n"].asInt(item.kind == Kind::Lines ? 5 : 1), item.low = it["low"].asInt(), item.high = it["high"].asInt(), item.key = it["key"].asInt(-1);
    const std::string role = it["role"].asString();
    item.role = role == "name" ? FontRole::Name : role == "number" ? FontRole::Number : role == "brand" ? FontRole::Brand : FontRole::Value;
    item.pattern = it["pattern"].asString(), item.piping = colour(it["piping"]), item.pipingWidth = it["pw"].asDouble(2.5);
    item.secondsTo99 = it["secondsTo99"].asDouble(0.3);
    item.style = it["style"].asString(look["knobStyle"].asString("black"));
    item.label = it["label"].asString(), item.text = it["s"].asString(), item.unit = it["unit"].asString();
    item.colour = colour(it[item.kind == Kind::Meter ? "face" : "colour"]);
    item.cap = colour(it["cap"]), item.pointer = colour(it["pointer"]), item.ticks = colour(it["ticks"]);
    item.fill = colour(it["fill"]), item.line = colour(it["line"]);
    for (const Value& group : it["colours"].arrVal)
        item.colours.push_back(colour(group).value_or(Colour{}));
    item.input = it["in"].asString(), item.output = it["out"].asString();
    item.controls = strings(it["control"]);
    for (const auto& [name, step] : it["sets"].objVal)
        item.sets[name] = step.asString();
    // A pedal's foot switch or treadle is its bypass unless the look says otherwise.
    const bool treadle = item.kind == Kind::Stomp || (item.kind == Kind::Plate && item.raised && look["form"].asString() == "boss");
    if (item.controls.empty() && item.sets.empty() && it["bypass"].asBool(treadle))
        item.controls = {"@bypass"};
    readScale(item, it["scale"]);
    if (const Value& meter = it["meter"]; meter.isObject()) {
        const auto level = [&](const char* key) { return meter[key].isNumber() ? std::optional(meter[key].numVal) : std::nullopt; };
        item.meter = {meter["of"].asString(), level("over"), level("under")};
    }
    item.notch = {size.w * it["notch"][0].asDouble(), it["notch"][1].asDouble()};
    return item;
}

}  // namespace

bool Look::pedal() const {
    return !amp() && form != "rack" && form != "module500" && form != "strip" && form != "wah" && form != "synth";
}

std::string slug(const std::string& sheetName) {
    std::string id;
    for (const unsigned char c : sheetName)
        if (std::isalnum(c))
            id += char(std::tolower(c));
        else if (!id.ends_with('-'))
            id += '-';
    return id.ends_with('-') ? id.substr(0, id.size() - 1) : id;
}

std::map<std::string, Look> loadLooks(const std::string& json) {
    Value file;
    std::string error;
    if (!Value::parse(json, file, error))
        throw std::runtime_error("device looks: " + error);
    std::map<std::string, Look> looks;
    for (const auto& [name, it] : file.objVal) {
        Look look{.id = slug(name), .name = name, .form = it["form"].asString(), .size = sizeOf(it)};
        look.split = look.size.h * it["split"].asDouble(0.34), look.topInset = it["topInset"].asDouble(4.4);
        look.depth = look.pedal() ? std::max(look.size.w, look.size.h) * 0.035 : 0;
        look.handle = look.amp() && it["handle"].asBool() ? look.size.h * 0.04 + 6 : 0;
        look.left = it["pad"][0].asDouble(), look.above = look.handle + it["pad"][1].asDouble();
        look.right = it["pad"][2].asDouble(), look.below = look.depth + it["pad"][3].asDouble();
        look.body = colour(it["body"]).value_or(argb(0xFF888888));
        look.top = colour(it["top"]).value_or(look.body), look.tolex = colour(it["tolex"]).value_or(argb(0xFF1A1A1A));
        look.unnumbered = it["unnumbered"].asBool();
        for (const Value& item : it["items"].arrVal)
            look.items.push_back(itemOf(it, look.size, item));
        looks.emplace(look.id, std::move(look));
    }
    return looks;
}

}  // namespace livewdf::view

#include "FitRecord.h"

#include "Layout.h"

#include <format/Json.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>

namespace livewdf::view {
namespace {

using wdf::json::Value;

Jack jackOf(const Value& entry, bool out) {
    const double x = entry["at"][0].asDouble(0.5), y = entry["at"][1].asDouble(0.5);
    const std::string side = entry["side"].asString();
    // Cables show at the sides only. From behind they come out on whichever side suits the chain, from the front on the nearer one.
    if (side == "top" || side == "back")
        return {out, out ? 0.3 : 0.12};
    return {side == "right" || (side != "left" && x > 0.5), std::clamp(y, 0.05, 0.95)};
}

Item* itemAt(Look& look, const Value& index) {
    return index.isNumber() && index.asDouble() < double(look.items.size()) ? &look.items[std::size_t(index.asDouble())] : nullptr;
}

struct Fitter {
    double w, h;  // mm
    double px;    // mm, of the picture
    const std::string& pictures;

    Point point(const Value& at) const { return {at[0].asDouble() * w, at[1].asDouble() * h}; }
    Rect rect(const Value& r) const { return {r[0].asDouble() * w, r[1].asDouble() * h, r[2].asDouble() * w, r[3].asDouble() * h}; }

    void control(Item& item, const Value& entry) const {
        Photo photo;
        for (const auto& [name, layer] : entry["layers"].objVal)
            photo.layers[name] = {pictures + '/' + layer["file"].asString(), rect(layer["rect"])};
        if (const Value& name = entry["legend"]; name.isObject()) {
            const std::string side = name["side"].asString();
            photo.name = {point(name["at"]), side == "left" ? Photo::Side::Left : side == "right" ? Photo::Side::Right : side == "below" ? Photo::Side::Below : Photo::Side::Above};
        }
        photo.turns = entry["cap_at"].isArray() ? point(entry["cap_at"]) : point(entry["at"]);
        photo.numbers = entry["numbers_r_w"].asDouble() * w;
        photo.pointer = entry["pointer_deg"].asDouble();
        photo.pushed = Point{entry["pressed_by_w"][0].asDouble(), entry["pressed_by_w"][1].asDouble()} * w;
        for (const Value& face : entry["faces"].arrVal)
            photo.faces.push_back(rect(face));
        if (entry["window"].isArray())
            photo.window = rect(entry["window"]), photo.pivot = point(entry["pivot"]);

        item.at = point(entry["at"]);
        const double wide = entry["size"][0].asDouble() * w, high = entry["size"][1].asDouble() * h;
        item.box = Rect::around(item.at, wide, high);
        item.d = item.kind == Kind::Knob && entry["skirt_r_w"].isNumber() ? 2 * entry["skirt_r_w"].asDouble() * w : std::min(wide, high);
        if (const Value& travel = entry["travel"]; travel.isArray()) {
            const Point low = point(travel[0]), high = point(travel[1]);
            item.horizontal = std::abs(high.x - low.x) > std::abs(high.y - low.y);
            item.reversed = item.horizontal ? high.x < low.x : high.y > low.y;
            item.at = (low + high) * 0.5;
            if (const auto cap = photo.layers.find("cap"); cap != photo.layers.end()) {
                // Its picture has that much of the shadow round it.
                const Rect& seen = cap->second.at;
                photo.cap = {seen.x + 2 * px, seen.y + 2 * px, seen.w - 8 * px, seen.h - 9 * px};
                item.height = item.horizontal ? photo.cap.w : photo.cap.h;
                item.width = item.horizontal ? photo.cap.h : photo.cap.w;
            }
            item.length = distance(low, high) + item.height;
        }
        item.photo = std::move(photo);
    }
};

}  // namespace

std::optional<FitRecord> readFit(const std::string& json, const std::string& pictures) {
    const auto record = std::make_shared<Value>();
    std::string error;
    if (!Value::parse(json, *record, error))
        throw std::runtime_error(error);
    const Value& file = *record;
    if (file["source"].asString() != "photo")
        return {};
    if (file["verdict"].asString() != "ok")
        throw std::runtime_error("its fit failed");
    if (!file["missing"].arrVal.empty())
        throw std::runtime_error("the photograph lacks " + std::to_string(file["missing"].arrVal.size()) + " of its controls");
    if (!(file["aspect"].asDouble() > 0))
        throw std::runtime_error("its record has no aspect");

    for (const Value& entry : file["controls"].arrVal)
        for (const auto& [name, layer] : entry["layers"].objVal)
            if (const std::string& picture = layer["file"].asString(); !std::filesystem::exists(pictures + '/' + picture))
                throw std::runtime_error("there is no " + picture);

    FitRecord fit;
    const Value &in = file["jacks"]["in"][0], &out = file["jacks"]["out"][0];
    if (in.isObject() && out.isObject())
        fit.jacks = {jackOf(in, false), jackOf(out, true)};
    fit.apply = [record, pictures](const Look& drawn) {
        const Value& file = *record;
        const Rect panel = extentOf(drawn, Crop::Panel);
        Look look = drawn;
        look.photographed = true;
        look.size = {panel.w, panel.w / file["aspect"].asDouble()};
        look.left = look.right = look.above = look.below = look.depth = look.handle = 0;
        constexpr double apart = 24;  // pixels between two controls
        // Where the unit itself has them closer, the width it was measured at is enough.
        if (const double centres = file["min_centre_px"].asDouble(); centres > 0)
            look.leastWidth = file["measured_width"].asDouble() * std::min(1., apart / centres);

        const double down = look.size.h / panel.h;
        for (Item& item : look.items) {
            item.at = {item.at.x - panel.x, (item.at.y - panel.y) * down};
            item.box = {item.box.x - panel.x, (item.box.y - panel.y) * down, item.box.w, item.box.h * down};
            if (item.kind == Kind::Cable)
                item.end = {item.end.x - panel.x, (item.end.y - panel.y) * down};
        }
        constexpr double legible = 60;  // pixels a meter's window is high
        for (const Value& entry : file["controls"].arrVal)
            if (entry["kind"].asString() == "vu")
                look.leastWidth = std::max(look.leastWidth, legible / entry["window"][3].asDouble(1) * file["aspect"].asDouble());
        const Fitter fitter{look.size.w, look.size.h, look.size.w / file["size"][0].asDouble(), pictures};
        for (const Value& entry : file["controls"].arrVal)
            if (Item* item = itemAt(look, entry["item"]); item && item->type == entry["kind"].asString())
                fitter.control(*item, entry);
            else
                throw std::runtime_error("its record is of another version of the look");
        for (const Value& entry : file["legends"].arrVal)
            if (Item* text = itemAt(look, entry["text_item"]); text && text->kind == Kind::Legend)
                text->box = Rect::around(fitter.point(entry["at"]), text->box.w, entry["h_w"].asDouble() * look.size.w);
        for (const Value& word : file["doubled"].arrVal)
            for (Item& item : look.items)
                if (item.kind == Kind::Legend && item.text == word.asString())
                    item.text.clear();
        return look;
    };
    return fit;
}

}  // namespace livewdf::view

#include "Layout.h"

#include "Draw.h"
#include "Meter.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <set>

namespace livewdf::view {
namespace {

constexpr double margin = 8;  // pixels round the unit
constexpr double pi = std::numbers::pi;

std::string upper(std::string text) {
    std::ranges::transform(text, text.begin(), [](unsigned char c) { return char(std::toupper(c)); });
    return text;
}
bool same(const std::string& a, const std::string& b) { return upper(a) == upper(b); }

int indexOf(std::span<const ControlInfo> controls, const std::string& name) {
    const auto found = std::ranges::find_if(controls, [&](const ControlInfo& control) { return same(control.name, name); });
    return found == controls.end() ? -1 : int(found - controls.begin());
}

Rect extentOf(const Look& look, Crop crop) {
    double top = look.size.h, bottom = 0;
    for (const Item& item : look.items)
        if (item.kind == Kind::Knob || item.kind == Kind::Slider)
            top = std::min(top, item.at.y), bottom = std::max(bottom, item.at.y);
    constexpr double cabinet = 85;  // a hand's width of it stays around the controls
    const bool cut = crop == Crop::Panel && look.amp() && top <= bottom;
    const double from = cut ? std::max(0., top - cabinet) : 0, to = cut ? std::min(look.size.h, bottom + cabinet) : look.size.h;
    const double above = from > 0 ? 0 : look.above;
    return {-look.left, from - above, look.left + look.size.w + look.right, to - from + above + look.below};
}

std::string newKey(const Look& look) {
    static int serial = 0;
    return look.id + '#' + std::to_string(++serial);
}

// --- what is printed round a control -----------------------------------------------------------------------------

struct Mark {
    double turn;
    std::string text;
};

/// A reading as a front prints it, without its unit.
std::string printed(double value, const std::string& unit, double span) {
    char text[32];
    if (unit == "Hz" && value >= 999.5)
        std::snprintf(text, sizeof text, "%.3gk", value / 1000);
    else if (std::abs(value) >= 999.5)
        std::snprintf(text, sizeof text, "%.0f", value);
    else
        std::snprintf(text, sizeof text, "%.*g", std::abs(value) < 1 ? 2 : 3, std::abs(value) < 1e-5 * span ? 0 : value);
    return text;
}

/// The same of a switch's step.
std::string unitless(const std::string& step) {
    for (const auto& [unit, left] : {std::pair(" kHz", "k"), std::pair(" Hz", ""), std::pair(" dB", ""), std::pair(" dBu", "")})
        if (step.ends_with(unit))
            return step.substr(0, step.rfind(' ')) + left;
    return step;
}

/// A switch's own steps, else round numbers, each where the pointer stands at that reading. An even scale counts in even
/// steps; on any other the roundest numbers come first and take their room.
std::vector<Mark> scaleOf(const Item& item, const ControlInfo& control) {
    std::vector<Mark> scale;
    const auto& words = item.words.empty() ? control.steps : item.words;
    for (std::size_t i = 0; i < words.size(); ++i)
        scale.push_back({double(i) / double(std::max<std::size_t>(words.size() - 1, 1)), unitless(words[i])});
    if (!scale.empty())
        return scale;
    const std::vector<Point> tenths{{0, 0}, {1, 10}};
    const std::vector<Point>& law = item.scale.size() > 1 ? item.scale : control.law.size() > 1 ? control.law : tenths;
    const std::string& unit = item.scale.empty() ? control.unit : item.unit;
    const auto reading = [&](double turn) { return across(law, turn, &Point::x, &Point::y); };
    const double first = reading(0), last = reading(1), low = std::min(first, last), high = std::max(first, last), span = high - low;
    if (!item.stop.empty())
        scale.push_back({0, item.stop});
    const auto print = [&](double value, double room) {
        const double turn = across(law, value, &Point::y, &Point::x);
        if (value >= low - 1e-6 * span && value <= high + 1e-6 * span && std::ranges::none_of(scale, [&](const Mark& mark) { return std::abs(mark.turn - turn) < room; }))
            scale.push_back({turn, printed(value, unit, span)});
    };
    if (std::abs(reading(0.25) - std::lerp(first, last, 0.25)) + std::abs(reading(0.5) - std::lerp(first, last, 0.5)) < 0.02 * span) {
        double step = std::pow(10, std::ceil(std::log10(span)));
        for (int i = 0; span / step < 5.99; ++i)
            step /= i % 3 == 1 ? 2.5 : 2;
        for (double value = std::ceil(low / step - 1e-6) * step; value <= high + 1e-6 * span; value += step)
            print(value, 0.01);
    } else {
        print(0, 0.07);
        for (const double digits : {1., 5., 2., 3., 4., 7., 1.5, 6., 8., 2.5, 1.2, 9.})
            for (double decade = 1e5; decade > 1e-3; decade /= 10)
                for (const int sign : {1, -1})
                    print(sign * digits * decade, 0.07);
    }
    print(first, 0.07);
    print(last, 0.07);
    return scale;
}

/// Places each control's name and the numbering round it where they run into no other control or legend. Works in view pixels.
struct Printer {
    const Look& look;
    std::span<const ControlInfo> controls;
    const TextMeasure& measure;
    Layout& layout;
    std::vector<Rect> taken{};
    std::vector<Rect> plates{};
    bool edges = false, edged = false;  // whether a name may lie across its plate's edge, and whether one was refused for it

    static constexpr double Before = -1, Middle = 0, After = 1;  // of the spot the text goes

    Size sizeOf(const std::string& text, const Font& font) const { return waveform(text) ? Size{11, 7} : measure(text, font); }

    Colour behind(Point spot) const {
        Colour ground = look.amp() ? look.tolex : spot.y < look.split ? look.top : look.body;
        for (const Item& item : look.items)
            if (item.kind == Kind::Plate && item.fill && item.box.contains(spot))
                ground = *item.fill;
        return ground;
    }

    bool place(const Rect& own, Point spot, double across, double down, const std::string& text, const Font& font, int control) {
        const Size size = sizeOf(text, font);
        const Rect at = Rect::around(spot + Point{across * size.w / 2, down * size.h / 2}, size.w, size.h);
        if (!layout.toView.map(Rect{0, 0, look.size.w, look.size.h}).contains(at)
            || std::ranges::any_of(taken, [&](const Rect& other) { return other != own && other.intersects(at); }))
            return false;
        if (!edges && std::ranges::any_of(plates, [&](const Rect& plate) { return plate.contains(own) && plate.intersects(at) && !plate.contains(at); })) {
            edged = true;
            return false;
        }
        taken.push_back(at);
        const Rect box = layout.toView.inverse().map(at);
        layout.items.push_back({.kind = waveform(text) ? Kind::Wave : Kind::Legend, .control = control, .box = box, .text = text, .role = font.role,
                                .height = font.height * layout.px, .ink = behind(box.centre()).brightness() > 0.5 ? argb(0xFF1E1E1E) : argb(0xFFE8EAEC)});
        return true;
    }

    void name(const Placed& placed, const Item& item, bool numbered, const Font& bold, double room) {
        std::string legend = upper(!item.label.empty() ? item.label : placed.control >= 0 && placed.sets.empty() ? controls[std::size_t(placed.control)].name : "");
        if (const auto at = legend.find("FREQUENCY"); at != std::string::npos)
            legend.replace(at, 9, "FREQ");
        if (legend.empty() || legend[0] == '@')
            return;
        // A value a button picks, which five in a row have no room for in the names' bold.
        const Font font = !numbered && std::isdigit(static_cast<unsigned char>(legend[0])) ? Font{FontRole::Value, std::max(8., bold.height - 2)} : bold;
        const Rect area = layout.toView.map(placed.box);
        const Point centre = area.centre();
        const auto put = [&](Point spot, double across, double down) { return place(area, spot, across, down, legend, font, placed.control); };
        const auto higher = [&](double by) { return put({centre.x, area.y - by}, Middle, Before); };
        const auto left = [&] { return put({area.x - 3, centre.y}, Before, Middle); };
        const auto right = [&] { return put({area.right() + 3, centre.y}, After, Middle); };
        const auto below = [&] { return put({centre.x, area.bottom() + 1}, Middle, After); };
        const auto above = [&] { return (numbered && (higher(room + 3) || (edged && below()))) || higher(1); };
        edged = false;
        for (const bool over : {false, true}) {
            edges = over;
            if (item.horizontal ? left() || above() || below() : above() || left() || right() || below())
                return;
        }
    }

    void number(const Placed& placed, const Item& item, const Font& font) {
        std::vector<Mark> scale = scaleOf(item, controls[std::size_t(placed.control)]);
        // The ends first, then the middle, then what fits between.
        std::ranges::stable_sort(scale, {}, [](const Mark& mark) { return mark.turn < 0.01 || mark.turn > 0.99 ? 0 : std::abs(mark.turn - 0.5) < 0.01 ? 1 : 2; });
        const Rect area = layout.toView.map(placed.box);
        // The look's own lettering beside the control may already say it.
        const auto lettered = [&](const std::string& text) {
            return std::ranges::any_of(layout.items, [&](const Placed& other) {
                return other.kind == Kind::Legend && other.item >= 0 && same(other.text, text) && layout.toView.map(other.box).intersects(area.grown(30, 14));
            });
        };
        for (const auto& [at, text] : scale) {
            const double turn = item.reversed ? 1 - at : at, angle = (1.5 * turn - 0.75) * pi, cap = item.height / layout.px / 2;
            const Size size = sizeOf(text, font);
            // Off the rim, or its ticks, by as much as the text reaches towards it.
            const double off = area.w / 2 * (item.ticks ? 1.32 : 1) + 3 + std::abs(std::sin(angle)) * size.w / 2 + std::abs(std::cos(angle)) * (size.h / 2 - 2);
            const Point spot = item.kind == Kind::Knob ? polar(area.centre(), off, angle)
                               : item.horizontal       ? Point{std::lerp(area.x + cap, area.right() - cap, turn), area.bottom() + size.h / 2}
                                                       : Point{area.x - 1 - size.w / 2, std::lerp(area.bottom() - cap, area.y + cap, turn)};
            if (!lettered(text))
                place(area, spot, Middle, Middle, text, font, placed.control);
        }
    }

    void print() {
        const std::size_t count = layout.items.size();
        for (const Placed& placed : layout.items)
            switch (placed.kind) {
            case Kind::Plate:
                if (look.items[std::size_t(placed.item)].fill)
                    plates.push_back(layout.toView.map(placed.box));
                break;
            case Kind::Grille: case Kind::Cone: case Kind::Lines: case Kind::Wedge: case Kind::Cable: break;
            default: taken.push_back(layout.toView.map(placed.box));
            }
        const bool lettered = std::ranges::any_of(layout.items, [](const Placed& placed) { return placed.kind == Kind::Legend; });
        const Font bold{FontRole::Name, std::floor(std::clamp((layout.extent.h / layout.px + 2 * margin) / 56, 8., 11.))};
        const double room = measure("0", bold).h;
        const auto numbered = [&](const Placed& placed) {
            return placed.control >= 0 && (placed.kind == Kind::Knob || (placed.kind == Kind::Slider && controls[std::size_t(placed.control)].steps.size() != 2));
        };
        // By copy: placing a legend grows the list.
        for (std::size_t i = 0; i < count && !lettered; ++i)
            if (const Placed placed = layout.items[i]; placed.kind != Kind::Key)
                name(placed, look.items[std::size_t(placed.item)], numbered(placed), bold, room);
        edges = true;
        for (std::size_t i = 0; i < count && !look.unnumbered; ++i)
            if (const Placed placed = layout.items[i]; numbered(placed))
                number(placed, look.items[std::size_t(placed.item)], {FontRole::Number, lettered ? 8 : bold.height - 1});
    }
};

/// The look's own lettering gets no smaller than 8 pixels, as far as its neighbours leave it room.
void typeset(Layout& layout, const Look& look, const TextMeasure& measure) {
    constexpr double tightest = 0.75;
    const double smallest = 8 * layout.px;
    struct Type {
        Placed* placed;
        double width, drawn, height;
    };
    std::vector<Type> types;
    for (Placed& placed : layout.items)
        if (placed.kind == Kind::Legend) {
            const double drawn = placed.box.h, height = std::max(drawn, smallest);
            types.push_back({&placed, measure(placed.text, {placed.role, std::max(1., std::round(height / layout.px))}).w * layout.px, drawn, height});
        }
    for (const Type& type : types) {
        double fit = 1;
        for (const Type& other : types)
            if (const Point by = other.placed->box.centre() - type.placed->box.centre();
                type.height > type.drawn && std::abs(by.x) > layout.px && std::abs(by.y) < 0.35 * (type.height + other.height))
                fit = std::min(fit, (std::abs(by.x) - 4 * layout.px) / (type.width + other.width) * 2);
        Placed& placed = *type.placed;
        placed.narrowed = std::clamp(fit, tightest, 1.);
        placed.height = std::max(type.drawn, type.height * std::clamp(fit / tightest, 0., 1.));
        placed.ink = look.items[std::size_t(placed.item)].colour.value_or(white());
    }
    // As wide as their words, so that the numbering beside them keeps its room.
    for (const Type& type : types) {
        type.placed->onPart = std::ranges::any_of(layout.items, [&](const Placed& other) {
            return (other.kind == Kind::Button || other.kind == Kind::Rocker || other.kind == Kind::Pad) && other.box.contains(type.placed->box.centre());
        });
        type.placed->box = Rect::around(type.placed->box.centre(), type.width * type.placed->narrowed * type.placed->height / type.height, type.drawn);
    }
}

bool blackKey(int note) { return 0x54A >> note % 12 & 1; }

/// White keys first: the black ones lie over them.
void placeKeys(Layout& layout, const Item& item, int index) {
    int whites = 0;
    for (int note = item.low; note <= item.high; ++note)
        whites += !blackKey(note);
    const double w = item.box.w / std::max(1, whites);
    for (const bool black : {false, true}) {
        double x = item.box.x;
        for (int note = item.low; note <= item.high; ++note) {
            if (blackKey(note) == black)
                layout.items.push_back({.kind = Kind::Key, .item = index, .box = black ? Rect{x - w * 0.3, item.box.y, w * 0.6, item.box.h * 0.62} : Rect{x, item.box.y, w, item.box.h},
                                        .step = note, .ink = black ? argb(0xFF1C1C1C) : argb(0xFFEFECE2)});
            x += blackKey(note) ? 0 : w;
        }
    }
}

/// The smallest a control is drawn: a share of the unit's height, but not into its neighbours unless a fingertip needs the room.
double leastSize(const Look& look, const Layout& layout) {
    if (look.form == "synth")
        return 0;
    double least = (layout.extent.h + 2 * margin * layout.px) * 0.09;
    for (const Item& a : look.items)
        for (const Item& b : look.items)
            if (&a != &b && a.pointed && b.pointed && a.type != "led" && b.type != "led")
                least = std::min(least, 0.9 * distance(a.at, b.at));
    return std::max(least, 22 * layout.px);
}

Rect boxOf(const Item& item, double least) {
    const double d = std::max(item.d, least);
    switch (item.kind) {
    case Kind::Knob: return Rect::around(item.at, d, d);
    case Kind::Toggle: return Rect::around(item.at, d, 1.4 * d);
    case Kind::Lamp: return Rect::around(item.at, 2 * item.d, 2 * item.d);
    case Kind::Stomp: return Rect::around(item.at, 1.24 * d, 1.24 * d);
    case Kind::Jack: return Rect::around(item.at, d, d);
    case Kind::Cable: {
        const Cord cord = cordBetween(item.at, item.end, 1.5 * item.d);
        const auto [left, right] = std::minmax({cord.out.x, cord.c1.x, cord.c2.x, cord.in.x});
        const auto [top, bottom] = std::minmax({cord.out.y, cord.c1.y, cord.c2.y, cord.in.y});
        return {left, top, right - left, bottom - top};
    }
    case Kind::Wedge: return Rect::around(item.at, 2 * item.radius, 2 * item.radius);
    case Kind::Plug: return Rect::around(item.at + item.end * 0.5, std::abs(item.end.x) + 11, std::abs(item.end.y) + 11);
    case Kind::Slider: return Rect::around(item.at, item.horizontal ? item.length : item.width, item.horizontal ? item.width : item.length).grown(2, 2);
    default: return item.box;
    }
}

/// Binds an item to the device's controls.
Placed placedFrom(const Item& item, int index, std::span<const ControlInfo> controls, double least) {
    Placed placed{.kind = item.kind, .item = index, .box = boxOf(item, least), .text = item.text, .role = item.role};
    for (const std::string& name : item.controls)
        if (const int control = indexOf(controls, name); placed.control < 0)
            placed.control = control;
        else if (control >= 0)
            placed.linked.push_back(control);
    for (const auto& [name, step] : item.sets)
        if (const int control = indexOf(controls, name); control >= 0) {
            const auto& steps = controls[std::size_t(control)].steps;
            if (const auto at = std::ranges::find(steps, step); at != steps.end())
                placed.sets.push_back({control, double(at - steps.begin()) / double(std::max<std::size_t>(steps.size() - 1, 1))});
        }
    if (!placed.sets.empty())
        placed.control = placed.sets.front().control;
    const bool turning = item.kind == Kind::Knob || item.kind == Kind::Slider || item.kind == Kind::Toggle || item.kind == Kind::Button || item.kind == Kind::Rocker
                         || item.kind == Kind::Pad;
    placed.dim = placed.control < 0 && item.key < 0 && turning;
    const double rest = item.rest.value_or(0.5);
    placed.turn = item.kind == Kind::Knob ? 270 * rest - 135 : item.kind == Kind::Toggle ? !item.down : item.kind == Kind::Meter ? meter::angleOf(-100) : rest;
    return placed;
}

void addHits(Layout& layout, const Look& look) {
    for (std::size_t i = 0; i < layout.items.size(); ++i) {
        const Placed& placed = layout.items[i];
        if (placed.item < 0 || placed.kind == Kind::Legend)
            continue;
        const Item& item = look.items[std::size_t(placed.item)];
        const int note = placed.kind == Kind::Key ? placed.step : item.key;
        if (placed.control < 0 && note < 0)
            continue;
        const bool turns = placed.kind == Kind::Knob || placed.kind == Kind::Slider || placed.kind == Kind::Wheel;
        const Cursor cursor = !turns ? Cursor::Hand : item.horizontal ? Cursor::Horizontal : Cursor::Vertical;
        const int parts = placed.kind == Kind::Button ? item.count : 1;
        const bool round = placed.kind == Kind::Knob || placed.kind == Kind::Lamp || placed.kind == Kind::Stomp || placed.kind == Kind::Jack;
        // A cable is taken by its middle: its ends are the sockets'.
        const Rect box = placed.kind == Kind::Cable ? Rect::around(cordBetween(item.at, item.end, 1.5 * item.d).middle(), 2 * item.d, 2 * item.d) : placed.box;
        for (int part = 0; part < parts; ++part)
            layout.hits.push_back({int(i), note >= 0 ? note : part, placed.control, round, {box.x + box.w * part / parts, box.y, box.w / parts, box.h}, cursor});
    }
}

}  // namespace

Rect sliderCap(const Item& s, double turn) {
    const double travel = (2 * turn - 1) * (s.length - s.height) / 2;
    return s.horizontal ? Rect::around(s.at + Point{travel, 0}, s.height, s.width) : Rect::around(s.at - Point{0, travel}, s.width, s.height);
}

Cord cordBetween(Point out, Point in, double socket) {
    constexpr double slack = 1 / 3., plug = 0.9;  // of a socket, from its centre to where the cable leaves
    const double length = std::max(distance(in, out), 1e-9);
    const Point way = in - out, side = Point{-way.y, way.x} * ((way.x < 0 ? -1 : 1) / length);
    const double sag = slack * (1.2 * socket + 0.5 * length) + 0.6 * std::max(0., 2.8 * socket - length);
    const Point hang = (out + in) * 0.5 + Point{side.x, (1 + 2 * side.y) / 3} * sag;
    const auto leave = [&](Point from, Point towards) {
        const double reach = std::max(distance(from, towards), 1e-9);
        const Point along = (towards - from) * (1 / reach);
        return std::pair(from + along * (plug * socket), from + along * std::max(reach, (plug + 0.4) * socket));
    };
    const auto [from, c1] = leave(out, hang - way * 0.1);
    const auto [to, c2] = leave(in, hang + way * 0.1);
    return {out, from, c1, c2, to, in};
}

Size naturalSize(const Look& look, Crop crop) {
    const Rect extent = extentOf(look, crop);
    const double w = extent.w, h = look.size.h, shown = extent.h - look.depth;
    const double k = look.form == "synth" ? std::min(1440 / w, 760 / h) : h > w ? std::min(560 / std::min(h, 133.), 760 / h) : std::min({1100 / w, 440 / shown, 8.});
    return {std::round(w * k) + 2 * margin, std::round(shown * k) + 2 * margin};
}

Layout place(const Look& look, std::span<const ControlInfo> controls, Size view, const TextMeasure& measure, Crop crop) {
    Layout layout{.extent = extentOf(look, crop), .key = newKey(look)};
    const double k = std::min((view.w - 2 * margin) / layout.extent.w, (view.h - 2 * margin) / layout.extent.h);
    const Point centre = layout.extent.centre();
    layout.toView = {k, 0, 0, k, view.w / 2 - k * centre.x, view.h / 2 - k * centre.y};
    layout.px = 1 / k;
    const double least = leastSize(look, layout);
    std::set<std::string> undrawn;
    std::vector<Placed> cables;  // hang over everything
    for (std::size_t i = 0; i < look.items.size(); ++i) {
        const Item& item = look.items[i];
        (item.kind == Kind::Cable ? cables : layout.items).push_back(placedFrom(item, int(i), controls, least));
        if (item.kind == Kind::Keyboard)
            placeKeys(layout, item, int(i));
        if (item.kind == Kind::Unsupported)
            undrawn.insert(item.type);
    }
    layout.items.insert(layout.items.end(), cables.begin(), cables.end());
    if (!undrawn.empty()) {
        std::string types;
        for (const std::string& type : undrawn)
            types += ' ' + type;
        std::fprintf(stderr, "device view: %s has items without a drawing:%s\n", look.id.c_str(), types.c_str());
    }
    typeset(layout, look, measure);
    Printer{look, controls, measure, layout}.print();
    addHits(layout, look);
    return layout;
}

std::vector<Rect> pose(Layout& layout, const Look& look, const State& state) {
    std::vector<Rect> stale;
    const auto level = [&](const std::string& name) {
        const auto found = state.meters.find(name);
        return found != state.meters.end() && state.powered ? std::optional(found->second) : std::nullopt;
    };
    const auto hit = [&](int index, std::size_t placed) {
        return index >= 0 && std::size_t(index) < layout.hits.size() && layout.hits[std::size_t(index)].placed == int(placed);
    };
    bool redim = false;
    for (std::size_t i = 0; i < layout.items.size(); ++i) {
        Placed& placed = layout.items[i];
        if (placed.item < 0)
            continue;
        const Item& item = look.items[std::size_t(placed.item)];
        const Placed before = placed;
        placed.hovered = hit(state.hovered, i), placed.pressed = hit(state.pressed, i);
        const bool bound = placed.control >= 0;
        double position = 0;
        if (!placed.sets.empty())
            position = std::ranges::all_of(placed.sets, [&](const Placed::Setting& set) { return std::abs(state.position.at(std::size_t(set.control)) - set.position) < 1e-6; });
        else if (bound)
            position = state.position.at(std::size_t(placed.control));
        if (bound && !state.idle.empty() && placed.kind != Kind::Lamp)
            placed.dim = state.idle.at(std::size_t(placed.control));
        const double turned = item.reversed ? 1 - position : position;
        switch (placed.kind) {
        case Kind::Knob: if (bound) placed.turn = 270 * turned - 135; break;
        case Kind::Slider: case Kind::Wheel: case Kind::Toggle: case Kind::Rocker: if (bound) placed.turn = turned; break;
        case Kind::Button:
            placed.step = int(std::lround(position * (item.count - 1)));
            placed.lit = bound && (item.count > 1 || position > 0.5);
            break;
        case Kind::Jack: case Kind::Cable: placed.lit = bound && position > 0.5; break;
        case Kind::Pad: placed.lit = item.key >= 0 && std::ranges::find(state.notes, item.key) != state.notes.end(); break;
        case Kind::Lamp:
            if (item.meter) {
                const auto db = level(item.meter->of);
                const double reading = item.meter->of == "gain-reduction" ? -db.value_or(0) : db.value_or(0);
                placed.lit = db && (item.meter->over ? reading >= *item.meter->over : reading < item.meter->under.value_or(0));
            } else {
                placed.lit = state.powered && (bound ? position > 0.5 : item.lit);
            }
            break;
        case Kind::Meter:
            // 0 VU is +4 dBu, taken as -18 dBFS, and a VU meter is marked for a sine by its peak.
            placed.goal = meter::angleOf(level("gain-reduction").value_or(level("output").value_or(-100) + 3.01 + 18));
            placed.lit = state.powered;
            break;
        case Kind::Key: placed.lit = std::ranges::find(state.notes, placed.step) != state.notes.end(); break;
        case Kind::Legend: if (item.preset) placed.text = state.display; break;
        default: break;
        }
        redim = redim || placed.dim != before.dim || placed.text != before.text;
        if (placed != before)  // with the ticks and the shadow round it
            stale.push_back(layout.toView.map(placed.box).grown(0.4 * placed.box.w / layout.px + 4, 0.4 * placed.box.w / layout.px + 4));
    }
    if (redim)
        layout.key = newKey(look);
    return stale;
}

std::vector<Rect> tick(Layout& layout, const Look& look, double seconds) {
    std::vector<Rect> stale;
    for (Placed& placed : layout.items)
        if (placed.kind == Kind::Meter && placed.turn != placed.goal) {
            placed.turn += (placed.goal - placed.turn) * (1 - std::pow(0.01, seconds / look.items[std::size_t(placed.item)].secondsTo99));
            if (std::abs(placed.goal - placed.turn) < 0.1)
                placed.turn = placed.goal;
            stale.push_back(layout.toView.map(placed.box));
        }
    return stale;
}

int hitAt(const Layout& layout, Point point) {
    const Point at = layout.toView.inverse().map(point);
    for (std::size_t i = layout.hits.size(); i-- > 0;)
        if (const Hit& hit = layout.hits[i]; hit.round ? distance(at, hit.box.centre()) <= hit.box.w / 2 : hit.box.contains(at))
            return int(i);
    return -1;
}

}  // namespace livewdf::view

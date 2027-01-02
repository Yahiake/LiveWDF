#include "Layout.h"

#include "Draw.h"
#include "Meter.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <locale>
#include <numbers>
#include <set>
#include <tuple>
#include <sstream>

namespace livewdf::view {
namespace {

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

std::string newKey(const Look& look) {
    static int serial = 0;
    return look.id + '#' + std::to_string(++serial);
}

/// Lettering comes out a little larger than on the real device.
constexpr double enlarged = 1.2;
constexpr double readableNumber = 8;  // pixels, as `readable`
constexpr double narrowest = 0.8;     // lettering is squeezed to
constexpr double fingertip = 24;      // pixels: the least a part is taken by

constexpr double capitals = 0.85;     // of a font's height: nothing else is printed on a panel
constexpr double apart = 3;           // pixels between two texts side by side

/// Lies under the lettering.
bool isGround(Kind kind) { return kind == Kind::Grille || kind == Kind::Cone || kind == Kind::Lines || kind == Kind::Wedge || kind == Kind::Cable; }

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

/// A control without a law of its own reads 0 to 10.
const std::vector<Point>& lawOf(const ControlInfo& control) {
    static const std::vector<Point> tenths{{0, 0}, {1, 10}};
    return control.law.size() > 1 ? control.law : tenths;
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
    const std::vector<Point>& law = item.scale.size() > 1 ? item.scale : lawOf(control);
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

/// What a text runs into: a round part only within its rim.
bool meets(const Rect& text, const Placed& part) {
    const Point centre = part.box.centre();
    if (part.kind != Kind::Knob && part.kind != Kind::Stomp && part.kind != Kind::Jack && part.kind != Kind::Lamp)
        return text.intersects(part.box);
    const double radius = part.box.w / (part.kind == Kind::Lamp ? 4 : 2);  // a lamp's box holds its glow
    return distance(centre, {std::clamp(centre.x, text.x, text.right()), std::clamp(centre.y, text.y, text.bottom())}) < radius;
}

/// Places each control's name and the numbering round it where they run into no other control or legend. Works in view pixels.
struct Printer {
    const Look& look;
    std::span<const ControlInfo> controls;
    const TextMeasure& measure;
    Layout& layout;
    std::vector<Placed> taken{};  // in view pixels
    std::vector<Rect> plates{};
    bool edged = false;     // whether a name was refused for its panel's edge
    bool close = false;     // whether names take the room of the figures at once
    bool overEdge = false;  // whether the name of a control across an upright edge may lie across it too

    static constexpr double Before = -1, Middle = 0, After = 1;  // of the spot the text goes

    Size sizeOf(const std::string& text, const Font& font) const { return waveform(text) ? Size{11, 7} : Size{measure(text, font).w, capitals * font.height}; }

    Colour behind(Point spot) const {
        Colour ground = look.amp() ? look.tolex : spot.y < look.split ? look.top : look.body;
        for (const Item& item : look.items)
            if (item.kind == Kind::Plate && item.fill && item.box.contains(spot))
                ground = *item.fill;
        return ground;
    }

    /// What a control stands on, and not just its own bezel.
    static bool panel(const Rect& plate, const Rect& control) { return plate.contains(control) && plate.w * plate.h > 4 * control.w * control.h; }

    bool place(const Rect& own, Point spot, double across, double down, const std::string& text, const Font& font, int control, double narrowed = 1) {
        Size size = sizeOf(text, font);
        size.w *= narrowed;
        const Rect at = Rect::around(spot + Point{across * size.w / 2, down * size.h / 2}, size.w, size.h);
        const auto runsInto = [&](const Placed& other) { return other.box != own && meets(other.kind == Kind::Legend ? at.grown(apart, font.role == FontRole::Number ? 1.5 : 0) : at, other); };
        if (!layout.toView.map(Rect{0, 0, look.size.w, look.size.h}).contains(at) || std::ranges::any_of(taken, runsInto))
            return false;
        const auto crossed = [&](const Rect& plate) {
            return panel(plate, own) ? !plate.contains(at) : plate.intersects(at) && !plate.contains(own) && !(plate.intersects(own) && (plate.contains(at) || (overEdge && at.y >= plate.y && at.bottom() <= plate.bottom())));
        };
        if (std::ranges::any_of(plates, crossed)) {
            edged = true;
            return false;
        }
        taken.push_back({.kind = Kind::Legend, .box = at});
        const Rect box = layout.toView.inverse().map(at);
        layout.items.push_back({.kind = waveform(text) ? Kind::Wave : Kind::Legend, .control = control, .box = box, .text = text, .role = font.role,
                                .height = font.height * layout.px, .narrowed = narrowed, .ink = behind(box.centre()).brightness() > 0.5 ? argb(0xFF1E1E1E) : argb(0xFFE8EAEC)});
        return true;
    }

    /// Whether the control has its name, if it has any.
    bool name(const Placed& placed, const Item& item, bool numbered, const Font& bold, double narrowed = 1) {
        std::string legend = upper(!item.label.empty() ? item.label : placed.control >= 0 && placed.sets.empty() ? controls[std::size_t(placed.control)].name : "");
        if (const auto at = legend.find("FREQUENCY"); at != std::string::npos)
            legend.replace(at, 9, "FREQ");
        if (legend.empty() || legend == " " || legend[0] == '@')
            return true;
        // A value a button picks, which five in a row have no room for in the names' bold.
        const Font font = !numbered && std::isdigit(static_cast<unsigned char>(legend[0])) ? Font{FontRole::Value, std::min(bold.height, std::max(readable, bold.height - 2))} : bold;
        const double room = measure("0", bold).h;
        const Rect area = layout.toView.map(placed.box);
        const Point centre = area.centre();
        const auto put = [&](Point spot, double across, double down) {
            if (place(area, spot, across, down, legend, font, placed.control, narrowed))
                return true;
            if (across != Middle)
                return false;
            // Moved off the edge it lies across, but not beyond its control.
            const double half = sizeOf(legend, font).w * narrowed / 2;
            std::vector<double> aside;
            auto grounds = plates;
            grounds.push_back(layout.toView.map(Rect{0, 0, look.size.w, look.size.h}));
            for (const Rect& ground : grounds)
                for (const double edge : {ground.x, ground.right()})
                    for (const double by : {edge - half - 1 - spot.x, edge + half + 1 - spot.x})
                        if (std::abs(edge - spot.x) < half && std::abs(by) <= half + area.w / 2)
                            aside.push_back(by);
            std::ranges::sort(aside, {}, [](double by) { return std::abs(by); });
            const auto nearest = [&](Point text) {
                const auto far = [&](const Rect& box) { return distance(text, {std::clamp(text.x, box.x, box.right()), std::clamp(text.y, box.y, box.bottom())}); };
                return std::ranges::none_of(taken, [&](const Placed& other) { return other.kind != Kind::Legend && far(other.box) < far(area); });
            };
            return std::ranges::any_of(aside, [&](double by) { return nearest({spot.x + by, spot.y}) && place(area, {spot.x + by, spot.y}, across, down, legend, font, placed.control, narrowed); });
        };
        const auto higher = [&](double by) { return put({centre.x, area.y - by}, Middle, Before); };
        const auto left = [&] { return put({area.x - 3, centre.y}, Before, Middle); };
        const auto right = [&] { return put({area.right() + 3, centre.y}, After, Middle); };
        const auto below = [&] { return put({centre.x, area.bottom() + 1}, Middle, After); };
        // A line further down, past a neighbour's name.
        const auto lower = [&] { return put({centre.x, area.bottom() + sizeOf(legend, font).h + 4}, Middle, After); };
        const auto above = [&] { return (numbered && !close && (higher(room + 3) || (edged && below()))) || higher(1); };
        if (item.photo && item.photo->name) {
            const auto& [at, side] = *item.photo->name;
            const Point spot = layout.toView.map(at);
            // On a small view the lettering is larger than it was measured: it grows away from its control.
            const double half = sizeOf(legend, font).h / 2;
            switch (side) {
            case Photo::Side::Left: if (put(spot, Before, Middle)) return true; break;
            case Photo::Side::Right: if (put(spot, After, Middle)) return true; break;
            case Photo::Side::Above: if (put({spot.x, std::min(spot.y + half, area.y - 1)}, Middle, Before)) return true; break;
            case Photo::Side::Below: if (put({spot.x, std::max(spot.y - half, area.bottom() + 1)}, Middle, After)) return true; break;
            }
        }
        const auto anywhere = [&] {
            edged = false;
            return (item.horizontal ? left() || above() || below() : above() || left() || right() || below()) || (!overEdge && lower());
        };
        if (anywhere())
            return true;
        overEdge = std::ranges::any_of(plates, [&](const Rect& plate) { return plate.intersects(area) && (area.x < plate.x || area.right() > plate.right()); });
        const bool found = overEdge && anywhere();
        overEdge = false;
        return found;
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
            const double rim = area.w / 2 * (item.ticks ? 1.32 : 1) + 3 + std::abs(std::sin(angle)) * size.w / 2 + std::abs(std::cos(angle)) * (size.h / 2 - 2);
            const double off = item.photo ? std::max(rim, item.photo->numbers / layout.px) : rim;
            const Point spot = item.kind == Kind::Knob ? polar(area.centre(), off, angle)
                               : item.horizontal       ? Point{std::lerp(area.x + cap, area.right() - cap, turn), area.bottom() + size.h / 2}
                                                       : Point{area.x - 1 - size.w / 2, std::lerp(area.bottom() - cap, area.y + cap, turn)};
            const bool put = !lettered(text) && place(area, spot, Middle, Middle, text, font, placed.control);
            // Without its first end, which goes first, the rest of a slider's scale would be stray figures.
            if (!put && item.kind == Kind::Slider && at < 0.01)
                return;
        }
    }

    void print() {
        const std::size_t count = layout.items.size();
        if (look.form == "boss" && !look.photographed)
            plates.push_back(layout.toView.map(Rect{look.topInset, 0, look.size.w - 2 * look.topInset, look.split}));
        for (const Placed& placed : layout.items)
            switch (placed.kind) {
            case Kind::Plate:
                if (look.items[std::size_t(placed.item)].fill)
                    plates.push_back(layout.toView.map(placed.box));
                break;
            default:
                if (!isGround(placed.kind))
                    taken.push_back({.kind = placed.kind, .box = layout.toView.map(placed.box)});
            }
        const auto numbered = [&](const Placed& placed) {
            return placed.control >= 0 && (placed.kind == Kind::Knob || (placed.kind == Kind::Slider && controls[std::size_t(placed.control)].steps.size() != 2));
        };
        constexpr double real = 2.6, share = 1 / 80., largest = 16;  // mm a front's names are high, of a big unit's height, pixels
        double size = std::floor(std::clamp(enlarged * std::max(real, share * layout.extent.h) / layout.px, readable, largest));
        if (std::ranges::none_of(layout.items, [](const Placed& placed) { return placed.kind == Kind::Legend; }))
            size = names(std::vector(layout.items), numbered, size);
        for (std::size_t i = 0; i < count && !look.unnumbered; ++i)
            if (const Placed placed = layout.items[i]; numbered(placed))
                number(placed, look.items[std::size_t(placed.item)], {FontRole::Number, std::max(readableNumber, size - 2)});
    }

    /// Names every control in one size, the largest in which the most of them find room; the rest get what is left. Returns the size.
    double names(const std::vector<Placed>& parts, const auto& numbered, double largest) {
        const std::size_t items = layout.items.size(), free = taken.size();
        std::vector<const Placed*> order;
        for (const Placed& placed : parts)
            if (placed.kind != Kind::Key)
                order.push_back(&placed);
        const auto lay = [&](double size) {
            std::vector<const Placed*> unnamed;
            layout.items.resize(items), taken.resize(free);
            for (const Placed* placed : order) {
                const auto fits = [&](double narrowed) { return name(*placed, look.items[std::size_t(placed->item)], numbered(*placed), {FontRole::Name, size}, narrowed); };
                if (!fits(1) && !(size <= readable && fits(narrowest)))
                    unnamed.push_back(placed);
            }
            return unnamed;
        };
        // Those that find no room choose first the next time.
        const auto attempt = [&](double size) {
            auto unnamed = lay(size);
            auto fewest = std::tuple(unnamed.size(), order, close);
            for (int again = 0; again < 12 && !unnamed.empty(); ++again) {
                close = again % 2 == 0;
                if (again % 4 > 1)
                    std::ranges::reverse(order);
                std::ranges::stable_partition(order, [&](const Placed* placed) { return std::ranges::find(unnamed, placed) != unnamed.end(); });
                unnamed = lay(size);
                if (unnamed.size() < std::get<0>(fewest))
                    fewest = {unnamed.size(), order, close};
            }
            std::tie(std::ignore, order, close) = fewest;
            unnamed = lay(size);
            close = false;
            return unnamed;
        };
        double best = largest;
        for (std::size_t size = std::size_t(largest), fewest = parts.size() + 1; double(size) >= readable && fewest > 0; --size)
            if (const std::size_t missing = attempt(double(size)).size(); missing < fewest)
                fewest = missing, best = double(size);
        for (const Placed* placed : attempt(best)) {
            const Item& item = look.items[std::size_t(placed->item)];
            const auto fits = [&](double size) { return name(*placed, item, numbered(*placed), {FontRole::Name, size}, narrowest); };
            if (fits(best) || fits(readable))
                continue;
            layout.crowded.push_back(!item.label.empty() ? item.label : controls[std::size_t(placed->control)].name);
        }
        return best;
    }
};

/// The look's own lettering grows towards `enlarged` and the readable floor as far as its neighbours leave it room. Where two texts
/// meet, a scale's number gives way first, then a switch's step; a name only shrinks, in the end back to its true size.
void typeset(Layout& layout, const Look& look, std::span<const ControlInfo> controls, const TextMeasure& measure) {
    constexpr double gap = 2;  // pixels
    enum Rank { Number, Step, Name };
    struct Type {
        Placed* placed;
        Rank rank;
        double wide;  // at a height of 1
        double least;
        std::vector<Rect> within{};  // the plates and buttons it is printed on
        bool clash = false;

        Rect box() const { return Rect::around(placed->box.centre(), wide * placed->height * placed->narrowed, capitals * placed->height); }
        bool shrink(bool narrower) {
            if (narrower && placed->narrowed > narrowest)
                placed->narrowed = std::max(narrowest, placed->narrowed - 0.05);
            else if (placed->height > least)
                placed->height = std::max(least, placed->height * 0.95);
            else
                return false;
            return true;
        }
    };
    const auto rankOf = [&](const Placed& placed) {
        if (std::ranges::all_of(placed.text, [](unsigned char c) { return std::isdigit(c) || c == '.' || c == '+' || c == '-'; }))
            return Number;
        const auto step = [&](const ControlInfo& control) { return std::ranges::any_of(control.steps, [&](const std::string& each) { return same(each, placed.text); }); };
        return std::ranges::any_of(controls, step) ? Step : Name;
    };
    std::vector<Type> types;
    std::vector<const Placed*> parts;
    for (Placed& placed : layout.items)
        if (placed.kind == Kind::Legend && !placed.text.empty()) {
            const double drawn = placed.box.h, floor = readable * layout.px, wanted = std::max(drawn * (placed.role == FontRole::Brand ? 1 : enlarged), floor);
            placed.ink = look.items[std::size_t(placed.item)].colour.value_or(white());
            placed.height = wanted;
            const double wide = measure(placed.text, {placed.role, std::max(1., std::round(wanted / layout.px))}).w * layout.px / wanted;
            const Rank rank = rankOf(placed);
            types.push_back({&placed, rank, wide, rank == Name ? std::min(drawn, floor) : readableNumber * layout.px});
            const Rect real = Rect::around(placed.box.centre(), wide * drawn, capitals * drawn);
            for (const Placed& other : layout.items)
                if (const bool button = other.kind == Kind::Button || other.kind == Kind::Rocker || other.kind == Kind::Pad; (button || other.kind == Kind::Plate) && other.box.contains(real)) {
                    types.back().within.push_back(other.box);
                    placed.onPart = placed.onPart || button;
                }
        } else if (placed.item >= 0 && !isGround(placed.kind) && placed.kind != Kind::Plate && placed.kind != Kind::Keyboard && placed.kind != Kind::Key) {
            parts.push_back(&placed);
        }
    const auto drop = [](Type& type) { type.placed->text.clear(); };
    const auto narrower = [](const Rect& a, const Rect& b) {
        return std::min(a.right(), b.right()) - std::max(a.x, b.x) < 2 * (std::min(a.bottom(), b.bottom()) - std::max(a.y, b.y));
    };
    for (bool moved = true; moved;) {
        moved = false;
        for (Type& type : types) {
            type.clash = false;
            if (type.placed->text.empty())
                continue;
            for (const Rect& ground : type.within)
                if (!ground.contains(type.box()))
                    moved |= type.shrink(type.box().w > ground.w);
            for (const Placed* part : parts)
                if (const Rect box = type.box(); !part->box.contains(box.centre()) && meets(box, *part)) {
                    const bool shrunk = type.shrink(narrower(box, part->box));
                    moved |= shrunk;
                    type.clash = type.clash || !shrunk;
                }
            if (type.clash && type.rank != Name)
                drop(type);
        }
        for (std::size_t i = 0; i < types.size(); ++i)
            for (std::size_t j = i + 1; j < types.size(); ++j) {
                Type &a = types[i], &b = types[j];
                const Rect one = a.box(), two = b.box();
                if (a.placed->text.empty() || b.placed->text.empty() || !one.grown(gap * layout.px, 0).intersects(two))
                    continue;
                const bool across = narrower(one, two);
                Type &lesser = a.rank < b.rank ? a : b, &greater = a.rank < b.rank ? b : a;
                bool shrunk = lesser.shrink(across);
                if (!shrunk || lesser.rank == greater.rank)
                    shrunk |= greater.shrink(across);
                moved |= shrunk;
                if (!shrunk && lesser.rank != Name)
                    drop(lesser);
                else if (!shrunk)
                    lesser.clash = greater.clash = true;
            }
    }
    for (const Type& type : types) {
        type.placed->box = type.box();
        if (type.rank == Name && (type.clash || type.placed->height < readable * layout.px * 0.999))
            layout.crowded.push_back(type.placed->text);
    }
    std::erase_if(layout.items, [&](const Placed& placed) { return placed.kind == Kind::Legend && placed.text.empty() && !look.items[std::size_t(placed.item)].preset; });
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

/// The smallest a control is drawn: a share of the unit's height, but not into its neighbours.
double leastSize(const Look& look, const Layout& layout) {
    if (look.form == "synth" || look.photographed)
        return 0;
    double least = (layout.extent.h + 2 * margin * layout.px) * 0.09;
    for (const Item& a : look.items)
        for (const Item& b : look.items)
            if (&a != &b && a.pointed && b.pointed && a.type != "led" && b.type != "led")
                least = std::min(least, 0.9 * distance(a.at, b.at));
    return std::max(least, 18 * layout.px);  // what it is taken by is larger
}

Rect boxOf(const Item& item, double least) {
    if (item.photo && item.kind != Kind::Knob && item.kind != Kind::Slider && item.kind != Kind::Lamp)
        return item.box;
    const double d = std::max(item.d, least);
    switch (item.kind) {
    case Kind::Knob: return Rect::around(item.at, d, d);
    case Kind::Toggle: return Rect::around(item.at, d, 2.2 * d);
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
        if (placed.item < 0 || placed.kind == Kind::Legend || placed.kind == Kind::Lamp || placed.kind == Kind::Meter)
            continue;
        const Item& item = look.items[std::size_t(placed.item)];
        const int note = placed.kind == Kind::Key ? placed.step : item.key;
        if (placed.control < 0 && note < 0 && !item.socket())
            continue;
        const bool turns = placed.kind == Kind::Knob || placed.kind == Kind::Slider || placed.kind == Kind::Wheel;
        const Cursor cursor = !turns ? Cursor::Hand : item.horizontal ? Cursor::Horizontal : Cursor::Vertical;
        const int parts = placed.kind == Kind::Button ? item.count : 1;
        const bool round = placed.kind == Kind::Knob || placed.kind == Kind::Stomp || placed.kind == Kind::Jack;
        // A cable is taken by its middle: its ends are the sockets'.
        const Rect box = placed.kind == Kind::Cable ? Rect::around(cordBetween(item.at, item.end, 1.5 * item.d).middle(), 2 * item.d, 2 * item.d) : placed.box;
        for (int part = 0; part < parts; ++part)
            layout.hits.push_back({int(i), note >= 0 ? note : part, placed.control, round, {box.x + box.w * part / parts, box.y, box.w / parts, box.h}, cursor});
    }
    // A small part is taken from a fingertip's room round it, shared evenly with its neighbours.
    const std::vector<Hit> bare = layout.hits;
    const double least = fingertip * layout.px;
    const auto grown = [&](const Rect& box) { return box.grown(std::max(0., least - box.w) / 2, std::max(0., least - box.h) / 2); };
    for (Hit& hit : layout.hits) {
        const Rect own = hit.box;
        if (layout.items[std::size_t(hit.placed)].kind == Kind::Key || (own.w >= least && own.h >= least))
            continue;
        const Rect wide = grown(own);
        double left = wide.x, right = wide.right(), top = wide.y, bottom = wide.bottom();
        for (const Hit& other : bare) {
            const Rect& box = other.box;
            if (!wide.intersects(grown(box)))
                continue;
            const double across = std::max(box.x - own.right(), own.x - box.right()), down = std::max(box.y - own.bottom(), own.y - box.bottom());
            if (across >= 0 && across >= down)
                (box.x > own.x ? right : left) = box.x > own.x ? std::min(right, own.right() + across / 2) : std::max(left, own.x - across / 2);
            else if (down >= 0)
                (box.y > own.y ? bottom : top) = box.y > own.y ? std::min(bottom, own.bottom() + down / 2) : std::max(top, own.y - down / 2);
        }
        hit.box = {left, top, right - left, bottom - top};
        hit.round = false;
    }
}

}  // namespace

std::string readingOf(const ControlInfo& control, double position) {
    if (const std::size_t steps = control.steps.size())
        return control.steps[std::size_t(std::lround(std::clamp(position, 0., 1.) * double(steps - 1)))];
    const auto& law = lawOf(control);
    const std::string text = printed(across(law, position, &Point::x, &Point::y), control.unit, std::abs(law.back().y - law.front().y));
    return control.unit.empty() ? text : text.ends_with('k') ? text.substr(0, text.size() - 1) + " k" + control.unit : text + ' ' + control.unit;
}

std::optional<double> positionOf(const ControlInfo& control, std::string typed) {
    const auto step = std::ranges::find_if(control.steps, [&](const std::string& each) { return same(each, typed) || same(unitless(each), typed); });
    if (step != control.steps.end())
        return double(step - control.steps.begin()) / double(std::max<std::size_t>(control.steps.size() - 1, 1));
    std::ranges::replace(typed, ',', '.');
    std::istringstream text(typed);
    text.imbue(std::locale::classic());
    std::string figures, unit;
    for (text >> std::ws; std::isdigit(text.peek()) || text.peek() == '.' || text.peek() == '-' || text.peek() == '+';)
        figures += char(text.get());
    std::istringstream number(figures);
    number.imbue(std::locale::classic());
    double value = 0;
    if (!control.steps.empty() || !(number >> value))
        return {};
    text >> unit;
    if ((unit.starts_with('k') || unit.starts_with('K')) && !control.unit.starts_with('k'))
        value *= 1000;
    return std::clamp(across(lawOf(control), value, &Point::y, &Point::x), 0., 1.);
}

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

Rect extentOf(const Look& look, Crop crop) {
    if (look.photographed)
        return {0, 0, look.size.w, look.size.h};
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
        if (look.photographed && (item.kind == Kind::Plate || (isGround(item.kind) && item.kind != Kind::Cable)))
            continue;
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
    typeset(layout, look, controls, measure);
    Printer{look, controls, measure, layout}.print();
    addHits(layout, look);
    return layout;
}

Size readableSize(const Look& look, std::span<const ControlInfo> controls, const TextMeasure& measure, Crop crop, double tightest) {
    constexpr double widestView = 3000;
    const double narrowestView = tightest * std::max(160., look.leastWidth + 2 * margin);
    const Size natural = naturalSize(look, crop);
    const auto shaped = [&](double width) { return Size{std::round(width), std::round(width * natural.h / natural.w)}; };
    const auto crowded = [&](double width) { return place(look, controls, shaped(width), measure, crop).crowded.size(); };
    const std::size_t hopeless = crowded(widestView);
    double width = widestView;
    while (width > narrowestView && crowded(width / 1.04) <= hopeless)
        width /= 1.04;
    return shaped(std::max(width, narrowestView));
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
        if (placed != before && item.photo)
            for (const auto& [name, layer] : item.photo->layers)
                stale.push_back(layout.toView.map(layer.at).grown(2, 2));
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

#include "Draw.h"

#include "Meter.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numbers>

namespace livewdf::view {
namespace {

constexpr double radians(double degrees) { return degrees * std::numbers::pi / 180; }

Paint shaded(Colour c, const Rect& b) { return Paint::linear({b.x, b.y}, {b.x, b.bottom()}, {{0, c.brighter(0.12)}, {1, c.darker(0.12)}}); }

const Colour dark = argb(0xFF202020);

/// `own` where it can be read, else whichever of dark and white can best.
Colour inkOn(Colour ground, Colour own) { return contrast(own, ground) >= 2.5 ? own : contrast(dark, ground) > contrast(white(), ground) ? dark : white(); }

const char* hueOf(Colour c) {
    const auto [least, most] = std::minmax({c.r, c.g, c.b});
    return most - least < 0.25 * most ? "white" : c.b == most ? "blue" : c.g == most ? "green" : c.g > 0.5 * c.r ? "amber" : "red";
}

/// One light from above, one bevel, one shadow and one knob design for every device.
struct Artist {
    Painter& p;
    const Look& look;
    const Layout& layout;
    Layers on;
    const Front& front;
    double px = layout.px;
    double bevel = std::max(px, (layout.extent.h + 16 * px) * 0.012);

    void line(Point from, Point to, double width, Colour c, Cap cap = Cap::Round) const { p.stroke(Path().move(from).line(to), c, std::max(width, 0.9 * px), cap); }
    void disc(Point centre, double r, Colour c) const { p.fill(Path::circle(centre, r), shaded(c, Rect::around(centre, 2 * r, 2 * r))); }
    void block(const Rect& r, double corner, Colour c) const { p.fill(Path::roundedRect(r, corner), shaded(c, r)); }

    void raised(const Path& path, const Rect& bounds, Colour c) const {
        p.fill(path, shaded(c, bounds));
        p.save();
        p.clip(path);
        p.stroke(path, Paint::linear({bounds.x, bounds.y}, {bounds.x, bounds.bottom()}, {{0, white(0.35)}, {0.4, white(0)}, {0.6, black(0)}, {1, black(0.3)}}), bevel * 2);
        p.restore();
        p.stroke(path, c.darker(1.2).alpha(0.6), px);
    }
    void raised(const Rect& r, double corner, Colour c) const { raised(Path::roundedRect(r, corner), r, c); }

    void dropShadow(const Rect& b) const {
        const Point at = b.centre() + Point{0, b.h * 0.12};
        const double r = std::max(b.w, b.h) * 0.62;
        p.fill(Path::circle(at, r), Paint::radial(at, r, {{0, black(0.4)}, {1, black(0)}}));
    }

    ImageId part(const std::string& name, const std::vector<Colour>& colours = {}, const std::string& layer = {}) const { return front.part ? front.part(name, colours, layer) : ImageId(); }

    /// A part on its shadow, which has room around it; whether there is a picture of it.
    bool picture(const std::string& name, const Rect& into, const std::vector<Colour>& colours = {}, Colour tint = white()) const {
        const ImageId image = part(name, colours);
        if (image.empty())
            return false;
        if (const ImageId shadow = part(name, colours, "shadow"); !shadow.empty())
            p.image(shadow, into.grown(0.25 * into.w, 0.25 * into.h));
        p.image(image, into, tint);
        return true;
    }

    void turned(Point about, double degrees, const auto& paint) const {
        const double c = std::cos(radians(degrees)), s = std::sin(radians(degrees));
        p.save();
        p.transform({c, s, -s, c, about.x, about.y});
        paint();
        p.restore();
    }

    Colour inkAt(const Rect& r, Colour own) const {
        const Rect& all = layout.extent;
        return front.ground ? inkOn(front.ground({(r.x - all.x) / all.w, (r.y - all.y) / all.h, r.w / all.w, r.h / all.h}), own) : own;
    }

    Path outline() const { return Path::roundedRect({0, 0, look.size.w, look.size.h}, std::min(look.size.w, look.size.h) * 0.02); }

    void enclosure() const {
        const auto [w, h] = look.size;
        if (look.pedal()) {
            const double corner = std::min(w, h) * (look.form == "round" ? 0.5 : 0.07);
            p.fill(Path::roundedRect({0, look.depth, w, h}, corner), look.body.darker(0.6));
            if (look.form == "boss") {
                raised({look.topInset, 0, w - 2 * look.topInset, look.split + corner}, corner, look.top);
                raised({0, look.split, w, h - look.split}, corner, look.body);
            } else {
                raised({0, 0, w, h}, corner, look.body);
            }
        } else if (look.amp()) {
            if (look.handle > 0)
                raised({w * 0.39, -look.handle, w * 0.22, look.handle + 2}, look.handle * 0.4, argb(0xFF1A1A1A));
            raised({0, 0, w, h}, std::min(w, h) * 0.03, look.tolex);
        } else {
            raised(outline(), {0, 0, w, h}, look.body);
            if (look.form == "rack")
                for (const double x : {19., w - 19})
                    line({x, 0}, {x, h}, px, black(0.2), Cap::Flat);
        }
    }

    void plateFront() const {
        p.save();
        if (look.form == "boss" && !look.photographed) {
            // The picture is one flat face: beside the narrower top half the housing below it shows, in the shade.
            const double corner = look.size.w * 0.07, below = look.size.h + look.depth;
            p.clip(Path::roundedRect({0, look.depth, look.size.w, look.size.h}, corner));
            p.image(front.plate, layout.extent, argb(0xFF8C8C8C));
            p.restore();
            p.save();
            Path face = Path::roundedRect({look.topInset, 0, look.size.w - 2 * look.topInset, look.split + corner}, corner);
            std::ranges::copy(Path::roundedRect({0, look.split, look.size.w, below - look.split}, corner).steps, std::back_inserter(face.steps));
            p.clip(face);
        }
        p.image(front.plate, layout.extent);
        p.restore();
    }

    void knob(const Placed& placed, const Item& item) const {
        const Point centre = placed.box.centre();
        const double r = placed.box.w / 2;
        if (on.print && item.ticks)
            for (int i = 0; i <= 10; ++i)
                line(polar(centre, r * 1.15, radians(27 * i - 135)), polar(centre, r * 1.32, radians(27 * i - 135)), 0.4, inkAt(Rect::around(polar(centre, r * 1.23, radians(27 * i - 135)), 1, 1), *item.ticks));
        if (!on.parts)
            return;
        struct Top {
            const char* style;
            Colour colour;
            double rim;
        };
        static constexpr Top tops[]{{"boss", argb(0xFFC9CDD1), 0.6}, {"fender", argb(0xFFD5D9DC), 0.4}, {"marshall", argb(0xFFD9B65A), 0.7}};
        const auto top = std::ranges::find(tops, item.style, &Top::style);
        const bool capped = top != std::end(tops);
        const Colour standard = item.style == "alu" ? argb(0xFFCDD1D4) : argb(0xFF1C1C1C), skirt = item.colour.value_or(standard), cap = capped ? item.cap.value_or(top->colour) : skirt;
        const double rim = capped ? top->rim : 0.25;
        // On the cap and beyond it the pointer has a colour of its own where the unit's would drown.
        const auto pointer = [&](double from, double to, Colour ground, double width = 0.16) {
            const Colour clear = inkOn(ground, item.pointer.value_or(ground.brightness() > 0.5 ? dark : white()));
            line(polar(centre, r * from, radians(placed.turn)), polar(centre, r * to, radians(placed.turn)), r * width, clear);
        };
        std::vector<Colour> colours;
        if (const bool capColour = capped && gap(cap, top->colour) > alike; capColour || gap(skirt, standard) > alike)
            colours = capColour ? std::vector{skirt, cap} : std::vector{skirt};
        const std::string name = "knob-" + (item.style.empty() ? "black" : item.style);
        if (const ImageId turning = part(name, colours); !turning.empty()) {
            // The cap turns; the light on it and its shadow do not.
            const ImageId light = part(name, colours, "light"), shadow = part(name, colours, "shadow");
            light.empty() ? dropShadow(placed.box) : p.image(shadow, placed.box.grown(r / 2, r / 2));
            turned(centre, placed.turn, [&] { p.image(turning, Rect::around({}, 2 * r, 2 * r)); });
            if (!light.empty())
                p.image(light, placed.box);
            // The photographed pointer is a hairline.
            return capped ? pointer(0.2, rim * 0.95, cap, 0.09) : pointer(0.45, 0.9, skirt, 0.09);
        }
        dropShadow(placed.box);
        disc(centre, r, skirt);
        if (capped)
            disc(centre, r * rim, cap);
        pointer(rim, 0.85, skirt);
        if (capped)
            pointer(0.25, rim, cap);
    }

    void slider(const Placed& placed, const Item& item) const {
        if (on.unit)
            p.fill(Path::roundedRect(Rect::around(item.at, item.horizontal ? item.length : 1.5, item.horizontal ? 1.5 : item.length), 0.75), argb(0xFF050505));
        if (!on.parts)
            return;
        const Rect cap = sliderCap(item, placed.turn);
        // The cap's picture is a middle grey.
        const Colour c = item.colour.value_or(white()), tint{std::min(1., 2 * c.r), std::min(1., 2 * c.g), std::min(1., 2 * c.b)};
        p.save();
        // Lying down it is mirrored about the diagonal, so that the light stays at the upper left.
        if (item.horizontal)
            p.transform({0, 1, 1, 0, 0, 0});
        const bool pictured = picture("slider-cap", item.horizontal ? Rect{cap.y, cap.x, cap.h, cap.w} : cap, {}, tint);
        p.restore();
        if (pictured)
            return;
        dropShadow(cap);
        block(cap, item.width * 0.3, item.colour.value_or(argb(0xFFE6E0CB)));
    }

    void toggle(const Placed& placed) const {
        const Point at = placed.box.centre();
        const double d = placed.box.w;
        if (picture(placed.turn > 0.5 ? "toggle-up" : "toggle-down", Rect::around(at, d, d * 512 / 223)))
            return;
        disc(at, d * 0.4, argb(0xFF9A9EA2));
        line(at, at + Point{0, (1 - 2 * placed.turn) * d * 0.6}, d * 0.24, argb(0xFFDDE0E3));
    }

    void buttons(const Placed& placed, const Item& item) const {
        const int n = item.count;
        const double pitch = placed.box.w / n;
        for (int i = 0; i < n; ++i) {
            const Rect b{placed.box.x + pitch * i, placed.box.y, n > 1 ? pitch * 0.94 : pitch, placed.box.h};
            const bool in = placed.lit && i == placed.step;
            if (!front.plate.empty()) {
                if (in || (placed.pressed && n == 1))
                    pushed(b);
                continue;
            }
            // `colours` splits the row into equal groups.
            const Colour fill = item.colours.empty() ? item.colour.value_or(argb(0xFF151515)) : item.colours[std::size_t(i) * item.colours.size() / std::size_t(n)];
            block(b, std::min(b.w, b.h) * 0.2, in ? fill.brighter(0.8) : fill);
        }
    }

    void pushed(const Rect& button) const {
        if (front.pushed.empty())
            return p.fill(Path::rect(button), black(0.35));
        p.save();
        p.clip(Path::rect(button));
        p.image(front.pushed, layout.extent);
        p.restore();
    }

    void rocker(const Placed& placed, const Item& item) const {
        buttons(placed, item);
        if (placed.control < 0 && !item.on)
            return;
        // The half pressed in lies in the shade: the right or upper one when on.
        const Rect& r = placed.box;
        const bool on = placed.control < 0 ? *item.on : placed.turn > 0.5;
        p.fill(Path::rect(r.w > r.h ? Rect{on ? r.centre().x : r.x, r.y, r.w / 2, r.h} : Rect{r.x, on ? r.y : r.centre().y, r.w, r.h / 2}), black(0.35));
    }

    void lamp(Point at, double r, Colour c, bool lit) const {
        if (!lit)
            return front.plate.empty() ? disc(at, r, c.darker(1)) : void();
        p.fill(Path::circle(at, r * 2.4), Paint::radial(at, r * 2.4, {{0, c.alpha(0.5)}, {1, c.alpha(0)}}));
        if (!picture(std::string("lamp-") + hueOf(c) + "-on", Rect::around(at, 3 * r, 3 * r)))
            disc(at, r, c.brighter(0.3));
    }

    void pad(const Placed& placed, const Item& item) const {
        const Rect b = placed.box.grown(-0.1 * placed.box.w, 0);
        block(b, placed.box.w * 0.08, item.colour.value_or(argb(0xFF151515)));
        lamp({b.centre().x, b.y + placed.box.w * 0.25}, placed.box.w * 0.08, argb(0xFFFF2A1C), placed.lit);
    }

    void stomp(const Placed& placed) const {
        const Point at = placed.box.centre();
        const double d = placed.box.w / 1.24;
        dropShadow(Rect::around(at, d, d));
        disc(at, d * 0.62, argb(0xFF9A9EA2));
        disc(at, d * 0.5, argb(0xFFDDE0E3));
    }

    void jack(const Placed& placed) const {
        const Point at = placed.box.centre();
        const double d = placed.box.w;
        if (on.unit) {
            disc(at, d * 0.5, argb(0xFFB4B8BB));
            disc(at, d * 0.3, argb(0xFF0A0A0A));
        }
        if (!on.parts || !placed.lit)
            return;
        if (picture("cable-plug", Rect::around(at, 1.2 * d, 1.2 * d * 256 / 186)))
            return;
        dropShadow(placed.box);
        disc(at, d * 0.42, argb(0xFF2A2B2D));
        disc(at, d * 0.2, argb(0xFFD4D8DB));
    }

    /// One that is not plugged in is only hinted at.
    void cable(const Placed& placed, const Item& item) const {
        const double socket = 1.5 * item.d;
        const Cord cord = cordBetween(item.at, item.end, socket);
        const Colour c = item.colour.value_or(argb(0xFFC8322B));
        const auto run = [&](Point by, double width, const Paint& paint) {
            p.stroke(Path().move(cord.out + by).line(cord.from + by).cubic(cord.c1 + by, cord.c2 + by, cord.to + by).line(cord.in + by), paint, socket * width, Cap::Round);
        };
        p.opacity(placed.lit ? 1 : 0.25);
        run(Point{0.1, 0.3} * socket, 0.45, black(0.35));
        run({}, 0.3, c.darker(1));
        run(Point{-0.03, -0.05} * socket, 0.17, c);
        for (const auto& [end, leaves] : {std::pair(cord.out, cord.from), std::pair(cord.in, cord.to)}) {
            line(end, end + (leaves - end) * 0.7, socket * 0.55, c.darker(1));
            line(end, end + (leaves - end) * 0.7, socket * 0.35, c);
        }
    }

    void grille(const Item& item) const {
        struct Cloth {
            const char* pattern;
            Colour colour;
        };
        static constexpr Cloth cloths[]{{"silver", argb(0xFFA4AAAD)}, {"basket", argb(0xFF262626)}, {"oxblood", argb(0xFF5A2622)}, {"wheat", argb(0xFFB9A574)},
                                        {"diamond", argb(0xFF4A3528)}, {"salt", argb(0xFF6A6A66)}, {"mesh", argb(0xFF1A1A1A)}};
        const Rect& r = item.box;
        const auto cloth = std::ranges::find(cloths, item.pattern, &Cloth::pattern);
        const Colour base = item.colour.value_or(cloth == std::end(cloths) ? argb(0xFF1E1E1E) : cloth->colour);
        if (const double w = item.pipingWidth; item.piping)
            p.stroke(Path::roundedRect(r.grown(w / 2, w / 2), item.corner + w / 2), *item.piping, std::max(w, 0.9 * px));
        block(r, item.corner, base);
        if (item.pattern == "plain")
            return;
        p.save();
        p.clip(Path::roundedRect(r, item.corner));
        Path weave;
        for (double y = r.y + 1.5 * px; y < r.bottom(); y += 2 * px)
            weave.move({r.x, y}).line({r.right(), y});
        p.stroke(weave, base.brightness() > 0.4 ? black(0.06) : white(0.06), px);
        p.restore();
    }

    /// A speaker seen through the cloth: just a shade darker.
    void cone(const Item& item) const {
        Path cloths;
        for (const Item& other : look.items)
            if (other.kind == Kind::Grille)
                std::ranges::copy(Path::rect(other.box).steps, std::back_inserter(cloths.steps));
        p.save();
        p.clip(cloths);
        for (const double share : {0.5, 0.15})
            p.fill(Path::circle(item.at, item.d * share), black(0.18));
        p.restore();
    }

    /// Opaque lines are printed; translucent ones are the grain of a wood.
    void lines(const Item& item) const {
        const Colour c = item.colour.value_or(argb(0xFFD3D3D3));
        const Rect& r = item.box;
        for (int i = 0; i < item.count && (c.a == 1 ? on.print && front.plate.empty() : on.unit); ++i) {
            const double y = r.y + r.h * i / std::max(1, item.count - 1);
            line({r.x, y}, {r.right(), y}, item.lineWidth, c);
        }
    }

    /// The Fuzz Face's rubber wedge, from its apex out to the rim.
    void wedge(const Item& item) const {
        const Point centre{look.size.w / 2, look.size.h / 2};
        p.fill(Path().move(item.at).arc(centre, item.radius, radians(item.from + 90), radians(item.to + 90)).close(), item.fill.value_or(argb(0xFF1A1A1A)));
    }

    /// A jack plug built on to the unit: its sleeve, shaft, ring and tip.
    void plug(const Item& item) const {
        const Point side = Point{-item.end.y, item.end.x} * (1 / distance(item.end, {}));
        const auto bar = [&](double from, double to, double width, Colour c) {
            const Point a = item.at + item.end * from, b = item.at + item.end * to, half = side * (width / 2);
            p.fill(Path::polygon({a + half, b + half, b - half, a - half}), Paint::linear(a - half, a + half, {{0, c.brighter(0.12)}, {1, c.darker(0.12)}}));
        };
        bar(0, 0.3, 11, argb(0xFFA9ADB1));
        bar(0.3, 0.82, 6.5, argb(0xFFD4D8DB));
        bar(0.82, 0.88, 5, argb(0xFF1A1A1A));
        disc(item.at + item.end * 0.93, 3.2, argb(0xFFD4D8DB));
    }

    void plate(const Item& item) const {
        const Rect& r = item.box;
        Path path = Path::roundedRect(r, item.corner);
        if (const auto [x, bite] = item.notch; bite > 0) {
            path = Path().move({r.x, r.y}).arc({x, r.y}, bite, 1.5 * std::numbers::pi, 0.5 * std::numbers::pi);
            path.line({r.right(), r.y}).line({r.right(), r.bottom()}).line({r.x, r.bottom()}).close();
        }
        // Too thin for anything but a tick or a divider: printed on the unit, not part of it. So is an outline as thin.
        const bool mark = !item.raised && std::min(r.w, r.h) < 1.2;
        const Colour fill = item.fill.value_or(look.body);
        if (mark ? on.print && front.plate.empty() : on.unit) {
            if (item.raised) {
                dropShadow(r.grown(-0.1 * r.w, -0.1 * r.h));
                raised(path, r, fill);
            } else {
                p.fill(path, shaded(fill, r));
            }
        }
        if (item.line && (item.lineWidth <= 0.6 ? on.print && front.plate.empty() : on.unit))
            p.stroke(path, *item.line, std::max(item.lineWidth, 0.9 * px));
    }

    void legend(const Placed& placed) const {
        // A fill breaks the frame the lettering sits on.
        if (on.unit && placed.item >= 0 && look.items[std::size_t(placed.item)].fill)
            p.fill(Path::rect(look.items[std::size_t(placed.item)].box), *look.items[std::size_t(placed.item)].fill);
        p.text(placed.text, {placed.role, placed.height}, placed.box.centre(), placed.narrowed, inkAt(placed.box, placed.ink));
    }

    void wave(const Placed& placed) const {
        Path path;
        for (const Point at : *waveform(placed.text)) {
            const Point to{placed.box.x + px + at.x * (placed.box.w - 2 * px), placed.box.y + at.y * placed.box.h};
            path.steps.empty() ? path.move(to) : path.line(to);
        }
        p.stroke(path, inkAt(placed.box, placed.ink), px);
    }

    void key(const Placed& placed) const {
        const Rect b = placed.ink.brightness() > 0.5 ? placed.box.grown(-0.02 * placed.box.w, 0) : placed.box;
        if (front.plate.empty())
            p.fill(Path::rect(b), shaded(placed.ink, b));
        if (placed.lit)
            p.fill(Path::rect(b), argb(0x99FFB800));
    }

    void wheel(const Placed& placed) const {
        const Rect r = placed.box.grown(-px, -px), body = r.grown(-0.15 * r.w, -2 * px);
        p.fill(Path::roundedRect(r, 3 * px), argb(0xFF0E0E0E));
        p.fill(Path::roundedRect(body, 2 * px), Paint::linear({body.x, body.y}, {body.x, body.bottom()}, {{0, argb(0xFF1A1A1A)}, {0.5, argb(0xFF77746C)}, {1, argb(0xFF1A1A1A)}}));
        // The ridges turn with the wheel, seen on the half of the cylinder that faces out.
        for (int i = 0; i < 16; ++i) {
            const double phase = std::fmod(i / 16. + placed.turn * 0.75, 1), y = body.y + body.h * (1 - std::cos(phase * std::numbers::pi)) / 2;
            line({body.x, y}, {body.right(), y}, px, black(0.43));
        }
        const double y = body.bottom() - body.h * placed.turn;
        line({body.x, y}, {body.right(), y}, 2 * px, argb(0xFFDCD8CC));
    }

    void meterFace(const Placed& placed, const Item& item) const {
        using namespace meter;
        constexpr Colour ink = argb(0xFF26231E), red = argb(0xFFC8281E), lamp = argb(0xFFFFD27A);
        const Rect& box = placed.box;
        const auto seen = item.photo ? item.photo->window : std::nullopt;
        const Rect glass = seen.value_or(window(box));
        const Point centre = seen ? item.photo->pivot : Point{glass.centre().x, glass.y + pivot * glass.h};
        const double h = (centre.y - glass.y) / pivot;
        const auto angle = [](double at) { return radians(sweep * (2 * at - 1)); };
        const auto foot = [&](double at, double out) { return polar(centre, (toArc(angle(at)) + out) * h, angle(at)); };
        const auto arc = [&](double from, double to) {
            Path path;
            for (int i = 0; i <= 48; ++i) {
                const Point at = foot(std::lerp(from, to, i / 48.), 0);
                path.steps.empty() ? path.move(at) : path.line(at);
            }
            return path;
        };
        const Path pane = Path::rect(glass);
        p.save();
        if (on.unit) {
            p.fill(Path::roundedRect(box, box.h * 0.04), Paint::linear({box.x, box.y}, {box.x, box.bottom()}, {{0, argb(0xFF2C2C2E)}, {0.12, argb(0xFF1A1A1C)}, {1, argb(0xFF111113)}}));
            p.fill(pane, item.colour.value_or(argb(0xFFE9DFB8)));
            p.fill(pane, Paint::radial({glass.centre().x, glass.y + 0.35 * h}, glass.w * 0.62, {{0, lamp.alpha(0.85)}, {1, lamp.alpha(0)}}));
        }
        p.clip(pane);
        if (on.print) {
            const double zero = across(marks, 0., &Mark::value, &Mark::at);
            p.stroke(arc(0, zero), ink, 0.7 * meter::line * h);
            p.stroke(arc(zero, 1), red, band * h);
            for (const Mark& mark : marks) {
                const Colour c = mark.value > 0 ? red : ink;
                line(foot(mark.at, 0), foot(mark.at, meter::tick * mark.length), meter::line * h, c, Cap::Flat);
                const std::string text = mark.text;
                p.text(text, {FontRole::Value, numbers * h * 1.35}, foot(mark.at, meter::tick + numbers * (text.size() > 1 ? 1.05 : 0.85)), 1, c);
            }
            p.text("VU", {FontRole::Value, 0.12 * h * 1.35}, {glass.centre().x, glass.y + 0.78 * h}, 1, ink);
        }
        if (on.unit) {
            // The paper darkens to its corners, the rim shades its top, and the room shines on the glass.
            p.fill(pane, Paint::radial(glass.centre(), glass.w * 0.62, {{0.55, black(0)}, {1, black(0.35)}}));
            p.fill(pane, Paint::linear({glass.x, glass.y}, {glass.x, glass.y + 0.12 * h}, {{0, black(0.43)}, {1, black(0)}}));
            const auto shine = [&](double across, double y) { return Point{glass.x + glass.w * across, y}; };
            p.fill(Path::polygon({shine(0.62, glass.y), shine(0.86, glass.y), shine(0.66, glass.bottom()), shine(0.42, glass.bottom())}),
                   Paint::linear({glass.x, glass.y}, {glass.x, glass.bottom()}, {{0, white(0.18)}, {1, white(0.02)}}));
        }
        if (on.parts) {
            if (!placed.lit)
                p.fill(pane, black(0.47));
            const double way = radians(placed.turn), width = std::max(1.2 * px, 0.014 * h), reach = (toArc(0) + meter::tick * 0.9) * h;
            const Point far = polar(centre, reach, way), aside = Point{std::cos(way), std::sin(way)} * width;
            if (const ImageId needle = part("needle"); !needle.empty()) {
                const auto at = [&](const ImageId& image, Point by, double wide) {
                    turned(centre + by, placed.turn, [&] { p.image(image, {-wide * reach / 2, -reach, wide * reach, reach}); });
                };
                at(part("needle", {}, "shadow"), Point{2, 3} * px, 60. / 1024);
                at(needle, {}, 20. / 1024);
                p.image(part("vu-glass"), glass);
                return p.restore();
            }
            const auto needle = [&](Point by) { return Path::polygon({centre - aside * 0.5 + by, centre + aside * 0.5 + by, far + aside * 0.3 + by, far - aside * 0.3 + by}); };
            p.fill(needle({width * 0.9, width * 0.7}), black(0.31));
            p.fill(needle({}), argb(0xFF15130F));
        }
        p.restore();
    }

    /// The control cut from the photograph; whether there are pictures of it.
    bool photographed(const Placed& placed, const Item& item) const {
        const Photo& photo = *item.photo;
        const auto has = [&](const char* name) { return photo.layers.contains(name); };
        const auto lay = [&](const char* name, Point by = {}) {
            if (const auto layer = photo.layers.find(name); layer != photo.layers.end())
                p.image(layer->second.picture, {layer->second.at.x + by.x, layer->second.at.y + by.y, layer->second.at.w, layer->second.at.h});
        };
        switch (placed.kind) {
        case Kind::Knob:
            if (!has("cap"))
                return false;
            if (on.parts)
                lay("still"), lay("shadow");
            if (!on.caps)
                return true;
            turned(photo.turns, placed.turn - photo.pointer, [&] { lay("cap", photo.turns * -1); });
            lay("light");
            return true;
        case Kind::Slider: {
            if (!has("cap"))
                return false;
            const Point by = sliderCap(item, placed.turn).centre() - photo.cap.centre();
            if (on.caps)
                lay("shadow", by), lay("cap", by), lay("light", by);
            return true;
        }
        case Kind::Toggle: case Kind::Rocker: case Kind::Button: case Kind::Pad: {
            if (!has("up"))
                return false;
            lay("shadow");
            if (placed.kind == Kind::Toggle)
                return lay(placed.turn > 0.5 ? "up" : "down"), lay("light"), true;
            const bool rocker = placed.kind == Kind::Rocker, set = rocker ? (placed.control < 0 ? item.on.value_or(false) : placed.turn > 0.5) : placed.lit;
            const bool cut = photo.faces.size() == std::size_t(item.count);
            if (cut)
                lay("up");  // with what is between them
            for (int i = 0; i < item.count; ++i) {
                const bool lit = set && (item.count == 1 || i == placed.step), in = (lit && !has("on")) || (placed.pressed && item.count == 1);
                p.save();
                if (cut)
                    p.clip(Path::rect(photo.faces[std::size_t(i)]));
                !in ? lay("up") : has("down") ? lay("down") : lay("up", photo.pushed);
                lay(lit ? "on" : "off", in ? photo.pushed : Point{});
                p.restore();
            }
            return lay("light"), true;
        }
        case Kind::Lamp: return lay(placed.lit ? "on" : "off"), has("on");
        default: return false;
        }
    }

    void placeholder(const Placed& placed) const {
        const Rect& b = placed.box;
        p.fill(Path::rect(b), argb(0x60FF00FF));
        p.stroke(Path::rect(b).move({b.x, b.y}).line({b.right(), b.bottom()}).move({b.right(), b.y}).line({b.x, b.bottom()}), argb(0xFFFF00FF), 1.5 * px);
    }

    void item(const Placed& placed) const {
        static const Item none;
        const Item& it = placed.item < 0 ? none : look.items[std::size_t(placed.item)];
        // A knob is several discs over each other, so it needs less to look as faint. On a picture only the lettering fades: through a part
        // the hole it sits on would show.
        const bool solid = !front.plate.empty() && placed.kind != Kind::Legend;
        p.opacity(!placed.dim || solid ? 1 : placed.kind == Kind::Knob ? 0.2 : 0.35);
        if (const bool turns = placed.kind == Kind::Knob || placed.kind == Kind::Slider; (on.parts || (on.caps && turns)) && it.photo && photographed(placed, it))
            return;
        switch (placed.kind) {
        case Kind::Knob: return knob(placed, it);
        case Kind::Slider: return slider(placed, it);
        case Kind::Toggle: return on.parts ? toggle(placed) : void();
        case Kind::Button: return on.parts ? buttons(placed, it) : void();
        case Kind::Lamp: return on.parts ? lamp(it.at, it.d / 2, it.colour.value_or(argb(0xFFFF2A1C)), placed.lit) : void();
        case Kind::Rocker: return on.parts ? rocker(placed, it) : void();
        case Kind::Pad: return on.parts ? pad(placed, it) : void();
        case Kind::Stomp: return on.parts ? stomp(placed) : void();
        case Kind::Jack: return jack(placed);
        case Kind::Cable: return on.parts ? cable(placed, it) : void();
        case Kind::Grille: return on.unit ? grille(it) : void();
        case Kind::Cone: return on.unit ? cone(it) : void();
        case Kind::Lines: return lines(it);
        case Kind::Wedge: return on.unit ? wedge(it) : void();
        case Kind::Plug: return on.unit ? plug(it) : void();
        case Kind::Meter: return meterFace(placed, it);
        case Kind::Wheel: return on.parts ? wheel(placed) : void();
        case Kind::Keyboard: return on.unit ? p.fill(Path::rect(it.box), argb(0xFF1A1A1A)) : void();
        case Kind::Legend: return (placed.onPart ? on.parts : on.print) ? legend(placed) : void();
        case Kind::Plate: return plate(it);
        case Kind::Wave: return on.print ? wave(placed) : void();
        case Kind::Key: return on.parts ? key(placed) : void();
        case Kind::Unsupported: return on.parts ? placeholder(placed) : void();
        }
    }

    void paint() {
        p.save();
        p.transform(layout.toView);
        // Nothing of the cabinet above an amplifier's panel shows.
        const Rect& shown = layout.extent;
        const double above = shown.y > 0 ? 0 : 8 * px;
        p.clip(Path::rect({shown.x - 8 * px, shown.y - above, shown.w + 16 * px, shown.h + above + 8 * px}));
        if (!front.plate.empty()) {
            if (on.unit)
                plateFront();
            on.unit = false;
        }
        if (on.unit)
            enclosure();
        if (!look.pedal() && !look.amp() && !look.photographed)
            p.clip(outline());
        // The glow of a lamp is in a picture with the panel round it, which the knobs cover.
        const auto knob = [&](const Placed& placed) { return look.photographed && placed.kind == Kind::Knob; };
        for (const bool knobs : {false, true})
            for (const Placed& placed : layout.items)
                if (knob(placed) == knobs)
                    item(placed);
        p.restore();
    }
};

}  // namespace

const std::vector<Point>* waveform(const std::string& name) {
    static const std::map<std::string, std::vector<Point>> waves{
        {"Triangle", {{0, 1}, {0.5, 0}, {1, 1}}},
        {"Sawtooth", {{0, 1}, {1, 0}, {1, 1}}},
        {"Saw", {{0, 1}, {1, 0}, {1, 1}}},
        {"Saw-tri", {{0, 1}, {0.7, 0}, {1, 1}}},
        {"Square", {{0, 1}, {0, 0}, {0.5, 0}, {0.5, 1}, {1, 1}}},
        {"Wide", {{0, 1}, {0, 0}, {0.3, 0}, {0.3, 1}, {1, 1}}},
        {"Pulse", {{0, 1}, {0, 0}, {0.3, 0}, {0.3, 1}, {1, 1}}},
        {"Narrow", {{0, 1}, {0, 0}, {0.15, 0}, {0.15, 1}, {1, 1}}},
    };
    const auto found = waves.find(name);
    return found == waves.end() ? nullptr : &found->second;
}

void draw(Painter& painter, const Look& look, const Layout& layout, Layers layers, const Front& front) {
    if (look.photographed && layers.unit && layers.print && layers.parts) {
        // Pictures cut from a photograph have some of the panel round them, and would cover the lettering.
        const Rect all = layout.toView.map(layout.extent).grown(8, 8);
        painter.cached(layout.key + front.plate, all, [&](Painter& into) { Artist{into, look, layout, {true, false, false, false}, front}.paint(); });
        Artist{painter, look, layout, {false, false, true, false}, front}.paint();
        painter.cached(layout.key + front.plate + "lettering", all, [&](Painter& into) { Artist{into, look, layout, {false, true, false, false}, front}.paint(); });
        Artist{painter, look, layout, {false, false, false, true}, front}.paint();
        return;
    }
    if (layers.unit && layers.print) {
        painter.cached(layout.key + front.plate, layout.toView.map(layout.extent).grown(8, 8), [&](Painter& into) { Artist{into, look, layout, {true, true, false, false}, front}.paint(); });
        layers = {false, false, layers.parts};
    }
    if (layers.unit || layers.print || layers.parts)
        Artist{painter, look, layout, layers, front}.paint();
}

}  // namespace livewdf::view

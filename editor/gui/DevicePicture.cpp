#include "DevicePicture.h"
#include "FactorySchematics.h"
#include "Fonts.h"

#include <BinaryData.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <tuple>
#include <vector>

// Devices are drawn from schematics/device-looks.json: a form factor (the enclosure, in real millimetres) plus
// items placed in fractions of the face. Everything is drawn in millimetres under one transform, lit from the
// top left, into an image cached per device and pixel size.
namespace livewdf::editor::DevicePicture {
namespace {

using juce::AffineTransform;
using juce::Colour;
using juce::ColourGradient;
namespace Colours = juce::Colours;
using juce::Graphics;
using juce::Path;
using juce::PathStrokeType;
using juce::var;
using Pt = juce::Point<float>;
using Rect = juce::Rectangle<float>;
constexpr float pi = juce::MathConstants<float>::pi;

const var& looks() {
    static const var all = [] {
        for (int i = 0; i < ArtworkData::namedResourceListSize; ++i) {
            const auto* resource = ArtworkData::namedResourceList[i];
            int size = 0;
            if (juce::String(ArtworkData::getNamedResourceOriginalFilename(resource)) == "device-looks.json")
                if (const auto* data = ArtworkData::getNamedResource(resource, size))
                    return juce::JSON::parse(juce::String::fromUTF8(data, size));
        }
        return var();
    }();
    return all;
}

float num(const var& object, const char* key, float fallback) {
    const auto& value = object[key];
    return value.isVoid() ? fallback : static_cast<float>(value);
}

Colour colour(const var& value, Colour fallback) {
    const auto hex = value.toString().trimCharactersAtStart("#");
    return hex.isEmpty() ? fallback : Colour::fromString(hex.length() == 6 ? "ff" + hex : hex);
}

/** The point at clock angle `radians` (0 at twelve, clockwise) and distance `r` from `centre`. */
Pt polar(Pt centre, float r, float radians) {
    return centre + Pt(std::sin(radians), -std::cos(radians)) * r;
}

struct Ctx {
    Graphics& g;
    const var& look;
    Rect face;
    float px;  // millimetres per output pixel
    Colour body, print;

    Pt at(const var& a) const {
        return {face.getX() + face.getWidth() * static_cast<float>(a[0]), face.getY() + face.getHeight() * static_cast<float>(a[1])};
    }
    Rect box(const var& a) const {
        return {face.getX() + face.getWidth() * static_cast<float>(a[0]), face.getY() + face.getHeight() * static_cast<float>(a[1]),
                face.getWidth() * static_cast<float>(a[2]), face.getHeight() * static_cast<float>(a[3])};
    }
    float line(float mm) const { return std::max(mm, 0.9f * px); }
};

// --- shading ------------------------------------------------------------------------------------------------

/** Lit from above-left: lighter at the top edge, darker at the bottom. */
ColourGradient lit(Colour c, Rect b, float amount = 0.22f) {
    const float lean = b.getHeight() * 0.18f;
    return {c.brighter(amount), b.getCentreX() - lean, b.getY(), c.darker(amount * 1.2f), b.getCentreX() + lean, b.getBottom(), false};
}

/** A raised part: lit body, a bevel that catches the light on top and falls off at the bottom, a crisp edge. */
void raised(Ctx& c, const Path& path, Colour col, float bevel, float amount = 0.22f) {
    const auto b = path.getBounds();
    c.g.setGradientFill(lit(col, b, amount));
    c.g.fillPath(path);
    {
        Graphics::ScopedSaveState state(c.g);
        c.g.reduceClipRegion(path);
        ColourGradient edge(Colours::white.withAlpha(0.42f), b.getCentreX(), b.getY(), Colours::black.withAlpha(0.38f), b.getCentreX(),
                            b.getBottom(), false);
        edge.addColour(0.45, Colours::transparentWhite);
        c.g.setGradientFill(edge);
        c.g.strokePath(path, PathStrokeType(c.line(bevel) * 2.0f));
    }
    c.g.setColour(col.darker(0.9f).withAlpha(0.7f));
    c.g.strokePath(path, PathStrokeType(c.px * 0.9f));
}

void disc(Ctx& c, Pt centre, float r, Colour col, float amount = 0.3f) {
    const Rect b(centre.x - r, centre.y - r, 2 * r, 2 * r);
    c.g.setGradientFill(lit(col, b, amount));
    c.g.fillEllipse(b);
}

void softShadow(Ctx& c, Pt centre, float r, float strength = 0.45f) {
    const auto at = centre + Pt(r * 0.12f, r * 0.22f);
    c.g.setGradientFill(ColourGradient(Colours::black.withAlpha(strength), at, Colours::transparentBlack, at + Pt(r * 1.3f, 0), true));
    c.g.fillEllipse(Rect(r * 2.6f, r * 2.6f).withCentre(at));
}

void stroke(Ctx& c, Pt from, Pt to, float width, Colour col) {
    Path p;
    p.startNewSubPath(from);
    p.lineTo(to);
    c.g.setColour(col);
    c.g.strokePath(p, PathStrokeType(c.line(width), PathStrokeType::curved, PathStrokeType::rounded));
}

/** Specks or streaks over a finish, seeded by the device so a picture is the same on every redraw. */
void finish(Ctx& c, const Path& clip, const juce::String& kind, int seed) {
    if (kind.isEmpty() || kind == "gloss" || kind == "matte")
        return;
    Graphics::ScopedSaveState state(c.g);
    c.g.reduceClipRegion(clip);
    const auto b = clip.getBounds();
    juce::Random random(seed);
    if (kind == "brushed") {
        for (float y = b.getY(); y < b.getBottom(); y += std::max(0.5f, 1.4f * c.px)) {
            c.g.setColour((random.nextBool() ? Colours::white : Colours::black).withAlpha(0.03f + 0.06f * random.nextFloat()));
            c.g.fillRect(Rect(b.getX(), y, b.getWidth(), std::max(0.25f, 0.7f * c.px)));
        }
        return;
    }
    const bool sparkle = kind == "sparkle";
    const float spacing = std::max(sparkle ? 1.6f : 2.4f, 3.5f * c.px);
    const int count = static_cast<int>(b.getWidth() * b.getHeight() / (spacing * spacing));
    for (int i = 0; i < count; ++i) {
        const Pt at(b.getX() + random.nextFloat() * b.getWidth(), b.getY() + random.nextFloat() * b.getHeight());
        const float r = (sparkle ? 0.25f : 0.5f) * spacing * (0.5f + random.nextFloat());
        c.g.setColour(sparkle ? Colours::white.withAlpha(0.15f + 0.35f * random.nextFloat())
                              : (random.nextBool() ? Colours::white : Colours::black).withAlpha(0.04f + 0.05f * random.nextFloat()));
        c.g.fillEllipse(Rect(2 * r, 2 * r).withCentre(at));
    }
}

// --- text ---------------------------------------------------------------------------------------------------

/** Text as a path so it stays crisp at any size; `capHeight` in millimetres. The styles stand in for printed type. */
Path textPath(const juce::String& string, const juce::String& style, float capHeight) {
    using Fonts::Weight;
    const auto weight = style == "light"                      ? Weight::Regular
                        : style == "sans" || style == "round" ? Weight::Medium
                        : style == "script"                   ? Weight::SemiBold
                                                              : Weight::Bold;
    const auto font = Fonts::font(style == "mono" ? Fonts::Family::Mono : Fonts::Family::UI, 100.0f, weight);
    juce::GlyphArrangement glyphs, capital;
    glyphs.addLineOfText(font, string, 0.0f, 0.0f);
    capital.addLineOfText(font, "H", 0.0f, 0.0f);
    Path path, h;
    glyphs.createPath(path);
    capital.createPath(h);
    const float stretch = style == "cond" ? 0.7f : style == "wide" || style == "block" ? 1.2f : style == "round" ? 1.08f : 1.0f;
    const float s = capHeight / std::max(1.0f, h.getBounds().getHeight());
    path.applyTransform(AffineTransform::scale(s * stretch, s).followedBy(AffineTransform::shear(style == "script" ? -0.24f : 0.0f, 0.0f)));
    return path;
}

/** `t` may carry font, colour, align (l/r), rot, w (max width), knock (clear the body behind), outline (block). */
void text(Ctx& c, const juce::String& string, Pt at, float h, const var& t) {
    if (h < 2.2f * c.px || string.isEmpty())
        return;
    const auto style = t.getProperty("font", c.look.getProperty("labelFont", "bold")).toString();
    auto path = textPath(string, style, h);
    auto b = path.getBounds();
    if (const float w = num(t, "w", 0.0f); w > 0.0f && b.getWidth() > w) {
        path.applyTransform(AffineTransform::scale(w / b.getWidth(), 1.0f, b.getX(), 0.0f));
        b = path.getBounds();
    }
    const auto align = t["align"].toString();
    const float x = align == "l" ? b.getX() : align == "r" ? b.getRight() : b.getCentreX();
    path.applyTransform(AffineTransform::translation(at.x - x, at.y - b.getCentreY())
                            .rotated(juce::degreesToRadians(num(t, "rot", 0.0f)), at.x, at.y));
    if (t["knock"]) {
        c.g.setColour(c.body);
        c.g.fillRect(path.getBounds().expanded(h * 0.3f));
    }
    if (style == "block") {
        c.g.setColour(colour(t["outline"], c.print));
        c.g.fillPath(path, AffineTransform::translation(h * 0.07f, h * 0.09f));
        c.g.strokePath(path, PathStrokeType(h * 0.12f, PathStrokeType::curved, PathStrokeType::rounded));
    }
    c.g.setColour(colour(t["colour"], c.print));
    c.g.fillPath(path);
}

// --- controls -----------------------------------------------------------------------------------------------

Path knurled(Pt centre, float r, int teeth, float depth) {
    Path p;
    for (int i = 0; i < teeth * 2; ++i) {
        const auto point = polar(centre, i % 2 == 0 ? r : r * (1.0f - depth), static_cast<float>(i) * pi / static_cast<float>(teeth));
        i == 0 ? p.startNewSubPath(point) : p.lineTo(point);
    }
    p.closeSubPath();
    return p.createPathWithRoundedCorners(r * 0.08f);
}

/** A diameter in millimetres, or s/m/l picked from the look's `knobSizes`. */
float knobSize(const Ctx& c, const var& k) {
    const auto& d = k["d"];
    if (d.isString()) {
        const auto& sizes = c.look["knobSizes"];
        const int i = d.toString() == "s" ? 0 : d.toString() == "l" ? 2 : 1;
        return sizes.isArray() ? static_cast<float>(sizes[i]) : std::array{11.0f, 16.0f, 24.0f}[static_cast<size_t>(i)];
    }
    return d.isVoid() ? num(c.look, "knobD", 16.0f) : static_cast<float>(d);
}

void knob(Ctx& c, const var& k) {
    const auto centre = c.at(k["at"]);
    const float d = knobSize(c, k), r = d / 2;
    const float value = num(k, "v", 5.0f), angle = juce::degreesToRadians(-135.0f + 27.0f * value);
    const auto style = k.getProperty("style", c.look.getProperty("knobStyle", "black")).toString();
    const auto scale = k.getProperty("scale", c.look["knobScale"]).toString();
    const auto ink = colour(k["ink"], c.print);
    const var plain;

    for (int i = 0; i <= 10; ++i) {
        const float a = juce::degreesToRadians(-135.0f + 27.0f * static_cast<float>(i));
        if (scale == "dots") {
            c.g.setColour(ink);
            c.g.fillEllipse(Rect(d * 0.07f, d * 0.07f).withCentre(polar(centre, r * 1.32f, a)));
        } else if (scale == "ticks") {
            stroke(c, polar(centre, r * 1.15f, a), polar(centre, r * 1.32f, a), d * 0.035f, ink);
        } else if (scale == "numbers" && i % 2 == 0) {
            text(c, juce::String(i), polar(centre, r * 1.42f, a), d * 0.17f, plain);
        }
    }
    if (scale == "arc") {
        Path arc;
        arc.addCentredArc(centre.x, centre.y, r * 1.3f, r * 1.3f, 0.0f, -0.75f * pi, 0.75f * pi, true);
        c.g.setColour(ink);
        c.g.strokePath(arc, PathStrokeType(c.line(d * 0.035f)));
        for (const float a : {-0.75f * pi, 0.0f, 0.75f * pi})
            stroke(c, polar(centre, r * 1.3f, a), polar(centre, r * 1.45f, a), d * 0.035f, ink);
    }

    softShadow(c, centre, r);
    const auto pointer = [&](float from, float to, float width, Colour col) {
        stroke(c, polar(centre, from, angle), polar(centre, to, angle), width, col);
    };
    const auto body = colour(k["colour"], Colour(0xFF1C1C1C));
    const Rect bounds(centre.x - r, centre.y - r, d, d);
    if (style == "boss") {
        c.g.setGradientFill(lit(body, bounds, 0.5f));
        c.g.fillPath(knurled(centre, r, 16, 0.08f));
        disc(c, centre, r * 0.62f, Colour(0xFFC9CDD1), 0.45f);
        pointer(r * 0.66f, r * 0.94f, d * 0.08f, Colours::white);
    } else if (style == "knurl") {
        c.g.setGradientFill(lit(body, bounds, 0.5f));
        c.g.fillPath(knurled(centre, r, 22, 0.06f));
        disc(c, centre, r * 0.8f, body.brighter(0.1f), 0.35f);
        pointer(r * 0.15f, r * 0.75f, d * 0.07f, colour(k["pointer"], Colours::white));
    } else if (style == "fender") {
        disc(c, centre, r, Colour(0xFF151515), 0.35f);
        const auto numbers = juce::JSON::parse(R"({"colour":"#E8E8E8","font":"sans"})");
        for (int i = 1; i <= 10; ++i)
            text(c, juce::String(i), polar(centre, r * 0.8f, juce::degreesToRadians(30.0f * (value - static_cast<float>(i)))), r * 0.2f, numbers);
        disc(c, centre, r * 0.56f, Colour(0xFF202020), 0.3f);
        disc(c, centre, r * 0.36f, Colour(0xFFD5D9DC), 0.5f);
    } else if (style == "marshall") {
        c.g.setGradientFill(lit(body, bounds, 0.5f));
        c.g.fillPath(knurled(centre, r, 20, 0.06f));
        disc(c, centre, r * 0.74f, Colour(0xFFD9B65A), 0.45f);
        pointer(r * 0.1f, r * 0.7f, d * 0.07f, Colour(0xFF2A2010));
    } else if (style == "alu") {
        c.g.setGradientFill(lit(Colour(0xFFB4B8BC), bounds, 0.4f));
        c.g.fillPath(knurled(centre, r, 30, 0.05f));
        disc(c, centre, r * 0.8f, Colour(0xFFDCDFE2), 0.35f);
        pointer(r * 0.2f, r * 0.78f, d * 0.07f, Colour(0xFF202020));
    } else if (style == "chicken") {
        disc(c, centre, r * 0.62f, body, 0.35f);
        Path head;
        head.startNewSubPath(polar(centre, r, angle));
        head.lineTo(polar(centre, r * 0.5f, angle + 0.9f));
        head.lineTo(polar(centre, r * 0.55f, angle + pi));
        head.lineTo(polar(centre, r * 0.5f, angle - 0.9f));
        head.closeSubPath();
        c.g.setGradientFill(lit(body, bounds, 0.4f));
        c.g.fillPath(head.createPathWithRoundedCorners(r * 0.25f));
        pointer(r * 0.3f, r * 0.9f, d * 0.06f, colour(k["pointer"], Colours::white));
    } else {
        disc(c, centre, r, body, 0.4f);
        disc(c, centre, r * 0.86f, body.brighter(0.08f), 0.25f);
        pointer(r * 0.45f, r * 0.8f, d * 0.06f, colour(k["pointer"], Colours::white));
    }

    if (const auto label = k["label"].toString(); label.isNotEmpty()) {
        const float h = num(c.look, "labelH", d * 0.16f);
        const float y = k["ly"].isVoid() ? centre.y + (k["above"] ? -1.0f : 1.0f) * (r * (scale.isEmpty() ? 1.0f : 1.4f) + h * 0.9f)
                                         : c.face.getY() + c.face.getHeight() * num(k, "ly", 0.0f);
        text(c, label, {centre.x, y}, h, c.look["labelStyle"]);
    }
}

void slider(Ctx& c, const var& s) {
    const auto centre = c.at(s["at"]);
    const float length = num(s, "len", 25.0f), w = num(s, "w", 5.0f), h = num(s, "h", 7.0f);
    c.g.setColour(Colour(0xFF050505));
    c.g.fillRoundedRectangle(Rect(1.5f, length).withCentre(centre), 0.75f);
    const auto cap = Rect(w, h).withCentre(centre.translated(0.0f, -num(s, "v", 0.0f) * (length - h) * 0.5f));
    softShadow(c, cap.getCentre(), w * 0.5f, 0.5f);
    Path p;
    p.addRoundedRectangle(cap, w * 0.3f);
    raised(c, p, colour(s["colour"], Colour(0xFFE6E0CB)), w * 0.08f, 0.15f);
    stroke(c, {cap.getX() + w * 0.2f, cap.getCentreY()}, {cap.getRight() - w * 0.2f, cap.getCentreY()}, h * 0.06f,
           Colours::black.withAlpha(0.45f));
}

void stomp(Ctx& c, Pt centre, float d) {
    softShadow(c, centre, d * 0.7f);
    Path nut;
    nut.addPolygon(centre, 6, d * 0.72f, pi / 6.0f);
    raised(c, nut, Colour(0xFFAEB2B6), d * 0.05f, 0.3f);
    disc(c, centre, d * 0.56f, Colour(0xFF8D9195), 0.3f);
    disc(c, centre, d * 0.5f, Colour(0xFFE2E5E8), 0.5f);
    c.g.setColour(Colours::white.withAlpha(0.6f));
    c.g.drawEllipse(Rect(d * 0.62f, d * 0.62f).withCentre(centre.translated(-d * 0.05f, -d * 0.06f)), c.line(d * 0.03f));
}

void toggle(Ctx& c, Pt centre, float d, bool up) {
    Path nut;
    nut.addPolygon(centre, 6, d * 0.5f, 0.0f);
    raised(c, nut, Colour(0xFFB5B9BD), d * 0.05f, 0.3f);
    const auto tip = centre.translated(0.0f, (up ? -0.62f : 0.62f) * d);
    softShadow(c, tip, d * 0.18f);
    stroke(c, centre, tip, d * 0.26f, Colour(0xFFC3C7CB));
    disc(c, tip, d * 0.17f, Colour(0xFFE6E9EC), 0.4f);
}

void lamp(Ctx& c, Pt centre, float d, Colour col, bool on, bool jewel) {
    const float r = d / 2;
    if (on) {
        c.g.setGradientFill(ColourGradient(col.withAlpha(0.55f), centre, col.withAlpha(0.0f), centre.translated(r * 2.6f, 0), true));
        c.g.fillEllipse(Rect(r * 5.2f, r * 5.2f).withCentre(centre));
    }
    disc(c, centre, r * (jewel ? 1.25f : 1.45f), jewel ? Colour(0xFFC6CACD) : Colour(0xFF161616), 0.4f);
    const auto lens = on ? col : col.darker(1.2f).withMultipliedSaturation(0.6f);
    c.g.setGradientFill(ColourGradient(on ? lens.brighter(0.9f) : lens.brighter(0.3f), centre.translated(-r * 0.3f, -r * 0.35f), lens.darker(0.5f),
                                       centre.translated(r, r), true));
    c.g.fillEllipse(Rect(d, d).withCentre(centre));
    c.g.setColour(Colours::white.withAlpha(on ? 0.75f : 0.4f));
    c.g.fillEllipse(Rect(r * 0.5f, r * 0.35f).withCentre(centre.translated(-r * 0.32f, -r * 0.42f)));
}

void jack(Ctx& c, Pt centre, float d) {
    disc(c, centre, d * 0.5f, Colour(0xFFC4C8CC), 0.45f);
    disc(c, centre, d * 0.36f, Colour(0xFF7E8286), 0.3f);
    c.g.setColour(Colour(0xFF050505));
    c.g.fillEllipse(Rect(d * 0.42f, d * 0.42f).withCentre(centre));
}

/** A guitar plug sticking out of the face edge at `at`, along `dir`. */
void plug(Ctx& c, Pt at, Pt dir, float length) {
    const Pt side(-dir.y, dir.x);
    const auto bar = [&](float from, float to, float width, Colour col) {
        Path p;
        p.startNewSubPath(at + dir * from + side * width * 0.5f);
        p.lineTo(at + dir * to + side * width * 0.5f);
        p.lineTo(at + dir * to - side * width * 0.5f);
        p.lineTo(at + dir * from - side * width * 0.5f);
        p.closeSubPath();
        raised(c, p, col, width * 0.1f, 0.4f);
    };
    bar(0.0f, length * 0.25f, 11.0f, Colour(0xFFB8BCC0));
    bar(length * 0.25f, length * 0.8f, 6.3f, Colour(0xFFD4D8DB));
    bar(length * 0.8f, length * 0.86f, 5.0f, Colour(0xFF151515));
    disc(c, at + dir * length * 0.93f, 3.0f, Colour(0xFFD4D8DB), 0.4f);
}

void vu(Ctx& c, Rect r, const var& m) {
    Path bezel;
    bezel.addRoundedRectangle(r, r.getHeight() * 0.06f);
    raised(c, bezel, Colour(0xFF1A1A1A), r.getHeight() * 0.03f);
    const auto face = r.reduced(r.getHeight() * 0.09f);
    const auto paper = colour(m["face"], Colour(0xFFF2E6B4));
    const bool on = m["lit"];
    c.g.setGradientFill(ColourGradient(on ? paper.brighter(0.15f) : paper, face.getCentreX(), face.getY(), on ? paper.darker(0.25f) : paper.darker(0.1f),
                                       face.getCentreX(), face.getBottom(), false));
    c.g.fillRect(face);
    Graphics::ScopedSaveState state(c.g);
    Path window;
    window.addRectangle(face);
    c.g.reduceClipRegion(window);
    const Pt pivot(face.getCentreX(), face.getBottom() + face.getHeight() * 0.45f);
    const float reach = face.getHeight() * 1.18f, ink = face.getHeight() * 0.025f;
    Path scale, red;
    scale.addCentredArc(pivot.x, pivot.y, reach, reach, 0.0f, -0.72f, 0.25f, true);
    red.addCentredArc(pivot.x, pivot.y, reach, reach, 0.0f, 0.25f, 0.72f, true);
    c.g.setColour(Colour(0xFF222222));
    c.g.strokePath(scale, PathStrokeType(c.line(ink)));
    c.g.setColour(Colour(0xFFD0241C));
    c.g.strokePath(red, PathStrokeType(c.line(ink * 3.0f)));
    for (int i = 0; i <= 8; ++i) {
        const float a = -0.72f + 1.44f * static_cast<float>(i) / 8.0f;
        stroke(c, polar(pivot, reach, a), polar(pivot, reach * 1.08f, a), ink, Colour(0xFF222222));
    }
    text(c, "VU", {face.getCentreX(), face.getY() + face.getHeight() * 0.7f}, face.getHeight() * 0.14f,
         juce::JSON::parse(R"({"colour":"#222222","font":"bold"})"));
    stroke(c, pivot, polar(pivot, reach * 1.12f, num(m, "v", -0.3f)), ink * 1.2f, Colour(0xFF111111));
    c.g.setGradientFill(ColourGradient(Colours::white.withAlpha(0.22f), face.getTopLeft(), Colours::transparentWhite, face.getCentre(), false));
    c.g.fillRect(face);
}

void grille(Ctx& c, Rect r, const var& gr) {
    const auto pattern = gr["pattern"].toString();
    struct Cloth {
        const char* name;
        juce::uint32 base, thread;
    };
    static constexpr Cloth cloths[] = {{"silver", 0xFF454D50, 0xFFD3D8DA}, {"basket", 0xFF1E1E1E, 0xFF707070}, {"oxblood", 0xFF4A1E1B, 0xFF9C5A52},
                                       {"wheat", 0xFFC2AE7C, 0xFF8C7448},  {"diamond", 0xFF2E2420, 0xFFB79E72}, {"salt", 0xFF4E4E4C, 0xFFB8B8B4},
                                       {"black", 0xFF181818, 0xFF4A4A4A},  {"mesh", 0xFF121212, 0xFF5A5A5A}};
    const auto* cloth = std::find_if(std::begin(cloths), std::end(cloths), [&](const Cloth& x) { return pattern == x.name; });
    if (cloth == std::end(cloths))
        cloth = cloths;
    const auto base = colour(gr["colour"], Colour(cloth->base)), thread = colour(gr["thread"], Colour(cloth->thread));
    const float corner = num(gr, "r", 2.0f);
    if (gr.hasProperty("piping")) {
        const float w = num(gr, "pw", 2.5f);
        c.g.setColour(colour(gr["piping"], Colours::white));
        c.g.drawRoundedRectangle(r.expanded(w * 0.5f), corner + w * 0.5f, c.line(w));
    }
    Path p;
    p.addRoundedRectangle(r, corner);
    c.g.setGradientFill(lit(base, r, 0.12f));
    c.g.fillPath(p);
    Graphics::ScopedSaveState state(c.g);
    c.g.reduceClipRegion(p);
    const float pitch = std::max(num(gr, "pitch", 3.5f), 3.0f * c.px);
    if (pattern == "silver" || pattern == "wheat" || pattern == "oxblood" || pattern == "salt") {
        c.g.setColour(thread.withAlpha(0.55f));
        for (float y = r.getY(); y < r.getBottom(); y += pitch)
            c.g.fillRect(Rect(r.getX(), y, r.getWidth(), pitch * 0.42f));
        c.g.setColour(base.darker(0.4f).withAlpha(0.5f));
        for (float x = r.getX(); x < r.getRight(); x += pitch)
            c.g.fillRect(Rect(x, r.getY(), pitch * 0.24f, r.getHeight()));
    } else {
        const float step = pattern == "diamond" ? pitch * 2.2f : pitch;
        c.g.setColour(thread.withAlpha(pattern == "diamond" ? 0.6f : 0.22f));
        for (float t = -r.getHeight(); t < r.getWidth(); t += step) {
            c.g.drawLine(r.getX() + t, r.getY(), r.getX() + t + r.getHeight(), r.getBottom(), c.line(step * 0.14f));
            c.g.drawLine(r.getX() + t, r.getBottom(), r.getX() + t + r.getHeight(), r.getY(), c.line(step * 0.14f));
        }
    }
    c.g.setGradientFill(ColourGradient(Colours::black.withAlpha(0.45f), r.getX(), r.getY(), Colours::transparentBlack, r.getX(),
                                       r.getY() + r.getHeight() * 0.1f, false));
    c.g.fillRect(r);
}

/** A rectangle with an optional round notch bitten out of its top edge (the Big Muff's field around the pi). */
Path notched(Rect r, float corner, float notchX, float notchR) {
    Path p;
    if (notchR <= 0.0f) {
        p.addRoundedRectangle(r, corner);
        return p;
    }
    p.startNewSubPath(r.getX() + corner, r.getY());
    p.lineTo(notchX - notchR, r.getY());
    p.addCentredArc(notchX, r.getY(), notchR, notchR, 0.0f, -0.5f * pi, -1.5f * pi);
    p.lineTo(r.getRight() - corner, r.getY());
    p.quadraticTo(r.getTopRight(), {r.getRight(), r.getY() + corner});
    p.lineTo(r.getRight(), r.getBottom() - corner);
    p.quadraticTo(r.getBottomRight(), {r.getRight() - corner, r.getBottom()});
    p.lineTo(r.getX() + corner, r.getBottom());
    p.quadraticTo(r.getBottomLeft(), {r.getX(), r.getBottom() - corner});
    p.lineTo(r.getX(), r.getY() + corner);
    p.quadraticTo(r.getTopLeft(), {r.getX() + corner, r.getY()});
    p.closeSubPath();
    return p;
}

void panel(Ctx& c, const var& it) {
    const auto r = c.box(it["rect"]);
    const auto& notch = it["notch"];
    const auto path = notch.isArray() ? notched(r, num(it, "r", 0.0f), c.face.getX() + c.face.getWidth() * static_cast<float>(notch[0]),
                                                static_cast<float>(notch[1]))
                                      : notched(r, num(it, "r", 0.0f), 0.0f, 0.0f);
    const auto kind = it["finish"].toString();
    if (it.hasProperty("fill")) {
        const auto fill = colour(it["fill"], c.body);
        if (kind == "rubber" || kind == "metal" || kind == "raised") {
            softShadow(c, r.getCentre(), std::max(r.getWidth(), r.getHeight()) * 0.42f, 0.25f);
            raised(c, path, fill, std::min(r.getWidth(), r.getHeight()) * 0.05f, kind == "metal" ? 0.35f : 0.15f);
            if (kind == "metal") {
                c.g.setColour(fill.darker(0.25f));
                c.g.fillRoundedRectangle(r.reduced(r.getHeight() * 0.16f), r.getHeight() * 0.08f);
            }
        } else {
            c.g.setGradientFill(lit(fill, r, kind == "gold" ? 0.25f : 0.08f));
            c.g.fillPath(path);
            finish(c, path, kind == "gold" ? juce::String("brushed") : kind, 7);
        }
    }
    if (it.hasProperty("line")) {
        c.g.setColour(colour(it["line"], c.print));
        c.g.strokePath(path, PathStrokeType(c.line(num(it, "lw", 0.6f))));
    }
}

void hornedPi(Ctx& c, Pt at, float h, Colour col) {
    Path p;
    p.startNewSubPath(at.x - 0.55f * h, at.y - 0.2f * h);
    p.quadraticTo(at.x - 0.5f * h, at.y - 0.38f * h, at.x - 0.2f * h, at.y - 0.36f * h);
    p.lineTo(at.x + 0.3f * h, at.y - 0.36f * h);
    p.quadraticTo(at.x + 0.55f * h, at.y - 0.36f * h, at.x + 0.58f * h, at.y - 0.5f * h);
    for (const float side : {-1.0f, 1.0f}) {
        const float x = at.x + side * 0.2f * h;
        p.startNewSubPath(x, at.y - 0.34f * h);
        p.cubicTo(x, at.y + 0.05f * h, x + side * 0.05f * h, at.y + 0.35f * h, x + side * 0.28f * h, at.y + 0.42f * h);
        p.cubicTo(x + side * 0.42f * h, at.y + 0.46f * h, x + side * 0.42f * h, at.y + 0.22f * h, x + side * 0.26f * h, at.y + 0.24f * h);
    }
    c.g.setColour(col);
    c.g.strokePath(p, PathStrokeType(h * 0.13f, PathStrokeType::curved, PathStrokeType::rounded));
}

/** The Fuzz Face's ribbed rubber wedge: from `apex` out to the rim between two screen angles (degrees from three o'clock). */
void wedge(Ctx& c, const var& it) {
    const auto apex = c.at(it["apex"]);
    const auto centre = c.face.getCentre();
    const float radius = c.face.getWidth() * num(it, "r", 0.46f);
    const float from = juce::degreesToRadians(num(it, "from", 0.0f) + 90.0f), to = juce::degreesToRadians(num(it, "to", 90.0f) + 90.0f);
    Path p;
    p.startNewSubPath(apex);
    p.lineTo(polar(centre, radius, from));
    p.addCentredArc(centre.x, centre.y, radius, radius, 0.0f, from, to);
    p.closeSubPath();
    p = p.createPathWithRoundedCorners(radius * 0.06f);
    c.g.setColour(colour(it["fill"], Colour(0xFF151515)));
    c.g.fillPath(p);
    Graphics::ScopedSaveState state(c.g);
    c.g.reduceClipRegion(p);
    const auto b = p.getBounds();
    const float pitch = std::max(2.2f, 3.0f * c.px);
    c.g.setColour(Colours::white.withAlpha(0.13f));
    for (float t = -b.getHeight(); t < b.getWidth(); t += pitch)
        c.g.drawLine(b.getX() + t, b.getY(), b.getX() + t + b.getHeight() * 0.35f, b.getBottom(), c.line(pitch * 0.35f));
}

void item(Ctx& c, const var& it) {
    const auto type = it["t"].toString();
    if (type == "knob")
        knob(c, it);
    else if (type == "slider")
        slider(c, it);
    else if (type == "text")
        text(c, it["text"].toString(), c.at(it["at"]), num(it, "h", num(c.look, "labelH", 3.0f)), it);
    else if (type == "rect")
        panel(c, it);
    else if (type == "grille")
        grille(c, c.box(it["rect"]), it);
    else if (type == "stomp")
        stomp(c, c.at(it["at"]), num(it, "d", 11.0f));
    else if (type == "toggle")
        toggle(c, c.at(it["at"]), num(it, "d", 7.0f), !it["down"]);
    else if (type == "led" || type == "jewel")
        lamp(c, c.at(it["at"]), num(it, "d", 3.0f), colour(it["colour"], Colour(0xFFFF2A1C)), it.getProperty("lit", true), type == "jewel");
    else if (type == "jack")
        jack(c, c.at(it["at"]), num(it, "d", 10.0f));
    else if (type == "plug")
        plug(c, c.at(it["at"]), {num(it, "dx", -1.0f), num(it, "dy", 0.0f)}, num(it, "len", 30.0f));
    else if (type == "vu")
        vu(c, c.box(it["rect"]), it);
    else if (type == "wedge")
        wedge(c, it);
    else if (type == "pi")
        hornedPi(c, c.at(it["at"]), num(it, "h", 20.0f), colour(it["colour"], c.print));
    else if (type == "screw") {
        const auto at = c.at(it["at"]);
        const float d = num(it, "d", 3.5f);
        disc(c, at, d * 0.5f, Colour(0xFFB0B4B8), 0.45f);
        stroke(c, at.translated(-d * 0.3f, 0), at.translated(d * 0.3f, 0), d * 0.12f, Colour(0xFF4A4D50));
        stroke(c, at.translated(0, -d * 0.3f), at.translated(0, d * 0.3f), d * 0.12f, Colour(0xFF4A4D50));
    } else if (type == "button" || type == "rocker") {
        const auto r = c.box(it["rect"]);
        const float small = std::min(r.getWidth(), r.getHeight());
        Path p;
        p.addRoundedRectangle(r, small * 0.15f);
        raised(c, p, colour(it["colour"], Colour(0xFF151515)), small * 0.1f, 0.3f);
        if (type == "rocker") {
            c.g.setColour(Colours::black.withAlpha(0.3f));
            c.g.fillRect(r.withTrimmedTop(r.getHeight() * 0.5f).reduced(r.getWidth() * 0.1f, 0.0f));
            stroke(c, {r.getCentreX(), r.getY() + r.getHeight() * 0.15f}, {r.getCentreX(), r.getY() + r.getHeight() * 0.35f}, r.getWidth() * 0.07f,
                   Colours::white.withAlpha(0.8f));
        }
    } else if (type == "badge") {
        const auto r = c.box(it["rect"]);
        Path p;
        p.addRoundedRectangle(r, r.getHeight() * 0.3f);
        p.applyTransform(AffineTransform::translation(-r.getCentreX(), -r.getCentreY())
                             .sheared(num(it, "shear", 0.0f), 0.0f)
                             .rotated(juce::degreesToRadians(num(it, "rot", 0.0f)))
                             .translated(r.getCentreX(), r.getCentreY()));
        softShadow(c, r.getCentre(), r.getHeight() * 0.6f, 0.35f);
        raised(c, p, colour(it["colour"], Colour(0xFFD7DADD)), r.getHeight() * 0.1f, 0.45f);
    } else if (type == "line") {
        stroke(c, c.at(it["from"]), c.at(it["to"]), num(it, "lw", 0.5f), colour(it["colour"], c.print));
    } else if (type == "arrow") {
        const auto from = c.at(it["from"]), to = c.at(it["to"]);
        const float w = num(it, "lw", 0.6f), head = w * 3.2f;
        const auto dir = (to - from) / std::max(0.01f, from.getDistanceFrom(to));
        const Pt side(-dir.y, dir.x);
        stroke(c, from, to - dir * head * 0.8f, w, colour(it["colour"], c.print));
        Path p;
        p.addTriangle(to, to - dir * head * 1.4f + side * head * 0.7f, to - dir * head * 1.4f - side * head * 0.7f);
        c.g.fillPath(p);
    } else if (type == "lines") {
        const auto r = c.box(it["rect"]);
        const int n = static_cast<int>(num(it, "n", 5.0f));
        for (int i = 0; i < n; ++i) {
            const float y = r.getY() + r.getHeight() * static_cast<float>(i) / static_cast<float>(std::max(1, n - 1));
            stroke(c, {r.getX(), y}, {r.getRight(), y}, num(it, "lw", 0.3f), colour(it["colour"], c.print));
        }
    }
}

// --- enclosures ---------------------------------------------------------------------------------------------

Pt sizeOf(const juce::String& form, const var& look) {
    static const std::map<juce::String, Pt> sizes{
        {"mini", {39, 94}},         {"small", {60, 112}},  {"medium", {67, 122}},     {"boss", {73, 129}},         {"wide", {120, 150}},
        {"round", {150, 150}},      {"wah", {255, 90}},    {"combo", {622, 445}},     {"combo-small", {470, 390}}, {"combo-wide", {680, 520}},
        {"combo-4x10", {600, 670}}, {"head", {740, 300}},  {"module500", {38, 133}}, {"strip", {45, 400}}};
    if (look["size"].isArray())
        return {static_cast<float>(look["size"][0]), static_cast<float>(look["size"][1])};
    if (form == "rack")
        return {483.0f, 44.45f * num(look, "u", 1.0f)};
    const auto found = sizes.find(form);
    return found != sizes.end() ? found->second : Pt(73, 129);
}

bool isAmp(const juce::String& form) { return form.startsWith("combo") || form == "head"; }
bool isPedal(const juce::String& form) { return !isAmp(form) && form != "rack" && form != "module500" && form != "strip" && form != "wah"; }

/** A wah or volume pedal from the side: base, the treadle tilted up at the toe, the gap between them. */
struct Wah {
    Rect base;
    Pt heel;
    Path treadle;
    explicit Wah(Pt size) : base(0.0f, size.y * 0.56f, size.x, size.y * 0.34f), heel(size.x * 0.1f, size.y * 0.55f) {
        treadle.addRoundedRectangle(heel.x - size.x * 0.08f, heel.y - size.y * 0.17f, size.x * 0.97f, size.y * 0.17f, size.y * 0.04f);
        treadle.applyTransform(AffineTransform::rotation(juce::degreesToRadians(-7.0f), heel.x, heel.y));
    }
};

Path silhouette(const juce::String& form, Pt size, float depth, float handle) {
    Path p;
    if (form == "round")
        p.addEllipse(0, 0, size.x, size.y + depth);
    else if (form == "wah") {
        const Wah wah(size);
        p.addRoundedRectangle(wah.base, size.y * 0.04f);
        p.addPath(wah.treadle);
    } else
        p.addRoundedRectangle(0, 0, size.x, size.y + depth, std::min(size.x, size.y) * 0.05f);
    if (handle > 0.0f)
        p.addRoundedRectangle(size.x * 0.39f, -handle, size.x * 0.22f, handle + 2.0f, handle * 0.4f);
    return p;
}

void enclosure(Ctx& c, const juce::String& form, Pt size, float depth, float handle, int seed) {
    const auto& look = c.look;
    const auto kind = look["finish"].toString();
    const float w = size.x, h = size.y, bevel = std::min(w, h) * 0.022f;
    if (isPedal(form)) {
        const float corner = num(look, "corner", form == "round" ? 0.0f : std::min(w, h) * 0.07f);
        const auto shape = [&](Rect r) {
            Path p;
            form == "round" ? p.addEllipse(r) : p.addRoundedRectangle(r, corner);
            return p;
        };
        if (const auto* jacks = look["jacks"].getArray())
            for (const auto& y : *jacks)
                for (const float x : {-2.8f, w - 0.4f}) {
                    Path nut;
                    nut.addRoundedRectangle(x, h * static_cast<float>(y) - 4.5f, 3.2f, 9.0f, 0.8f);
                    raised(c, nut, Colour(0xFFA9ADB1), 0.4f, 0.3f);
                }
        c.g.setColour(c.body.darker(0.7f));
        c.g.fillPath(shape({0, depth, w, h}));
        if (form == "boss") {
            const float split = h * num(look, "split", 0.34f), inset = num(look, "topInset", 4.4f);
            const auto top = shape({inset, 0, w - 2 * inset, split + corner});
            raised(c, top, c.body, bevel);
            finish(c, top, kind, seed);
            c.g.setGradientFill(ColourGradient(Colours::black.withAlpha(0.4f), 0, split, Colours::transparentBlack, 0, split - 3.0f, false));
            c.g.fillRect(Rect(inset, split - 3.0f, w - 2 * inset, 3.0f));
            const auto cover = shape({0, split, w, h - split});
            raised(c, cover, c.body, bevel);
            finish(c, cover, kind, seed + 1);
        } else {
            const auto top = shape({0, 0, w, h});
            raised(c, top, c.body, bevel);
            finish(c, top, kind, seed);
        }
        return;
    }
    if (form == "wah") {
        const Wah wah(size);
        c.g.setColour(Colour(0xFF0A0A0A));
        for (const float x : {0.05f, 0.85f})
            c.g.fillRoundedRectangle(w * x, h * 0.86f, w * 0.08f, h * 0.14f, h * 0.02f);
        Path gap;
        gap.startNewSubPath(wah.heel);
        gap.lineTo(wah.treadle.getBounds().getRight() - w * 0.04f, wah.treadle.getBounds().getY() + h * 0.2f);
        gap.lineTo(w * 0.93f, wah.base.getY() + 1.0f);
        gap.lineTo(wah.heel.x, wah.base.getY() + 1.0f);
        gap.closeSubPath();
        c.g.fillPath(gap);
        c.g.setColour(Colour(0xFFB5B9BD));
        c.g.fillRect(Rect(w * 0.785f, wah.base.getY() - h * 0.12f, w * 0.03f, h * 0.12f));
        Path base;
        base.addRoundedRectangle(wah.base, h * 0.04f);
        raised(c, base, c.body, bevel);
        finish(c, base, kind, seed);
        raised(c, wah.treadle, c.body.brighter(0.08f), bevel);
        finish(c, wah.treadle, kind, seed + 1);
        return;
    }
    if (isAmp(form)) {
        if (handle > 0.0f) {
            Path strap;
            strap.addRoundedRectangle(w * 0.39f, -handle, w * 0.22f, handle + 2.0f, handle * 0.4f);
            raised(c, strap, Colour(0xFF1A1A1A), handle * 0.15f);
            c.g.setColour(Colour(0xFFC2C6C9));
            for (const float x : {0.375f, 0.6f})
                c.g.fillRoundedRectangle(w * x, -handle * 0.35f, w * 0.025f, handle * 0.35f + 1.0f, 1.0f);
        }
        Path cab;
        cab.addRoundedRectangle(0, 0, w, h, num(look, "corner", std::min(w, h) * 0.03f));
        raised(c, cab, colour(look["tolex"], Colour(0xFF1A1A1A)), bevel * 0.6f, 0.15f);
        finish(c, cab, look.getProperty("tolexFinish", "grain").toString(), seed);
        if (const auto corners = look["corners"].toString(); corners.isNotEmpty()) {
            const float s = std::min(w, h) * 0.075f;
            for (const auto& at : {Pt(0, 0), Pt(w - s, 0), Pt(0, h - s), Pt(w - s, h - s)}) {
                Path cap;
                cap.addRoundedRectangle(at.x, at.y, s, s, s * 0.3f);
                raised(c, cap, corners == "chrome" ? Colour(0xFFC4C8CB) : Colour(0xFF0E0E0E), s * 0.08f, 0.4f);
            }
        }
        return;
    }
    Path plate;
    plate.addRoundedRectangle(0, 0, w, h, 1.0f);
    raised(c, plate, c.body, std::min(1.2f, h * 0.02f), 0.12f);
    finish(c, plate, kind, seed);
    const auto screw = [&](Pt at) {
        c.g.setColour(Colours::black.withAlpha(0.55f));
        c.g.fillRoundedRectangle(Rect(7.0f, 3.6f).withCentre(at), 1.8f);
        disc(c, at, 2.4f, Colour(0xFFB4B8BB), 0.45f);
        stroke(c, at.translated(-1.4f, 0), at.translated(1.4f, 0), 0.35f, Colour(0xFF505356));
        stroke(c, at.translated(0, -1.4f), at.translated(0, 1.4f), 0.35f, Colour(0xFF505356));
    };
    if (form == "rack") {
        const float ear = 19.0f;
        for (const float x : {ear, w - ear})
            stroke(c, {x, 0.0f}, {x, h}, 0.4f, Colours::black.withAlpha(0.18f));
        for (const float x : {ear * 0.5f, w - ear * 0.5f})
            for (const float y : (h < 50.0f ? std::vector<float>{h * 0.5f} : std::vector<float>{6.35f, h - 6.35f}))
                screw({x, y});
    } else {
        for (const float y : {4.0f, h - 4.0f})
            screw({w * 0.5f, y});
    }
}

void render(Graphics& g, Rect area, const juce::String& name, const var& look) {
    const auto form = look["form"].toString();
    const auto size = sizeOf(form, look);
    const float depth = isPedal(form) ? num(look, "depth", std::min(size.x, size.y) * 0.045f) : 0.0f;
    const float handle = isAmp(form) && look["handle"] ? size.y * 0.04f + 6.0f : 0.0f;
    const float jackOut = isPedal(form) && look["jacks"].isArray() ? 2.8f : 0.0f;
    const auto& pad = look["pad"];
    const auto extra = [&](int i) { return pad.isArray() ? static_cast<float>(pad[i]) : 0.0f; };
    const Rect extent(-jackOut - extra(0), -handle - extra(1), size.x + 2 * jackOut + extra(0) + extra(2), size.y + handle + depth + extra(1) + extra(3));

    const auto room = area.reduced(area.getWidth() * 0.05f + 1.0f, area.getHeight() * 0.07f + 1.0f);
    const float k = std::min(room.getWidth() / extent.getWidth(), room.getHeight() / extent.getHeight());
    const auto toPixels = AffineTransform::translation(-extent.getCentreX(), -extent.getCentreY())
                              .scaled(k)
                              .translated(room.getCentreX(), room.getCentreY() - area.getHeight() * 0.015f);
    const int blur = std::max(2, juce::roundToInt(std::min(extent.getWidth(), extent.getHeight()) * k * 0.05f));
    auto shadow = silhouette(form, size, depth, handle);
    shadow.applyTransform(toPixels);
    juce::DropShadow(Colours::black.withAlpha(0.6f), blur, {juce::roundToInt(blur * 0.25f), juce::roundToInt(blur * 0.5f)}).drawForPath(g, shadow);

    g.addTransform(toPixels);
    Ctx c{g, look, {0, 0, size.x, size.y}, 1.0f / k, colour(look["body"], Colour(0xFF888888)), colour(look["print"], Colour(0xFF151515))};
    enclosure(c, form, size, depth, handle, name.hashCode());
    if (const auto* items = look["items"].getArray())
        for (const auto& it : *items)
            item(c, it);
}

// --- devices without a look yet ------------------------------------------------------------------------------

juce::File factoryFile(const juce::String& name) {
    for (const auto* folder : {"amps", "pedals_fx", "studio"})
        if (const auto file = FactorySchematics::folder().getChildFile(folder).getChildFile(name + ".livewdf"); file.existsAsFile())
            return file;
    return {};
}

int knobCount(const juce::File& file) {
    juce::StringArray labels;
    const auto document = juce::JSON::parse(file);
    if (const auto* parts = document.getProperty("components", {}).getArray())
        for (const auto& part : *parts)
            if (const auto type = part["type"].toString(); type == "pot" || type == "varres")
                labels.addIfNotAlreadyThere(part["properties"]["label"].toString());
    return juce::jlimit(1, 8, labels.size());
}

/** A plain look made up from the folder and the knob count. */
var guessedLook(const juce::String& name) {
    const auto file = factoryFile(name);
    const auto folder = file.getParentDirectory().getFileName();
    const int knobs = knobCount(file);
    auto* look = new juce::DynamicObject();
    look->setProperty("body", "#" + Colour::fromHSV(static_cast<float>(std::abs(name.hashCode() % 360)) / 360.0f, 0.5f, 0.75f, 1.0f).toDisplayString(false));
    juce::Array<var> items;
    const auto row = [&](float y, const juce::String& rest) {
        for (int i = 0; i < knobs; ++i)
            items.add(juce::JSON::parse("{\"t\":\"knob\",\"at\":[" + juce::String((static_cast<float>(i) + 0.5f) / static_cast<float>(knobs) * 0.9f + 0.05f)
                                        + "," + juce::String(y) + "]," + rest + "}"));
    };
    if (folder == "amps") {
        look->setProperty("form", "head");
        look->setProperty("handle", true);
        items.add(juce::JSON::parse(R"({"t":"grille","rect":[0.03,0.06,0.94,0.62],"pattern":"black"})"));
        items.add(juce::JSON::parse(R"({"t":"rect","rect":[0.03,0.71,0.94,0.24],"fill":"#2A2A2A"})"));
        row(0.83f, R"("d":20)");
    } else if (folder == "studio") {
        look->setProperty("form", "rack");
        look->setProperty("u", 2);
        look->setProperty("body", "#5B6168");
        row(0.5f, R"("d":22,"style":"alu")");
    } else {
        look->setProperty("form", "medium");
        look->setProperty("jacks", juce::Array<var>{0.3});
        row(0.18f, knobs > 3 ? R"("d":"s")" : R"("d":"m")");
        items.add(juce::JSON::parse(R"({"t":"stomp","at":[0.5,0.78],"d":11})"));
    }
    look->setProperty("items", items);
    return var(look);
}

}  // namespace

void draw(Graphics& g, Rect area, const juce::String& deviceName) {
    struct Key {
        juce::String name;
        int w, h;
        bool operator<(const Key& other) const { return std::tie(w, h, name) < std::tie(other.w, other.h, other.name); }
    };
    static std::map<Key, juce::Image> cache;
    const float scale = g.getInternalContext().getPhysicalPixelScaleFactor();
    const Key key{deviceName, juce::roundToInt(area.getWidth() * scale), juce::roundToInt(area.getHeight() * scale)};
    if (key.w <= 0 || key.h <= 0)
        return;
    auto found = cache.find(key);
    if (found == cache.end()) {
        // Window resizes keep adding sizes; starting over now and then is cheaper than tracking use.
        if (cache.size() > 600)
            cache.clear();
        juce::Image image(juce::Image::ARGB, key.w, key.h, true);
        Graphics canvas(image);
        const auto look = deviceName.isEmpty() ? var() : looks()[juce::Identifier(deviceName)];
        render(canvas, {static_cast<float>(key.w), static_cast<float>(key.h)}, deviceName, look.isObject() ? look : guessedLook(deviceName));
        found = cache.emplace(key, image).first;
    }
    g.drawImage(found->second, area);
}

}  // namespace livewdf::editor::DevicePicture

#include "DevicePicture.h"
#include "FactorySchematics.h"
#include "Fonts.h"

#include <BinaryData.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <map>
#include <tuple>
#include <utility>
#include <vector>

// Devices are drawn from schematics/device-looks.json as a set of flat icons: a form factor (the enclosure, in
// millimetres) plus colours and controls placed in fractions of the face. One light, one bevel, one shadow and
// one knob design for all, so only shape, colour and layout tell the devices apart. Cached per device and size.
namespace livewdf::editor::DevicePicture {
namespace {

using juce::AffineTransform;
using juce::Colour;
using juce::ColourGradient;
using juce::Graphics;
using juce::Path;
using juce::PathStrokeType;
using juce::var;
using Pt = juce::Point<float>;
using Rect = juce::Rectangle<float>;
namespace Colours = juce::Colours;
constexpr float pi = juce::MathConstants<float>::pi;

const var& looks() {
    static const var all = [] {
        // A looks file under work is tried without building it in.
        if (const char* path = std::getenv("LIVEWDF_DEVICE_LOOKS"))
            if (auto own = juce::JSON::parse(juce::File::getCurrentWorkingDirectory().getChildFile(juce::String::fromUTF8(path))); own.isObject())
                return own;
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
    auto hex = value.toString().trimCharactersAtStart("#");
    if (hex.length() == 3)
        hex = juce::String::repeatedString(hex.substring(0, 1), 2) + juce::String::repeatedString(hex.substring(1, 2), 2)
              + juce::String::repeatedString(hex.substring(2, 3), 2);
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
    float px;     // millimetres per output pixel
    float bevel;  // millimetres, the same share of the card for every device
    float least;  // smallest control diameter, so a lone knob or a toggle still shows on a small card
    Colour body;
    float readable = 6.0f;  // the smallest lettering drawn, in pixels

    Pt at(const var& a) const {
        return {face.getX() + face.getWidth() * static_cast<float>(a[0]), face.getY() + face.getHeight() * static_cast<float>(a[1])};
    }
    Rect box(const var& a) const {
        return {face.getX() + face.getWidth() * static_cast<float>(a[0]), face.getY() + face.getHeight() * static_cast<float>(a[1]),
                face.getWidth() * static_cast<float>(a[2]), face.getHeight() * static_cast<float>(a[3])};
    }
    float line(float mm) const { return std::max(mm, 0.9f * px); }
};

// --- the shared style ---------------------------------------------------------------------------------------

/** Lit from above: a touch lighter at the top edge, a touch darker at the bottom. */
ColourGradient lit(Colour c, Rect b) {
    return {c.brighter(0.12f), b.getCentreX(), b.getY(), c.darker(0.12f), b.getCentreX(), b.getBottom(), false};
}

/** A body or panel: flat colour, a bevel catching the light on top and falling off at the bottom, a crisp edge. */
void raised(Ctx& c, const Path& path, Colour col) {
    const auto b = path.getBounds();
    c.g.setGradientFill(lit(col, b));
    c.g.fillPath(path);
    {
        Graphics::ScopedSaveState state(c.g);
        c.g.reduceClipRegion(path);
        ColourGradient edge(Colours::white.withAlpha(0.35f), b.getCentreX(), b.getY(), Colours::black.withAlpha(0.3f), b.getCentreX(), b.getBottom(),
                            false);
        edge.addColour(0.4, Colours::transparentWhite);
        edge.addColour(0.6, Colours::transparentBlack);
        c.g.setGradientFill(edge);
        c.g.strokePath(path, PathStrokeType(c.bevel * 2.0f));
    }
    c.g.setColour(col.darker(1.2f).withAlpha(0.6f));
    c.g.strokePath(path, PathStrokeType(c.px));
}

void disc(Ctx& c, Pt centre, float r, Colour col) {
    const Rect b(centre.x - r, centre.y - r, 2 * r, 2 * r);
    c.g.setGradientFill(lit(col, b));
    c.g.fillEllipse(b);
}

void dropShadow(Ctx& c, Rect b) {
    const auto at = b.getCentre().translated(0.0f, b.getHeight() * 0.12f);
    const float r = std::max(b.getWidth(), b.getHeight()) * 0.62f;
    c.g.setGradientFill(ColourGradient(Colours::black.withAlpha(0.4f), at, Colours::transparentBlack, at.translated(r, 0.0f), true));
    c.g.fillEllipse(Rect(2 * r, 2 * r).withCentre(at));
}

void stroke(Ctx& c, Pt from, Pt to, float width, Colour col) {
    Path p;
    p.startNewSubPath(from);
    p.lineTo(to);
    c.g.setColour(col);
    c.g.strokePath(p, PathStrokeType(c.line(width), PathStrokeType::curved, PathStrokeType::rounded));
}

// --- controls -----------------------------------------------------------------------------------------------

/** Sizes s/m/l come from the look. */
float knobDiameter(const var& look, const var& k) {
    const auto& size = k["d"];
    const auto& sizes = look["knobSizes"];
    const int index = size.toString() == "s" ? 0 : size.toString() == "l" ? 2 : 1;
    return size.isString() || size.isVoid() ? (sizes.isArray() ? static_cast<float>(sizes[index]) : std::array{11.0f, 16.0f, 23.0f}[static_cast<size_t>(index)])
                                            : static_cast<float>(size);
}

/** One knob design: a disc in the knob's colour, an optional cap, a pointer. */
void knob(Ctx& c, const var& k) {
    const float d = knobDiameter(c.look, k);
    const float r = std::max(d, c.least) / 2, angle = juce::degreesToRadians(-135.0f + 27.0f * num(k, "v", 5.0f));
    const auto centre = c.at(k["at"]);
    const auto style = k.getProperty("style", c.look.getProperty("knobStyle", "black")).toString();
    struct Kind {
        const char* name;
        juce::uint32 cap;
        float capR;
    };
    static constexpr Kind kinds[] = {{"boss", 0xFFC9CDD1, 0.6f}, {"fender", 0xFFD5D9DC, 0.4f}, {"marshall", 0xFFD9B65A, 0.7f}};
    const auto* kind = std::find_if(std::begin(kinds), std::end(kinds), [&](const Kind& x) { return style == x.name; });
    const auto body = colour(k["colour"], style == "alu" ? Colour(0xFFCDD1D4) : Colour(0xFF1C1C1C));

    // The printed scale, 0 to 10, while the knob has its true size.
    if (k.hasProperty("ticks") && r <= d / 2)
        for (int i = 0; i <= 10; ++i) {
            const float to = juce::degreesToRadians(-135.0f + 27.0f * static_cast<float>(i));
            stroke(c, polar(centre, r * 1.15f, to), polar(centre, r * 1.32f, to), 0.4f, colour(k["ticks"], Colours::white));
        }
    dropShadow(c, Rect(2 * r, 2 * r).withCentre(centre));
    disc(c, centre, r, body);
    if (kind != std::end(kinds))
        disc(c, centre, r * kind->capR, colour(k["cap"], Colour(kind->cap)));
    const auto ink = colour(k["pointer"], body.getPerceivedBrightness() > 0.5f ? Colour(0xFF202020) : Colours::white);
    stroke(c, polar(centre, r * 0.25f, angle), polar(centre, r * 0.85f, angle), r * 0.16f, ink);
}

Pt sizeOf(const juce::String& form, const var& look);

/** A slider's track on a face of `size`, which a panel to play may stretch. */
float sliderLength(const var& look, Pt size, const var& s) {
    const auto own = sizeOf(look["form"].toString(), look);
    return num(s, "len", 25.0f) * (s["horizontal"] ? size.x / own.x : size.y / own.y);
}

void slider(Ctx& c, const var& s) {
    const auto centre = c.at(s["at"]);
    const float length = sliderLength(c.look, {c.face.getWidth(), c.face.getHeight()}, s), w = num(s, "w", 5.0f), h = num(s, "h", 7.0f), travel = num(s, "v", 0.0f) * (length - h) * 0.5f;
    const bool across = s["horizontal"];
    c.g.setColour(Colour(0xFF050505));
    c.g.fillRoundedRectangle(across ? Rect(length, 1.5f).withCentre(centre) : Rect(1.5f, length).withCentre(centre), 0.75f);
    const auto cap = across ? Rect(h, w).withCentre(centre.translated(travel, 0.0f)) : Rect(w, h).withCentre(centre.translated(0.0f, -travel));
    dropShadow(c, cap);
    c.g.setGradientFill(lit(colour(s["colour"], Colour(0xFFE6E0CB)), cap));
    c.g.fillRoundedRectangle(cap, w * 0.3f);
}

void lamp(Ctx& c, Pt centre, float d, Colour col, bool on) {
    const float r = d / 2;
    if (on) {
        c.g.setGradientFill(ColourGradient(col.withAlpha(0.5f), centre, col.withAlpha(0.0f), centre.translated(r * 2.4f, 0), true));
        c.g.fillEllipse(Rect(r * 4.8f, r * 4.8f).withCentre(centre));
    }
    disc(c, centre, r, on ? col.brighter(0.3f) : col.darker(1.0f));
}

/** A guitar plug sticking out of the face edge at `at`, along `dir`. */
void plug(Ctx& c, Pt at, Pt dir, float length) {
    const Pt side(-dir.y, dir.x);
    const auto bar = [&](float from, float to, float width, Colour col) {
        Path p;
        p.addQuadrilateral(at.x + dir.x * from + side.x * width / 2, at.y + dir.y * from + side.y * width / 2, at.x + dir.x * to + side.x * width / 2,
                           at.y + dir.y * to + side.y * width / 2, at.x + dir.x * to - side.x * width / 2, at.y + dir.y * to - side.y * width / 2,
                           at.x + dir.x * from - side.x * width / 2, at.y + dir.y * from - side.y * width / 2);
        c.g.setGradientFill(lit(col, p.getBounds()));
        c.g.fillPath(p);
    };
    bar(0.0f, length * 0.3f, 11.0f, Colour(0xFFA9ADB1));
    bar(length * 0.3f, length * 0.82f, 6.5f, Colour(0xFFD4D8DB));
    bar(length * 0.82f, length * 0.88f, 5.0f, Colour(0xFF1A1A1A));
    disc(c, at + dir * length * 0.93f, 3.2f, Colour(0xFFD4D8DB));
}

void vu(Ctx& c, Rect r, const var& m) {
    c.g.setColour(Colour(0xFF1A1A1A));
    c.g.fillRoundedRectangle(r, r.getHeight() * 0.06f);
    const auto face = r.reduced(r.getHeight() * 0.09f);
    c.g.setColour(colour(m["face"], Colour(0xFFF2E6B4)));
    c.g.fillRect(face);
    Graphics::ScopedSaveState state(c.g);
    Path window;
    window.addRectangle(face);
    c.g.reduceClipRegion(window);
    const Pt pivot(face.getCentreX(), face.getBottom() + face.getHeight() * 0.45f);
    const float reach = face.getHeight() * 1.18f, ink = face.getHeight() * 0.03f;
    Path scale, red;
    scale.addCentredArc(pivot.x, pivot.y, reach, reach, 0.0f, -0.72f, 0.25f, true);
    red.addCentredArc(pivot.x, pivot.y, reach, reach, 0.0f, 0.25f, 0.72f, true);
    c.g.setColour(Colour(0xFF222222));
    c.g.strokePath(scale, PathStrokeType(c.line(ink)));
    c.g.setColour(Colour(0xFFD0241C));
    c.g.strokePath(red, PathStrokeType(c.line(ink * 2.5f)));
    stroke(c, pivot, polar(pivot, reach * 1.12f, num(m, "v", -0.3f)), ink, Colour(0xFF111111));
}

/** Grille cloth: its colour with the same fine, quiet weave for every cloth; `plain` is vinyl, no weave. */
void grille(Ctx& c, Rect r, const var& gr) {
    const auto pattern = gr["pattern"].toString();
    struct Cloth {
        const char* name;
        juce::uint32 base;
    };
    static constexpr Cloth cloths[] = {{"silver", 0xFFA4AAAD}, {"basket", 0xFF262626}, {"oxblood", 0xFF5A2622}, {"wheat", 0xFFB9A574},
                                       {"diamond", 0xFF4A3528}, {"salt", 0xFF6A6A66},   {"black", 0xFF1E1E1E},   {"mesh", 0xFF1A1A1A}};
    const auto* cloth = std::find_if(std::begin(cloths), std::end(cloths), [&](const Cloth& x) { return pattern == x.name; });
    const auto base = colour(gr["colour"], Colour(cloth == std::end(cloths) ? cloths[6].base : cloth->base));
    const float corner = num(gr, "r", 2.0f);
    if (gr.hasProperty("piping")) {
        const float w = num(gr, "pw", 2.5f);
        c.g.setColour(colour(gr["piping"], Colours::white));
        c.g.drawRoundedRectangle(r.expanded(w * 0.5f), corner + w * 0.5f, c.line(w));
    }
    Path p;
    p.addRoundedRectangle(r, corner);
    c.g.setGradientFill(lit(base, r));
    c.g.fillPath(p);
    Graphics::ScopedSaveState state(c.g);
    c.g.reduceClipRegion(p);
    if (pattern == "plain")
        return;
    c.g.setColour((base.getPerceivedBrightness() > 0.4f ? Colours::black : Colours::white).withAlpha(0.06f));
    const float pitch = c.px * 2.0f;
    for (float y = r.getY() + pitch * 0.5f; y < r.getBottom(); y += pitch)
        c.g.fillRect(Rect(r.getX(), y, r.getWidth(), c.px));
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

/** A coloured panel or plate; `raised` ones (a Boss rubber pad, a switch plate) get the shared bevel. */
void panel(Ctx& c, const var& it) {
    const auto r = c.box(it["rect"]);
    const auto& notch = it["notch"];
    const auto path = notched(r, num(it, "r", 0.0f), notch.isArray() ? c.face.getX() + c.face.getWidth() * static_cast<float>(notch[0]) : 0.0f,
                              notch.isArray() ? static_cast<float>(notch[1]) : 0.0f);
    const auto fill = colour(it["fill"], c.body);
    if (it["raised"]) {
        dropShadow(c, r.reduced(r.getWidth() * 0.1f, r.getHeight() * 0.1f));
        raised(c, path, fill);
    } else {
        c.g.setGradientFill(lit(fill, r));
        c.g.fillPath(path);
    }
    if (it.hasProperty("line")) {
        c.g.setColour(colour(it["line"], Colours::grey));
        c.g.strokePath(path, PathStrokeType(c.line(num(it, "lw", 0.6f))));
    }
}

/** The Fuzz Face's rubber wedge: from `apex` out to the rim between two screen angles (degrees from three o'clock). */
void wedge(Ctx& c, const var& it) {
    const auto centre = c.face.getCentre();
    const float radius = c.face.getWidth() * num(it, "r", 0.46f);
    const float from = juce::degreesToRadians(num(it, "from", 0.0f) + 90.0f), to = juce::degreesToRadians(num(it, "to", 90.0f) + 90.0f);
    Path p;
    p.startNewSubPath(c.at(it["apex"]));
    p.lineTo(polar(centre, radius, from));
    p.addCentredArc(centre.x, centre.y, radius, radius, 0.0f, from, to);
    p.closeSubPath();
    c.g.setColour(colour(it["fill"], Colour(0xFF1A1A1A)));
    c.g.fillPath(p.createPathWithRoundedCorners(radius * 0.06f));
}

/** The colour of button `i` of `n`: `colours` splits the row into equal groups. */
Colour buttonColour(const var& it, int i, int n) {
    const auto& groups = it["colours"];
    return colour(groups.isArray() ? groups[i * groups.size() / n] : it["colour"], Colour(0xFF151515));
}

bool isBlackKey(int note) { return ((0b010101001010 >> (note % 12)) & 1) != 0; }

int whiteKeys(int from, int to) {
    int count = 0;
    for (int note = from; note < to; ++note)
        count += !isBlackKey(note);
    return count;
}

/** One key of a keyboard drawn in `r`; a white one in its full width, under its black neighbours. */
Rect keyBounds(Rect r, const var& it, int note) {
    const int low = it["low"], high = it["high"];
    const float w = r.getWidth() / static_cast<float>(whiteKeys(low, high + 1)), x = r.getX() + w * static_cast<float>(whiteKeys(low, note));
    return isBlackKey(note) ? Rect(x - w * 0.3f, r.getY(), w * 0.6f, r.getHeight() * 0.62f) : Rect(x, r.getY(), w, r.getHeight());
}

/** A keyboard from MIDI note `low` to `high`, both white. */
void keys(Ctx& c, const var& it) {
    const auto r = c.box(it["rect"]);
    const int low = it["low"], high = it["high"];
    const float w = r.getWidth() / static_cast<float>(whiteKeys(low, high + 1));
    c.g.setGradientFill(lit(Colour(0xFFEFECE2), r));
    c.g.fillRect(r);
    float x = r.getX();
    for (int note = low; note <= high; ++note) {
        if (isBlackKey(note)) {
            const auto key = keyBounds(r, it, note);
            c.g.setGradientFill(lit(Colour(0xFF1C1C1C), key));
            c.g.fillRect(key);
            continue;
        }
        const float top = note > low && isBlackKey(note - 1) ? r.getHeight() * 0.62f : 0.0f;
        if (note > low) {
            c.g.setColour(Colours::black.withAlpha(0.45f));
            c.g.fillRect(Rect(x - c.px * 0.4f, r.getY() + top, c.px * 0.8f, r.getHeight() - top));
        }
        x += w;
    }
    if (const int held = static_cast<int>(num(it, "held", -1.0f)); held >= low) {
        const auto key = keyBounds(r, it, held);
        c.g.setColour(Colour(0xFFFFB800).withAlpha(0.6f));
        c.g.fillRect(isBlackKey(held) ? key : key.withTrimmedTop(r.getHeight() * 0.62f));
    }
}

/** A row of `n` step buttons, each with its lamp, lit while "held". */
void steps(Ctx& c, const var& it) {
    const auto r = c.box(it["rect"]);
    const int n = static_cast<int>(num(it, "n", 1.0f));
    const float w = r.getWidth() / static_cast<float>(n);
    for (int i = 0; i < n; ++i) {
        const auto b = Rect(r.getX() + w * static_cast<float>(i), r.getY(), w, r.getHeight()).reduced(w * 0.1f, 0.0f);
        c.g.setGradientFill(lit(buttonColour(it, i, n), b));
        c.g.fillRoundedRectangle(b, w * 0.08f);
        lamp(c, {b.getCentreX(), b.getY() + w * 0.25f}, w * 0.16f, Colour(0xFFFF2A1C), num(it, "held", -1.0f) >= 0.0f);
    }
}

/** A pitch or modulation wheel seen edge-on in its slot. */
void wheel(Ctx& c, const var& it) {
    const auto slot = c.box(it["rect"]), rim = slot.reduced(slot.getWidth() * 0.14f);
    c.g.setColour(Colour(0xFF050505));
    c.g.fillRoundedRectangle(slot, slot.getWidth() * 0.15f);
    const auto tyre = colour(it["colour"], Colour(0xFF5A5A5A));
    ColourGradient round(Colour(0xFF161616), rim.getCentreX(), rim.getY(), Colour(0xFF161616), rim.getCentreX(), rim.getBottom(), false);
    round.addColour(0.45, tyre);
    c.g.setGradientFill(round);
    c.g.fillRect(rim);
    const float y = rim.getCentreY() - rim.getHeight() * 0.4f * num(it, "v", 0.0f);
    stroke(c, {rim.getX(), y}, {rim.getRight(), y}, rim.getWidth() * 0.12f, tyre.contrasting(0.7f));
}

/** Panel lettering, left out where it would be too small to read; `fill` breaks the frame it sits on. */
void text(Ctx& c, const var& it, Rect r, float squeeze = 1.0f) {
    if (r.getHeight() < c.readable * c.px)
        return;
    if (it.hasProperty("fill")) {
        c.g.setColour(colour(it["fill"], c.body));
        c.g.fillRect(r);
    }
    c.g.setFont(Fonts::semiBold(r.getHeight()).withHorizontalScale(squeeze));
    c.g.setColour(colour(it["colour"], Colours::white));
    c.g.drawText(it["s"].toString(), r, juce::Justification::centred, false);
}

/** A patch socket: a nut round the hole, and the plug while one is in it. */
void jack(Ctx& c, const var& it) {
    const auto at = c.at(it["at"]);
    const float d = num(it, "d", 12.0f);
    disc(c, at, d * 0.5f, Colour(0xFFB4B8BB));
    disc(c, at, d * 0.3f, Colour(0xFF0A0A0A));
    if (it["plugged"]) {
        disc(c, at, d * 0.42f, Colour(0xFF2C2D30));
        disc(c, at, d * 0.2f, Colour(0xFFD4D8DB));
    }
}

void item(Ctx& c, const var& it) {
    const auto type = it["t"].toString();
    if (type == "knob")
        knob(c, it);
    else if (type == "slider")
        slider(c, it);
    else if (type == "rect")
        panel(c, it);
    else if (type == "grille")
        grille(c, c.box(it["rect"]), it);
    else if (type == "vu")
        vu(c, c.box(it["rect"]), it);
    else if (type == "wedge")
        wedge(c, it);
    else if (type == "keys")
        keys(c, it);
    else if (type == "jack")
        jack(c, it);
    else if (type == "steps" || type == "pad")
        steps(c, it);
    else if (type == "wheel")
        wheel(c, it);
    else if (type == "text")
        text(c, it, c.box(it["rect"]));
    else if (type == "cone") {
        // A speaker seen through the grille cloth: just a shade darker.
        const auto at = c.at(it["at"]);
        const float d = num(it, "d", 300.0f);
        c.g.setColour(Colours::black.withAlpha(0.18f));
        c.g.fillEllipse(Rect(d, d).withCentre(at));
        c.g.fillEllipse(Rect(d * 0.3f, d * 0.3f).withCentre(at));
    } else if (type == "plug")
        plug(c, c.at(it["at"]), {num(it, "dx", -1.0f), num(it, "dy", 0.0f)}, num(it, "len", 24.0f));
    else if (type == "led" || type == "jewel")
        lamp(c, c.at(it["at"]), num(it, "d", 3.0f), colour(it["colour"], Colour(0xFFFF2A1C)), it.getProperty("lit", true));
    else if (type == "stomp") {
        const auto at = c.at(it["at"]);
        const float d = std::max(num(it, "d", 11.0f), c.least);
        dropShadow(c, Rect(d, d).withCentre(at));
        disc(c, at, d * 0.62f, Colour(0xFF9A9EA2));
        disc(c, at, d * 0.5f, Colour(0xFFDDE0E3));
    } else if (type == "toggle") {
        const auto at = c.at(it["at"]);
        const float d = std::max(num(it, "d", 7.0f), 0.8f * c.least);
        disc(c, at, d * 0.4f, Colour(0xFF9A9EA2));
        stroke(c, at, at.translated(0.0f, it["down"] ? d * 0.6f : -d * 0.6f), d * 0.24f, Colour(0xFFDDE0E3));
    } else if (type == "button" || type == "rocker") {
        const auto row = c.box(it["rect"]);
        const int n = static_cast<int>(num(it, "n", 1.0f));
        const float pitch = row.getWidth() / static_cast<float>(n);
        for (int i = 0; i < n; ++i) {
            const auto r = row.withWidth(n > 1 ? pitch * 0.94f : pitch).translated(pitch * static_cast<float>(i), 0.0f);
            const auto fill = buttonColour(it, i, n);
            c.g.setGradientFill(lit(static_cast<int>(num(it, "pressed", -1.0f)) == i ? fill.brighter(0.8f) : fill, r));
            c.g.fillRoundedRectangle(r, std::min(r.getWidth(), r.getHeight()) * 0.2f);
        }
        if (it.hasProperty("on")) {
            // The half pressed in lies in the shade: the right or upper one when on.
            const bool across = row.getWidth() > row.getHeight(), on = it["on"];
            c.g.setColour(Colours::black.withAlpha(0.35f));
            c.g.fillRect(across ? row.withWidth(row.getWidth() / 2).translated(on ? row.getWidth() / 2 : 0.0f, 0.0f)
                                : row.withHeight(row.getHeight() / 2).translated(0.0f, on ? 0.0f : row.getHeight() / 2));
        }
    } else if (type == "lines") {
        const auto r = c.box(it["rect"]);
        const int n = static_cast<int>(num(it, "n", 5.0f));
        for (int i = 0; i < n; ++i) {
            const float y = r.getY() + r.getHeight() * static_cast<float>(i) / static_cast<float>(std::max(1, n - 1));
            stroke(c, {r.getX(), y}, {r.getRight(), y}, num(it, "lw", 0.3f), colour(it["colour"], Colours::lightgrey));
        }
    }
}

// --- enclosures ---------------------------------------------------------------------------------------------

Pt sizeOf(const juce::String& form, const var& look) {
    static const std::map<juce::String, Pt> sizes{
        {"mini", {39, 94}},         {"small", {60, 112}},  {"medium", {67, 122}},     {"boss", {73, 129}},         {"wide", {120, 150}}, {"bb", {94, 119}},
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
bool isPedal(const juce::String& form) { return !isAmp(form) && form != "rack" && form != "module500" && form != "strip" && form != "synth" && form != "wah"; }

/** A wah or volume pedal from the side: base, and the treadle tilted up at the toe. */
struct Wah {
    Rect base;
    Path treadle;
    explicit Wah(Pt size) : base(0.0f, size.y * 0.56f, size.x, size.y * 0.4f) {
        const Pt heel(size.x * 0.1f, size.y * 0.55f);
        treadle.addRoundedRectangle(heel.x - size.x * 0.08f, heel.y - size.y * 0.17f, size.x * 0.97f, size.y * 0.17f, size.y * 0.05f);
        treadle.applyTransform(AffineTransform::rotation(juce::degreesToRadians(-7.0f), heel.x, heel.y));
    }
};

Path silhouette(const juce::String& form, Pt size, float depth, float handle) {
    Path p;
    if (form == "round")
        p.addEllipse(0, 0, size.x, size.y + depth);
    else if (form == "wah") {
        const Wah wah(size);
        p.addRoundedRectangle(wah.base, size.y * 0.05f);
        p.addPath(wah.treadle);
    } else
        p.addRoundedRectangle(0, 0, size.x, size.y + depth, std::min(size.x, size.y) * 0.05f);
    if (handle > 0.0f)
        p.addRoundedRectangle(size.x * 0.39f, -handle, size.x * 0.22f, handle + 2.0f, handle * 0.4f);
    return p;
}

void enclosure(Ctx& c, const juce::String& form, Pt size, float depth, float handle) {
    const auto& look = c.look;
    const float w = size.x, h = size.y;
    if (isPedal(form)) {
        const float corner = form == "round" ? 0.0f : std::min(w, h) * 0.07f;
        const auto shape = [&](Rect r) {
            Path p;
            form == "round" ? p.addEllipse(r) : p.addRoundedRectangle(r, corner);
            return p;
        };
        c.g.setColour(c.body.darker(0.6f));
        c.g.fillPath(shape({0, depth, w, h}));
        if (form == "boss") {
            const float split = h * num(look, "split", 0.34f), inset = num(look, "topInset", 4.4f);
            raised(c, shape({inset, 0, w - 2 * inset, split + corner}), colour(look["top"], c.body));
            raised(c, shape({0, split, w, h - split}), c.body);
        } else {
            raised(c, shape({0, 0, w, h}), c.body);
        }
        return;
    }
    if (form == "wah") {
        const Wah wah(size);
        raised(c, wah.treadle, c.body.brighter(0.1f));
        Path base;
        base.addRoundedRectangle(wah.base, h * 0.05f);
        raised(c, base, c.body);
        return;
    }
    if (isAmp(form)) {
        if (handle > 0.0f) {
            Path strap;
            strap.addRoundedRectangle(w * 0.39f, -handle, w * 0.22f, handle + 2.0f, handle * 0.4f);
            raised(c, strap, Colour(0xFF1A1A1A));
        }
        Path cab;
        cab.addRoundedRectangle(0, 0, w, h, std::min(w, h) * 0.03f);
        raised(c, cab, colour(look["tolex"], Colour(0xFF1A1A1A)));
        return;
    }
    Path plate;
    plate.addRoundedRectangle(0, 0, w, h, std::min(w, h) * 0.02f);
    raised(c, plate, c.body);
    if (form == "rack")
        for (const float x : {19.0f, w - 19.0f})
            stroke(c, {x, 0.0f}, {x, h}, c.px, Colours::black.withAlpha(0.2f));
}

void render(Graphics& g, Rect area, const var& look) {
    const auto form = look["form"].toString();
    const auto size = sizeOf(form, look);
    const float depth = isPedal(form) ? std::max(size.x, size.y) * 0.035f : 0.0f;
    const float handle = isAmp(form) && look["handle"] ? size.y * 0.04f + 6.0f : 0.0f;
    const auto& pad = look["pad"];
    const auto extra = [&](int i) { return pad.isArray() ? static_cast<float>(pad[i]) : 0.0f; };
    const Rect extent(-extra(0), -handle - extra(1), size.x + extra(0) + extra(2), size.y + handle + depth + extra(1) + extra(3));

    // Every picture covers about the same share of the card, so a rack strip and a pedal read as the same size.
    const auto room = area.reduced(area.getWidth() * 0.04f, area.getHeight() * 0.07f);
    const float fit = std::min(room.getWidth() / extent.getWidth(), room.getHeight() / extent.getHeight());
    const float k = std::min(fit, std::sqrt(0.6f * room.getWidth() * room.getHeight() / (extent.getWidth() * extent.getHeight())));
    const auto toPixels = AffineTransform::translation(-extent.getCentreX(), -extent.getCentreY())
                              .scaled(k)
                              .translated(room.getCentreX(), room.getCentreY() - area.getHeight() * 0.02f);
    const int blur = std::max(2, juce::roundToInt(area.getHeight() * 0.05f));
    auto shadow = silhouette(form, size, depth, handle);
    shadow.applyTransform(toPixels);
    juce::DropShadow(Colours::black.withAlpha(0.55f), blur, {0, juce::roundToInt(blur * 0.5f)}).drawForPath(g, shadow);

    g.addTransform(toPixels);
    // Controls grow to about a tenth of the card, but never into their neighbours.
    float least = area.getHeight() * 0.09f / k;
    if (const auto* items = look["items"].getArray())
        for (const auto& a : *items)
            for (const auto& b : *items)
                if (&a != &b && a["at"].isArray() && b["at"].isArray() && a["t"] != "led" && b["t"] != "led")
                    least = std::min(least, 0.9f * Pt(size.x * static_cast<float>(a["at"][0]), size.y * static_cast<float>(a["at"][1]))
                                                       .getDistanceFrom({size.x * static_cast<float>(b["at"][0]), size.y * static_cast<float>(b["at"][1])}));
    // A synth's knobs have their true size once there is room to read the lettering between them.
    if (form == "synth" && k > 1.2f)
        least = 0.0f;
    Ctx c{g, look, {0, 0, size.x, size.y}, 1.0f / k, std::max(1.0f, area.getHeight() * 0.012f) / k, least, colour(look["body"], Colour(0xFF888888))};
    enclosure(c, form, size, depth, handle);
    if (const auto* items = look["items"].getArray())
        for (const auto& it : *items)
            item(c, it);
}

// --- a panel to play ----------------------------------------------------------------------------------------

/** The face drawn across `area`: up to 1.4 times as wide or as tall as the device, so the lettering gets the free room. */
Pt panelSize(Rect area, const var& look) {
    const auto size = sizeOf(look["form"].toString(), look);
    const float k = std::min(area.getWidth() / size.x, area.getHeight() / size.y);
    return {std::min(area.getWidth() / k, 1.4f * size.x), std::min(area.getHeight() / k, 1.4f * size.y)};
}

AffineTransform panelFit(Rect area, Pt size) {
    const float k = std::min(area.getWidth() / size.x, area.getHeight() / size.y);
    return AffineTransform::scale(k).translated(area.getCentreX() - k * size.x / 2, area.getCentreY() - k * size.y / 2);
}

/** What an item covers, in millimetres; the whole face where its type does not tell. */
Rect coverage(const var& look, Pt size, const var& it) {
    const auto type = it["t"].toString();
    if (const auto& r = it["rect"]; r.isArray())
        return {size.x * static_cast<float>(r[0]), size.y * static_cast<float>(r[1]), size.x * static_cast<float>(r[2]), size.y * static_cast<float>(r[3])};
    float w = 0.0f, h = 0.0f;
    if (type == "knob")
        w = h = knobDiameter(look, it);
    else if (type == "slider") {
        w = num(it, "w", 5.0f) + 2.0f, h = sliderLength(look, size, it);
        if (it["horizontal"])
            std::swap(w, h);
    } else if (type == "led" || type == "jewel")
        w = h = 2.4f * num(it, "d", 3.0f);
    else if (type == "toggle" || type == "stomp" || type == "jack")
        w = h = 1.4f * num(it, "d", type == "toggle" ? 7.0f : type == "jack" ? 12.0f : 11.0f);
    else
        return {size.x, size.y};
    const auto& at = it["at"];
    return Rect(w, h).withCentre({size.x * static_cast<float>(at[0]), size.y * static_cast<float>(at[1])});
}

/** Lettering lower than `line` grows to it, into the room its neighbours leave: a line up where its row is too tight and
    nothing is in the way, else squeezed, then shrunk. Gives each small label its place in `covered` and returns how far
    it is squeezed. */
std::vector<float> fitLettering(const juce::Array<var>& items, std::vector<Rect>& covered, float line) {
    const auto count = covered.size();
    std::vector<float> widths(count), squeezes(count, 1.0f);  // as wide as the grown text; 0 for anything else
    std::vector<juce::String> types;
    for (size_t i = 0; i < count; ++i) {
        const auto& it = items.getReference(static_cast<int>(i));
        types.push_back(it["t"].toString());
        if (types[i] == "text")
            widths[i] = juce::GlyphArrangement::getStringWidth(Fonts::semiBold(std::max(line, covered[i].getHeight())), it["s"].toString());
    }
    const auto small = [&](size_t i) { return widths[i] > 0.0f && covered[i].getHeight() < line; };
    const auto inRow = [&](size_t a, size_t b) { return covered[a].getY() < covered[b].getBottom() && covered[b].getY() < covered[a].getBottom(); };
    const auto apart = [&](size_t a, size_t b) { return std::abs(covered[a].getCentreX() - covered[b].getCentreX()); };
    const auto lower = [&](size_t a, size_t b) { return std::abs(covered[a].getCentreY() - covered[b].getCentreY()); };
    // As the layout prints them: its boxes may be far wider than their text.
    const auto printed = [&](size_t i) { return std::min(covered[i].getWidth(), widths[i] * std::min(1.0f, covered[i].getHeight() / line)); };
    const auto stacked = [&](size_t a, size_t b) {
        return widths[b] > 0.0f && !inRow(a, b) && apart(a, b) < 0.5f * (printed(a) + printed(b));
    };
    for (size_t i = 0; i < count; ++i) {
        if (!small(i))
            continue;
        const auto above = Rect(widths[i], line).withCentre(covered[i].getCentre().translated(0.0f, -0.8f * line));
        bool tight = false, free = true;
        for (size_t j = 0; j < count; ++j) {
            const bool leavesPlate = types[j] == "rect" && covered[j].contains(covered[i]) && covered[j].getY() > above.getCentreY();
            tight = tight || (j < i && widths[j] > 0.0f && inRow(i, j) && apart(i, j) < 0.35f * (widths[i] + widths[j]));
            free = free && !leavesPlate && !(stacked(i, j) && lower(i, j) < line)
                   && (types[j] == "text" || types[j] == "rect" || types[j] == "lines" || !covered[j].intersects(above));
        }
        if (tight && free)
            covered[i].translate(0.0f, -0.8f * line);
    }
    auto grown = covered;
    for (size_t i = 0; i < count; ++i) {
        if (!small(i))
            continue;
        const auto own = covered[i];
        const float gap = 0.25f * line;
        float wide = 1.0f, tall = 1.0f;
        for (size_t j = 0; j < count; ++j) {
            if (j == i || types[j] == "led")
                continue;
            if (stacked(i, j))
                tall = std::min(tall, lower(i, j) / (0.7f * line));
            else if (widths[j] > 0.0f && (inRow(i, j) || lower(i, j) < 0.6f * line))
                wide = std::min(wide, apart(i, j) / (0.5f * (widths[i] + widths[j]) + gap));
            else if (types[j] != "text" && inRow(i, j)) {
                // The edge of the plate it is printed on, or of the control beside it.
                const float half = std::abs(std::min(own.getCentreX() - covered[j].getX(), covered[j].getRight() - own.getCentreX()));
                if (half >= own.getWidth() / 2)
                    wide = std::min(wide, 2.0f * half / (widths[i] + gap));
            }
        }
        squeezes[i] = juce::jlimit(0.75f, 1.0f, wide / tall);
        const float height = std::max(own.getHeight(), line * std::min(tall, wide / squeezes[i]));
        grown[i] = Rect(widths[i] * squeezes[i] * height / line + 0.1f * line, height).withCentre(own.getCentre());
    }
    covered = std::move(grown);
    return squeezes;
}

// --- devices without a look yet ------------------------------------------------------------------------------

juce::File factoryFile(const juce::String& name) {
    for (const auto* folder : {"amps", "pedals_fx", "studio", "synths"})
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

/** A plain look made up from the folder, or for a user circuit the kind it plays as, and the knob count. */
var guessedLook(const juce::String& name, bool amp) {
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
    if (folder == "amps" || (folder.isEmpty() && amp)) {
        look->setProperty("form", "head");
        look->setProperty("handle", true);
        items.add(juce::JSON::parse(R"({"t":"grille","rect":[0.03,0.06,0.94,0.62],"pattern":"black"})"));
        items.add(juce::JSON::parse(R"({"t":"rect","rect":[0.03,0.71,0.94,0.24],"fill":"#2A2A2A"})"));
        row(0.83f, R"("d":20)");
    } else if (folder == "studio" || folder == "synths") {
        look->setProperty("form", "rack");
        look->setProperty("u", 2);
        look->setProperty("body", "#5B6168");
        row(0.5f, R"("d":22,"style":"alu")");
    } else {
        look->setProperty("form", "medium");
        row(0.18f, knobs > 3 ? R"("d":"s")" : R"("d":"m")");
        items.add(juce::JSON::parse(R"({"t":"stomp","at":[0.5,0.78],"d":11})"));
    }
    look->setProperty("items", items);
    return var(look);
}

/** The device's own look; one named without its channel suffix borrows the first channel's. */
var deviceLook(const juce::String& name) {
    const auto* all = looks().getDynamicObject();
    if (name.isEmpty() || all == nullptr)
        return {};
    if (const auto& own = all->getProperty(juce::Identifier(name)); own.isObject())
        return own;
    for (const auto& entry : all->getProperties())
        if (entry.name.toString().startsWith(name + " - "))
            return entry.value;
    return {};
}

/** The cabinet or reverb look for a name like "Cabinet: Marshall Greenback": the entry of that kind whose
    match words say most about the name, else the kind's entry without match words. */
var outputLook(const juce::String& name) {
    const auto kind = name.upToFirstOccurrenceOf(": ", true, false);
    const auto* all = looks().getDynamicObject();
    if (kind == name || all == nullptr)
        return {};
    var best, fallback;
    int longest = 0;
    for (const auto& entry : all->getProperties())
        if (entry.name.toString().startsWith(kind)) {
            if (const auto* words = entry.value["match"].getArray(); words == nullptr || words->isEmpty())
                fallback = entry.value;
            else
                for (const auto& word : *words)
                    if (name.containsIgnoreCase(word.toString()) && word.toString().length() > longest)
                        longest = word.toString().length(), best = entry.value;
        }
    return best.isObject() ? best : fallback;
}

}  // namespace

void draw(Graphics& g, Rect area, const juce::String& deviceName, bool amp) {
    struct Key {
        juce::String name;
        int w, h;
        bool amp;
        bool operator<(const Key& other) const { return std::tie(w, h, name, amp) < std::tie(other.w, other.h, other.name, other.amp); }
    };
    static std::map<Key, juce::Image> cache;
    const float scale = g.getInternalContext().getPhysicalPixelScaleFactor();
    const Key key{deviceName, juce::roundToInt(area.getWidth() * scale), juce::roundToInt(area.getHeight() * scale), amp};
    if (key.w <= 0 || key.h <= 0)
        return;
    auto found = cache.find(key);
    if (found == cache.end()) {
        // Window resizes keep adding sizes; starting over now and then is cheaper than tracking use.
        if (cache.size() > 600)
            cache.clear();
        juce::Image image(juce::Image::ARGB, key.w, key.h, true);
        Graphics canvas(image);
        auto look = deviceLook(deviceName);
        if (!look.isObject())
            look = outputLook(deviceName);
        render(canvas, {static_cast<float>(key.w), static_cast<float>(key.h)}, look.isObject() ? look : guessedLook(deviceName, amp));
        found = cache.emplace(key, image).first;
    }
    g.drawImage(found->second, area);
}

var playableLook(const juce::String& deviceName) {
    const auto look = deviceLook(deviceName);
    const auto* items = look["items"].getArray();
    const bool playable = items != nullptr && std::any_of(items->begin(), items->end(), [](const var& it) {
        return it["control"].isString() || it["control"].isArray();
    });
    return playable ? look.clone() : var();
}

bool runsBack(const var& look, const var& it, const juce::StringArray& options) {
    const auto type = it["t"].toString();
    if (type != "slider" && type != "rocker" && type != "toggle")
        return false;
    const auto size = sizeOf(look["form"].toString(), look);
    const auto own = coverage(look, size, it);
    float sense = 0.0f;
    for (int i = 0; i < options.size(); ++i) {
        float nearest = 20.0f, along = 0.0f;
        for (const auto& other : *look["items"].getArray())
            if (const auto label = other["s"].toString(); label.isNotEmpty() && options[i].startsWithIgnoreCase(label)) {
                const auto offset = coverage(look, size, other).getCentre() - own.getCentre();
                if (const float distance = offset.getDistanceFromOrigin(); distance < nearest)
                    nearest = distance, along = own.getWidth() > own.getHeight() ? offset.x : -offset.y;
            }
        sense += along * (static_cast<float>(i) - 0.5f * static_cast<float>(options.size() - 1));
    }
    return it["flip"] || sense < 0.0f;
}

void drawPanel(Graphics& g, Rect area, const var& look) {
    const auto* items = look["items"].getArray();
    if (items == nullptr || area.isEmpty())
        return;
    const auto form = look["form"].toString();
    const auto size = panelSize(area, look);
    const auto toPixels = panelFit(area, size);
    const float k = toPixels.mat00;
    const Graphics::ScopedSaveState state(g);
    g.addTransform(toPixels);
    Ctx c{g, look, {0, 0, size.x, size.y}, 1.0f / k, std::max(1.0f, area.getHeight() * 0.012f) / k, 0.0f, colour(look["body"], Colour(0xFF888888)), 3.0f};
    enclosure(c, form, size, 0.0f, 0.0f);
    const auto clip = g.getClipBounds().toFloat();
    std::vector<Rect> places;
    for (const auto& it : *items)
        places.push_back(coverage(look, size, it));
    const auto squeezes = fitLettering(*items, places, 13.5f / k);
    for (size_t i = 0; i < places.size(); ++i) {
        const auto& it = items->getReference(static_cast<int>(i));
        const auto covered = places[i];
        if (!covered.expanded(2.0f + 0.5f * std::min(covered.getWidth(), covered.getHeight())).intersects(clip))
            continue;
        if (it["t"] == "text") {
            text(c, it, covered, squeezes[i]);
            continue;
        }
        if (!it["idle"]) {
            item(c, it);
            continue;
        }
        const Graphics::ScopedSaveState faint(g);
        g.reduceClipRegion(covered.getSmallestIntegerContainer());
        g.beginTransparencyLayer(0.35f);
        item(c, it);
        g.endTransparencyLayer();
    }
}

Rect itemBounds(Rect area, const var& look, const var& item) {
    const auto size = panelSize(area, look);
    return coverage(look, size, item).transformedBy(panelFit(area, size));
}

int keyAt(Rect keys, const var& item, Pt at) {
    for (const bool black : {true, false})
        for (int note = item["low"]; note <= static_cast<int>(item["high"]); ++note)
            if (isBlackKey(note) == black && keyBounds(keys, item, note).contains(at))
                return note;
    return -1;
}

bool isDsp(const juce::String& deviceName) { return deviceName.contains(" (DSP)"); }

juce::String shownName(const juce::String& deviceName) { return deviceName.replace(" (DSP)", ""); }

static juce::Font tagFont(const juce::Font& font) { return Fonts::bold(std::max(8.0f, font.getHeight() * 0.6f)); }

float dspTagWidth(const juce::Font& font, const juce::String& text) { return juce::GlyphArrangement::getStringWidth(tagFont(font), text) + 8.0f; }

void drawDspTag(Graphics& g, float x, float centreY, const juce::Font& font, const juce::String& text, Colour fill) {
    const Graphics::ScopedSaveState state(g);
    const auto small = tagFont(font);
    const Rect tag{x, centreY - small.getHeight() * 0.6f, dspTagWidth(font, text), small.getHeight() * 1.2f};
    g.setColour(fill);
    g.fillRoundedRectangle(tag, 3.0f);
    g.setColour(Colour(0xFFE6F8FC));
    g.setFont(small);
    g.drawText(text, tag, juce::Justification::centred);
}

void drawName(Graphics& g, const juce::String& deviceName, Rect area, float size, int maxLines, juce::Justification justification) {
    const bool dsp = isDsp(deviceName);
    auto words = juce::StringArray::fromTokens(shownName(deviceName), " ", "");
    words.removeEmptyStrings();
    juce::StringArray lines;
    auto font = Fonts::semiBold(size);
    // The tag stays beside the last word.
    const auto width = [&](const juce::String& line, bool last) {
        return juce::GlyphArrangement::getStringWidth(font, line) + (dsp && last ? 4.0f + dspTagWidth(font) : 0.0f);
    };
    for (;; size -= 0.5f) {
        font = Fonts::semiBold(size);
        lines.clear();
        for (int i = 0; i < words.size(); ++i)
            if (!lines.isEmpty() && width(lines[lines.size() - 1] + " " + words[i], i == words.size() - 1) <= area.getWidth())
                lines.set(lines.size() - 1, lines[lines.size() - 1] + " " + words[i]);
            else
                lines.add(words[i]);
        bool fits = lines.size() <= maxLines;
        for (int i = 0; i < lines.size(); ++i)
            fits = fits && width(lines[i], i == lines.size() - 1) <= area.getWidth();
        if (fits || size <= 9.0f)
            break;
    }
    g.setFont(font);
    const int shown = std::min(maxLines, lines.size());
    area = justification.appliedToRectangle(Rect(area.getWidth(), static_cast<float>(shown) * font.getHeight()), area);
    for (int i = 0; i < shown; ++i) {
        const auto text = i == shown - 1 ? lines.joinIntoString(" ", i) : lines[i];
        auto line = area.removeFromTop(font.getHeight());
        if (!dsp || i < shown - 1) {
            g.drawText(text, line, justification, true);
            continue;
        }
        const float tag = 4.0f + dspTagWidth(font);
        const auto box = justification.appliedToRectangle(Rect(std::min(line.getWidth(), width(text, true)), line.getHeight()), line);
        g.drawText(text, box.withTrimmedRight(tag), juce::Justification::centredLeft, true);
        drawDspTag(g, box.getRight() - tag + 4.0f, box.getCentreY(), font);
    }
}

}  // namespace livewdf::editor::DevicePicture

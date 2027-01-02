#pragma once

// Where everything of a look lies in a view: place() once per device and size, pose() on any change of a value.

#include "Look.h"

#include <span>

namespace livewdf::view {

struct ControlInfo {
    std::string name;                // the sheet's label, or an @global
    std::vector<std::string> steps{};  // empty: continuous
    double rest = 0;                 // where a reset puts it, 0..1
    bool springs = false, log = false;
    std::vector<Point> law{};  // position -> reading, for the printed scale
    std::string unit{};
};

/// What a control reads at a position, with its unit; and where it stands for what was typed: a step's name, or a number, "1.5k" too.
std::string readingOf(const ControlInfo& control, double position);
std::optional<double> positionOf(const ControlInfo& control, std::string typed);

/// A cord from an output to an input, both as indices in Look::items.
struct Patch {
    int out, in;
    bool operator==(const Patch&) const = default;
};

struct State {
    std::vector<double> position;  // 0..1, as the ControlInfo list
    std::vector<bool> idle;        // does nothing in this setting; may be left empty
    std::map<std::string, double> meters;  // dB
    std::vector<int> notes;
    std::vector<Patch> cords;  // the last one plugged lies on top
    std::string display;
    bool powered = true;
    int hovered = -1, pressed = -1;  // indices in Layout::hits
};

struct Placed {
    struct Setting {
        int control;
        double position;
        bool operator==(const Setting&) const = default;
    };
    Kind kind = Kind::Unsupported;
    int item = -1, control = -1;  // -1: a generated legend, nothing to control
    Rect box;                     // mm
    double turn = 0;              // degrees clockwise from upright; 0..1 for a slider, wheel or lever
    double goal = 0;              // where a meter's needle is on its way to
    int step = 0;                 // the segment pressed in a row, the note of a key
    bool lit = false, dim = false, hovered = false, pressed = false;
    bool onPart = false;        // lettering on a button, so drawn with the parts
    std::vector<int> linked{};    // controls that move along with `control`
    std::vector<Setting> sets{};  // what a button that picks a position stands for
    std::string text{};
    FontRole role = FontRole::Value;
    double height = 0, narrowed = 1;
    Colour ink{};
    bool operator==(const Placed&) const = default;
};

enum class Cursor { Hand, Vertical, Horizontal };
struct Hit {
    int placed, part, control;  // part: a row's segment, a keyboard's note
    bool round;
    Rect box;  // mm
    Cursor cursor;
};

struct Layout {
    Affine toView{};  // from mm
    Rect extent{};   // what of the unit shows, mm
    double px = 1;  // a view pixel in mm
    std::vector<Placed> items{};
    std::vector<Hit> hits{};
    std::vector<std::string> crowded{};  // names that found no room to be `readable`
    std::string key{}; // names the cached still layers; new when they change
};

/// The least height, in view pixels, of a font that can be read.
inline constexpr double readable = 9;
/// Pixels round the unit in its view.
inline constexpr double margin = 8;

enum class Crop { Whole, Panel };  // Panel: of an amplifier only the strip its controls are on

/// What of the unit shows, mm.
Rect extentOf(const Look& look, Crop crop);
/// The size a view of the look wants to have.
Size naturalSize(const Look& look, Crop crop);
/// The smallest view, of the natural shape, from which on every name is readable: below it an app scrolls or zooms. Names that find no
/// room even 3000 pixels wide don't count.
Size readableSize(const Look& look, std::span<const ControlInfo> controls, const TextMeasure& measure, Crop crop, double tightest = 1);
Layout place(const Look& look, std::span<const ControlInfo> controls, Size view, const TextMeasure& measure, Crop crop);
/// Moves everything to `state` and returns what to repaint, in view pixels. Needles only get their goal: tick() moves them.
std::vector<Rect> pose(Layout& layout, const Look& look, const State& state);
/// Moves the needles on and returns what to repaint; nothing once they all rest. The app owns the timer.
std::vector<Rect> tick(Layout& layout, const Look& look, double seconds);
/// The topmost hit under a point of the view, or -1.
int hitAt(const Layout& layout, Point point);
/// A slider's cap at `turn`, in mm.
Rect sliderCap(const Item& slider, double turn);

/// A lead hanging between two sockets, its middle sagging by its length: straight out of each plug, a curve between.
struct Cord {
    Point out, from, c1, c2, to, in;
    Point middle() const { return (from + c1 * 3 + c2 * 3 + to) * 0.125; }
};
Cord cordBetween(Point out, Point in, double socket);

}  // namespace livewdf::view

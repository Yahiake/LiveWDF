#pragma once

// A whole chain as it stands in a room: the pedals flat on a board in front, amplifiers and racks behind, and the cables from one to the
// next. Each of the two lanes scrolls sideways on its own; nothing is made smaller than it can be read unless its lane is too low.

#include "Look.h"

namespace livewdf::view {

enum class RigKind { Pedal, Head, Cab, Rack, Other };

/// Where a cable goes in or out: a side of the unit, and how far down it.
struct Jack {
    bool right = false;
    double down = 0.5;
};
struct Jacks {
    Jack in, out;
};

struct RigUnit {
    RigKind kind = RigKind::Other;
    Size face;   // mm
    Size least;  // pixels, the smallest it can be read at
    Jacks jacks;
};

RigKind rigKindOf(const Look& look);
/// By the kind of unit; an amplifier's input on the side its own input jack is nearer to.
Jacks jacksOf(const Look& look, RigKind kind);
/// Of units that have them elsewhere, by look id: {"<id>": {"in": [x, y], "out": [x, y]}}, in shares of the face.
std::map<std::string, Jacks> loadJacks(const std::string& json);

struct RigScene {
    struct Lane {
        Rect area;
        double extent = 0;  // the width of all that stands in it
        double scroll = 0;
        double furthest() const { return extent > area.w ? extent - area.w : 0; }
        std::vector<Rect> stands{};  // racks, or the board
    };
    struct Unit {
        Rect face;   // where it would be if its lane were high enough
        Rect shown;  // less what the board in front hides of a cabinet
        bool onBoard;
    };
    struct Cable {
        std::vector<Point> run;
        bool from = true, to = true;  // whether there is a plug at either end
    };
    Lane back, board;
    std::vector<Unit> units;   // as the chain
    std::vector<Cable> cables;  // the first comes from the guitar
};

/// Everything in view pixels; the scrolls are kept within what there is to scroll.
RigScene placeRig(const std::vector<RigUnit>& chain, Size view, double scrollBack = 0, double scrollBoard = 0);
/// All but the units: the room, the board, the cables, and a rim round the selected unit.
void draw(Painter& painter, const RigScene& scene, int selected);

}  // namespace livewdf::view

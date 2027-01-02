#pragma once

// What the hand does on a device, turned into edits and notes. The app feeds it every event and carries the actions out;
// menus, text entry, tooltips and cursors are its own, and so are the computer keys and how a cord swings in the hand.

#include "Layout.h"

namespace livewdf::view {

struct Event {
    enum class Type { Press, Move, Release, DoubleClick, Leave, Cancel, Scroll, Tick };
    Type type;
    Point at{};  // view pixels
    /// Shift is `fine`, Alt is `reset`, Ctrl is both: it turns finely, and resets when let go without having moved.
    bool fine = false, reset = false;
    bool secondary = false;  // the button that opens a menu
    double amount = 0;       // notches of a scroll, seconds of a tick
};

struct Action {
    enum class Type { Started, Edited, Finished, NoteOn, NoteOff, Menu, Hover, Plugged, Unplugged };
    Type type;
    int target = -1;      // a control, none when cords move; the note of NoteOn and NoteOff, the index in Layout::hits of a Hover
    double position = 0;  // 0..1
    Point at{};           // where the menu opens, view pixels
    Patch cord{-1, -1};   // of Plugged and Unplugged
};

/// The device as it stands at an event.
struct Scene {
    const Layout& layout;
    const Look& look;
    std::span<const ControlInfo> controls;
    const State& state;
};

/// Every edit lies between a Started and a Finished. Send a Cancel before the device under the hand is replaced.
class Gestures {
public:
    std::vector<Action> handle(const Event& event, const Scene& scene);

    /// A cord in the hand: one end, an index in Look::items, is plugged, and the other follows the pointer.
    struct Lead {
        int plugged;
        std::optional<Patch> pulled;  // the cord it was until now
    };
    const std::optional<Lead>& lead() const { return lead_; }
    /// Whether a run of the mouse wheel is open, which only a Tick closes.
    bool scrolling() const { return held_ && held_->scrolled; }

private:
    struct Held {
        Hit hit;
        double turn, sent;  // as drawn and not yet rounded to a step; the position last edited to
        Point at;
        bool resets = false, scrolled = false;
        double still = 0;  // seconds since the last notch
    };
    struct Turn;

    std::optional<Held> held_;
    std::optional<Lead> lead_;
    bool playing_ = false;  // gliding over the keys, perhaps between two
    int note_ = -1, hovered_ = -1;
};

}  // namespace livewdf::view

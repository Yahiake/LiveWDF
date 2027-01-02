#include "Gestures.h"

#include <algorithm>
#include <cmath>
#include <ranges>
#include <utility>

namespace livewdf::view {
namespace {

constexpr double fullTravel = 200, fineTravel = 2000;  // pixels
constexpr double notch = 0.01, fineNotch = 0.001;
constexpr double scrollEnds = 0.5;  // seconds without a notch

}  // namespace

/// One event being handled.
struct Gestures::Turn {
    Gestures& hand;
    const Event& event;
    const Scene& scene;
    std::vector<Action> actions{};

    const Placed& placed(const Hit& hit) const { return scene.layout.items[std::size_t(hit.placed)]; }
    const Item& item(const Hit& hit) const { return scene.look.items[std::size_t(placed(hit).item)]; }
    const ControlInfo& control(const Hit& hit) const { return scene.controls[std::size_t(hit.control)]; }
    double position(const Hit& hit) const { return scene.state.position[std::size_t(hit.control)]; }
    /// A control without named steps is on or off to a switch.
    int throws(const Hit& hit) const { return std::max(2, int(control(hit).steps.size())); }
    /// Its own inverse: from a position to how far the part is turned, and back.
    double turned(const Hit& hit, double position) const { return item(hit).reversed ? 1 - position : position; }

    bool dragged(const Hit& hit) const {
        const Kind kind = placed(hit).kind;
        return hit.control >= 0 && (kind == Kind::Knob || kind == Kind::Wheel || (kind == Kind::Slider && control(hit).steps.size() != 2));
    }
    bool slideSwitch(const Hit& hit) const { return placed(hit).kind == Kind::Slider && control(hit).steps.size() > 2; }
    bool clicked(const Hit& hit) const {
        const Kind kind = placed(hit).kind;
        return hit.control >= 0 && !dragged(hit) && kind != Kind::Lamp && kind != Kind::Meter;
    }
    bool sounds(const Hit& hit) const { return placed(hit).kind == Kind::Key || item(hit).key >= 0; }

    const Hit* under() const {
        const int hit = hitAt(scene.layout, event.at);
        return hit < 0 ? nullptr : &scene.layout.hits[std::size_t(hit)];
    }

    void add(Action::Type type, int target = -1, double position = 0) { actions.push_back({type, target, position, event.at}); }

    void edit(const Hit& hit, double position) {
        add(Action::Type::Edited, hit.control, position);
        for (const int linked : placed(hit).linked)
            add(Action::Type::Edited, linked, position);
    }

    void editHeld(double position) {
        if (const std::size_t steps = control(hand.held_->hit).steps.size())
            position = std::round(position * double(steps - 1)) / double(std::max<std::size_t>(steps - 1, 1));
        if (position != hand.held_->sent)
            edit(hand.held_->hit, hand.held_->sent = position);
    }

    void hold(const Hit& hit) {
        hand.held_ = Held{.hit = hit, .turn = turned(hit, position(hit)), .sent = position(hit), .at = event.at};
        add(Action::Type::Started, hit.control);
    }

    void turnHeld(double by) {
        Held& held = *hand.held_;
        held.turn = std::clamp(held.turn + by, 0., 1.);
        editHeld(turned(held.hit, held.turn));
    }

    /// Each step has an equal share of the length.
    void slide() {
        const Hit& hit = hand.held_->hit;
        const Point at = scene.layout.toView.inverse().map(event.at);
        const Rect& box = placed(hit).box;
        const double along = item(hit).horizontal ? (at.x - box.x) / box.w : 1 - (at.y - box.y) / box.h, steps = throws(hit);
        editHeld(turned(hit, std::clamp(std::floor(along * steps) / (steps - 1), 0., 1.)));
    }

    void drag() {
        Held& held = *hand.held_;
        const Point by = event.at - held.at;
        held.resets = held.resets && by == Point{};
        held.at = event.at;
        if (slideSwitch(held.hit))
            return slide();
        const bool across = item(held.hit).horizontal;
        const Rect box = scene.layout.toView.map(placed(held.hit).box);
        // A wheel goes along with the finger on it.
        const double travel = placed(held.hit).kind != Kind::Wheel ? (event.fine ? fineTravel : fullTravel) : (across ? box.w : box.h) * (event.fine ? fineTravel / fullTravel : 1);
        turnHeld((across ? by.x : -by.y) / travel);
    }

    void finish() {
        if (!hand.held_)
            return;
        if (hand.held_->resets || (control(hand.held_->hit).springs && !hand.held_->scrolled))
            editHeld(control(hand.held_->hit).rest);
        add(Action::Type::Finished, hand.held_->hit.control);
        hand.held_.reset();
    }

    void reset(const Hit& hit) {
        hold(hit);
        editHeld(control(hit).rest);
        finish();
    }

    void click(const Hit& hit) {
        const int count = throws(hit), now = int(std::lround(position(hit) * (count - 1))), row = item(hit).count;
        const auto& sets = placed(hit).sets;
        if (row == 1 && sets.empty() && count > 2 && event.reset)
            return reset(hit);
        add(Action::Type::Started, hit.control);
        if (sets.empty())
            edit(hit, double(row > 1 ? hit.part % count : (now + (event.fine ? count - 1 : 1)) % count) / (count - 1));
        else if (sets.size() == 1 && count == 2 && placed(hit).lit)
            edit(hit, 1 - sets.front().position);
        else
            for (const auto& [control, position] : sets)
                add(Action::Type::Edited, control, position);
        add(Action::Type::Finished, hit.control);
    }

    void sound(int note) {
        if (note == hand.note_)
            return;
        if (hand.note_ >= 0)
            add(Action::Type::NoteOff, hand.note_);
        if (note >= 0)
            add(Action::Type::NoteOn, note);
        hand.note_ = note;
    }

    void cord(Action::Type type, Patch patch) { actions.push_back({.type = type, .cord = patch}); }

    /// A plugged socket gives its last cord; a free one, and an output with Ctrl, a new one.
    void pull(const Hit& hit) {
        const int socket = placed(hit).item;
        const bool output = !item(hit).output.empty();
        hand.lead_ = Lead{socket, {}};
        if (output && event.fine)
            return;
        for (const Patch& each : scene.state.cords)
            if ((output ? each.out : each.in) == socket)
                hand.lead_ = Lead{output ? each.in : each.out, each};
    }

    /// An input takes one cord, an output many; dropped anywhere else a cord is gone.
    void plug() {
        const Lead lead = *std::exchange(hand.lead_, std::nullopt);
        const auto isOutput = [&](int socket) { return !scene.look.items[std::size_t(socket)].output.empty(); };
        const Hit* hit = under();
        std::optional<Patch> made;
        if (const int other = hit ? placed(*hit).item : -1; hit && item(*hit).socket() && isOutput(other) != isOutput(lead.plugged))
            made = isOutput(other) ? Patch{other, lead.plugged} : Patch{lead.plugged, other};
        const bool there = made && std::ranges::find(scene.state.cords, *made) != scene.state.cords.end();
        if (made == lead.pulled || (there && !lead.pulled))
            return;
        add(Action::Type::Started);
        for (const Patch& each : scene.state.cords)
            if (each == lead.pulled || (made && each.in == made->in && each != *made))
                cord(Action::Type::Unplugged, each);
        if (made && !there)
            cord(Action::Type::Plugged, *made);
        add(Action::Type::Finished);
    }

    /// The topmost cord under the pointer, as cordBetween hangs it.
    std::optional<Patch> cordUnder() const {
        const Point at = scene.layout.toView.inverse().map(event.at);
        for (const Patch& each : std::views::reverse(scene.state.cords)) {
            const Item &out = scene.look.items[std::size_t(each.out)], &in = scene.look.items[std::size_t(each.in)];
            const Cord hung = cordBetween(out.at, in.at, out.d);
            for (double t = 0; t <= 1; t += 1 / 64.) {
                const double s = 1 - t;
                if (distance(at, hung.from * (s * s * s) + hung.c1 * (3 * s * s * t) + hung.c2 * (3 * s * t * t) + hung.to * (t * t * t)) < 0.4 * out.d)
                    return each;
            }
        }
        return {};
    }

    void hover(int hit) {
        if (hit != std::exchange(hand.hovered_, hit))
            add(Action::Type::Hover, hit);
    }

    void press() {
        finish();
        const Hit* hit = under();
        if (const auto over = event.secondary ? cordUnder() : std::nullopt) {
            add(Action::Type::Started);
            cord(Action::Type::Unplugged, *over);
            return add(Action::Type::Finished);
        }
        if (!hit)
            return;
        if (event.secondary) {
            if (hit->control >= 0)
                add(Action::Type::Menu, hit->control);
        } else if (item(*hit).socket()) {
            pull(*hit);
        } else if (sounds(*hit)) {
            hand.playing_ = true;
            sound(hit->part);
        } else if (clicked(*hit)) {
            click(*hit);
        } else if (dragged(*hit)) {
            const bool slides = slideSwitch(*hit);
            if (event.reset && (slides || !event.fine))
                return reset(*hit);
            if (event.type == Event::Type::DoubleClick && !slides)
                return reset(*hit);
            hold(*hit);
            hand.held_->resets = event.reset;
            if (slides)
                slide();
        }
    }

    void move() {
        if (hand.playing_) {
            const Hit* hit = under();
            sound(hit && sounds(*hit) ? hit->part : -1);
        } else if (hand.held_ && !hand.held_->scrolled) {
            drag();
        } else {
            hover(hitAt(scene.layout, event.at));
        }
    }

    void scroll() {
        if (hand.held_ && !hand.held_->scrolled)
            return;
        const Hit* hit = under();
        if (hand.held_ && (!hit || hit->placed != hand.held_->hit.placed))
            finish();
        if (!hit || hit->control < 0 || !(dragged(*hit) || (clicked(*hit) && placed(*hit).sets.empty())))
            return;
        if (!hand.held_) {
            hold(*hit);
            hand.held_->scrolled = true;
        }
        hand.held_->still = 0;
        const bool stepped = clicked(*hit) || !control(*hit).steps.empty();
        turnHeld(event.amount * (stepped ? 1. / (throws(*hit) - 1) : event.fine ? fineNotch : notch));
    }
};

std::vector<Action> Gestures::handle(const Event& event, const Scene& scene) {
    Turn turn{*this, event, scene};
    switch (event.type) {
    case Event::Type::Press: case Event::Type::DoubleClick: turn.press(); break;
    case Event::Type::Move: turn.move(); break;
    case Event::Type::Scroll: turn.scroll(); break;
    case Event::Type::Leave: turn.hover(-1); break;
    case Event::Type::Cancel:
        if (held_)
            held_->resets = false;
        lead_.reset();
        [[fallthrough]];
    case Event::Type::Release:
        turn.sound(-1);
        playing_ = false;
        if (lead_)
            turn.plug();
        turn.finish();
        break;
    case Event::Type::Tick:
        if (held_ && held_->scrolled && (held_->still += event.amount) >= scrollEnds)
            turn.finish();
        break;
    }
    return std::move(turn.actions);
}

}  // namespace livewdf::view

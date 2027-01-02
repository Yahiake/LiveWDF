#include <catch2.hpp>

#include "core/Gestures.h"

#include <cmath>
#include <sstream>
#include <utility>

using namespace livewdf::view;
using Type = Event::Type;

namespace {

/// An app round one device, 400 px to its 400 mm, that carries out what the gestures ask for and writes it down.
struct Bench {
    std::vector<ControlInfo> controls{{.name = "gain", .rest = 0.5},
                                      {.name = "mode", .steps = {"a", "b", "c", "d", "e"}},
                                      {.name = "range", .steps = {"low", "mid", "high"}},
                                      {.name = "power", .steps = {"off", "on"}},
                                      {.name = "twin", .steps = {"off", "on"}},
                                      {.name = "key", .steps = std::vector<std::string>(13, "k")},
                                      {.name = "bend", .rest = 0.5, .springs = true}};
    Look look{.id = "bench", .form = "synth", .size = {400, 400}};
    Layout layout;
    State state{.position = {0.5, 0, 0, 0, 0, 0, 0.5}};
    Gestures gestures;
    int out, in, in2;

    Bench() {
        const auto part = [&](Kind kind, Point at, std::vector<std::string> names) -> Item& {
            look.items.push_back({.kind = kind, .at = at, .box = Rect::around(at, 30, 30), .d = 30, .length = 86, .width = 10, .height = 10, .controls = std::move(names)});
            return look.items.back();
        };
        part(Kind::Knob, {50, 50}, {"gain"});
        part(Kind::Knob, {150, 50}, {"mode"});
        part(Kind::Slider, {250, 100}, {"range"});
        part(Kind::Toggle, {50, 150}, {"power", "twin"});
        part(Kind::Button, {150, 150}, {"range"}).count = 3;
        part(Kind::Button, {50, 250}, {}).sets = {{"power", "on"}, {"range", "high"}};
        part(Kind::Button, {100, 250}, {}).sets = {{"twin", "on"}};
        part(Kind::Button, {150, 250}, {"key"});
        part(Kind::Wheel, {250, 250}, {"bend"}).box = Rect::around({250, 250}, 20, 100);
        part(Kind::Pad, {50, 350}, {}).key = 36;
        part(Kind::Pad, {100, 350}, {}).key = 38;
        const auto socket = [&](Point at, std::string input, std::string output) {
            Item& jack = part(Kind::Jack, at, {});
            jack.d = 12, jack.input = std::move(input), jack.output = std::move(output);
            return int(look.items.size()) - 1;
        };
        out = socket({300, 200}, "", "lfo"), in = socket({380, 200}, "pitch", ""), in2 = socket({380, 350}, "cutoff", "");
        layout = place(look, controls, {400, 400}, [](const std::string&, const Font&) { return Size{1, 1}; }, Crop::Whole);
    }

    std::string play(const std::vector<Event>& events) {
        std::ostringstream log;
        for (Event event : events) {
            event.at = layout.toView.map(event.at);
            pose(layout, look, state);
            for (const Action& action : gestures.handle(event, {layout, look, controls, state}))
                switch (action.type) {
                case Action::Type::Started: log << "( "; break;
                case Action::Type::Finished: log << ") "; break;
                case Action::Type::Edited:
                    state.position[std::size_t(action.target)] = action.position;
                    log << controls[std::size_t(action.target)].name << '=' << std::round(action.position * 1e6) / 1e6 << ' ';
                    break;
                case Action::Type::NoteOn: log << "on " << action.target << ' '; break;
                case Action::Type::NoteOff: log << "off " << action.target << ' '; break;
                case Action::Type::Menu: log << "menu " << controls[std::size_t(action.target)].name << ' '; break;
                case Action::Type::Plugged:
                    state.cords.push_back(action.cord);
                    log << "plug " << look.items[std::size_t(action.cord.in)].input << ' ';
                    break;
                case Action::Type::Unplugged:
                    std::erase(state.cords, action.cord);
                    log << "unplug " << look.items[std::size_t(action.cord.in)].input << ' ';
                    break;
                case Action::Type::Hover: log << (action.target < 0 ? "left " : "over "); break;
                }
        }
        return log.str();
    }
};

}  // namespace

TEST_CASE("A knob turns by how far it is dragged, a selector by steps") {
    Bench bench;
    const double px = 1 / bench.layout.toView.yy;  // in mm
    CHECK(bench.play({{Type::Press, {50, 50}}, {Type::Move, {50, 50 - 20 * px}}, {Type::Move, {50, 50 - 40 * px}, true}, {Type::Release}}) == "( gain=0.6 gain=0.61 ) ");
    CHECK(bench.play({{Type::Press, {150, 50}}, {Type::Move, {150, 50 - 20 * px}}, {Type::Move, {150, 50 - 40 * px}}, {Type::Cancel}}) == "( mode=0.25 ) ");
}

TEST_CASE("Scrolling is one gesture until it rests") {
    Bench bench;
    CHECK(bench.play({{.type = Type::Scroll, .at = {50, 50}, .amount = 1}, {.type = Type::Tick, .amount = 0.4}, {.type = Type::Scroll, .at = {50, 50}, .fine = true, .amount = -1},
                      {.type = Type::Tick, .amount = 0.4}, {.type = Type::Scroll, .at = {150, 50}, .amount = 2}, {.type = Type::Tick, .amount = 0.5}})
          == "( gain=0.51 gain=0.509 ) ( mode=0.5 ) ");
}

TEST_CASE("A double click, Alt, or Ctrl without moving resets") {
    Bench bench;
    bench.state.position[0] = 0.2;
    CHECK(bench.play({{Type::DoubleClick, {50, 50}}, {Type::Release, {50, 50}}}) == "( gain=0.5 ) ");
    bench.state.position[0] = 0.2;
    CHECK(bench.play({{Type::Press, {50, 50}, false, true}, {Type::Release, {50, 50}}}) == "( gain=0.5 ) ");
    bench.state.position[0] = 0.2;
    CHECK(bench.play({{Type::Press, {50, 50}, true, true}, {Type::Release, {50, 50}}}) == "( gain=0.5 ) ");
    bench.state.position[0] = 0.2;
    CHECK(bench.play({{Type::Press, {50, 50}, true, true}, {Type::Cancel}}) == "( ) ");
}

TEST_CASE("The handle of a slide switch goes to the pointer") {
    Bench bench;
    CHECK(bench.play({{Type::Press, {250, 100}}, {Type::Move, {250, 60}}, {Type::Move, {250, 0}}, {Type::Release}}) == "( range=0.5 range=1 ) ");
}

TEST_CASE("A switch moves everything it stands for in one gesture") {
    Bench bench;
    CHECK(bench.play({{Type::Press, {50, 150}}, {Type::Release, {50, 150}}, {Type::DoubleClick, {50, 150}}}) == "( power=1 twin=1 ) ( power=0 twin=0 ) ");
    CHECK(bench.play({{Type::Press, {150, 150}}, {Type::Press, {163, 150}}}) == "( range=0.5 ) ( range=1 ) ");
    bench.state.position[2] = 0;
    CHECK(bench.play({{Type::Press, {50, 250}}}) == "( power=1 range=1 ) ");
    CHECK(bench.play({{Type::Press, {100, 250}}, {Type::Press, {100, 250}}}) == "( twin=1 ) ( twin=0 ) ");
}

TEST_CASE("One button steps through many throws and back") {
    Bench bench;
    CHECK(bench.play({{Type::Press, {150, 250}}, {Type::Press, {150, 250}, true}, {Type::Press, {150, 250}, true}, {.type = Type::Scroll, .at = {150, 250}, .amount = -6},
                      {.type = Type::Press, .at = {150, 250}, .secondary = true}})
          == "( key=0.083333 ) ( key=0 ) ( key=1 ) ( key=0.5 ) menu key ");
}

TEST_CASE("Pads sound while held and glide, a cancel ends the note") {
    Bench bench;
    CHECK(bench.play({{Type::Press, {50, 350}}, {Type::Move, {75, 350}}, {Type::Move, {100, 350}}, {Type::Release}, {Type::Press, {50, 350}}, {Type::Cancel}})
          == "on 36 off 36 on 38 off 38 on 36 off 36 ");
}

TEST_CASE("A sprung wheel follows the finger and returns") {
    Bench bench;
    CHECK(bench.play({{Type::Press, {250, 250}}, {Type::Move, {250, 225}}, {Type::Release}}) == "( bend=0.75 bend=0.5 ) ");
}

TEST_CASE("The part under the pointer is told once") {
    Bench bench;
    CHECK(bench.play({{Type::Move, {50, 50}}, {Type::Move, {51, 50}}, {Type::Leave}}) == "over left ");
}

TEST_CASE("A cord is pulled, plugged elsewhere and dropped") {
    Bench bench;
    const Point out{300, 200}, in{380, 200}, in2{380, 350}, nowhere{300, 20};
    CHECK(bench.play({{Type::Press, out}, {Type::Release, in}, {Type::Press, in}, {Type::Release, in}}) == "( plug pitch ) ");
    CHECK(bench.play({{Type::Press, in}, {Type::Release, in2}}) == "( unplug pitch plug cutoff ) ");
    CHECK(bench.play({{Type::Press, out, true, true}, {Type::Release, in}, {Type::Press, out}, {Type::Cancel}}) == "( plug pitch ) ");
    const Item &from = bench.look.items[std::size_t(bench.out)], &to = bench.look.items[std::size_t(bench.in)];
    CHECK(bench.play({{.type = Type::Press, .at = cordBetween(from.at, to.at, from.d).middle(), .secondary = true}, {Type::Press, in2}, {Type::Release, nowhere}})
          == "( unplug pitch ) ( unplug cutoff ) ");
}

TEST_CASE("A typed value is a reading or the name of a step") {
    const ControlInfo cutoff{.name = "cutoff", .law = {{0, 20}, {0.5, 1000}, {1, 20000}}, .unit = "Hz"}, range{.name = "range", .steps = {"Low", "4 kHz", "High"}};
    CHECK(positionOf(cutoff, "1.5k") == positionOf(cutoff, "1500 Hz"));
    CHECK(positionOf(cutoff, readingOf(cutoff, 0.5)) == 0.5);
    CHECK(positionOf(cutoff, "99k") == 1);
    CHECK(positionOf(range, "4K") == 0.5);
    CHECK(positionOf(range, "high") == 1);
    CHECK_FALSE(positionOf(cutoff, "loud"));
}

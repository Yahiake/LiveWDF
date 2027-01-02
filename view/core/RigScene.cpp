#include "RigScene.h"

#include <format/Json.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace livewdf::view {
namespace {

constexpr double gutter = 76;  // between columns: room for the cables that go up and down there
constexpr double aisle = 34;   // between the lanes, for those that go across
constexpr double roomy = 14, snug = 6;  // above and below what stands in a lane
constexpr double plugged = 15;    // that a plug stands out
constexpr double largest = 1.6;   // times its readable size that a unit grows to
constexpr double highest = 1000;  // that the lane behind goes up beyond the view
constexpr double smallest = 0.6;  // of its size beside its head that a cabinet shrinks to

/// Units that stand on each other, the topmost first.
struct Column {
    std::vector<std::size_t> units{};
    bool rack = false;
    double w = 0, h = 0;
};

struct Placer {
    const std::vector<RigUnit>& chain;
    PedalEnd first;
    std::vector<double> scale = std::vector<double>(chain.size());
    std::vector<Column> back{}, board{};
    std::vector<Rect> columnOf = std::vector<Rect>(chain.size());
    double backHeight = 0, boardHeight = 0;
    double air = roomy, shelf = 8;  // shelf: between the units of a rack, and its frame

    bool amp(std::size_t i) const { return chain[i].kind == RigKind::Head || chain[i].kind == RigKind::Cab; }
    /// At so many times the size it can be read at.
    double sized(std::size_t i, double times) const { return std::max(times, chain[i].tightest) * chain[i].least.w / chain[i].face.w; }
    double height(std::size_t i) const { return chain[i].face.h * scale[i]; }

    /// The pedals share a scale, and so do the units of a rack; the others each have the one they can be read at.
    double readable(std::size_t i, double times) const {
        double most = sized(i, times);
        for (std::size_t k = 0; k < chain.size(); ++k)
            if (chain[k].kind == chain[i].kind && (chain[i].kind == RigKind::Pedal || chain[i].kind == RigKind::Rack))
                most = std::max(most, sized(k, times));
        return most;
    }

    void measure(Column& c) const {
        c.w = 0, c.h = c.rack ? shelf * double(c.units.size() - 1) : 0;
        for (const std::size_t i : c.units)
            c.w = std::max(c.w, chain[i].face.w * scale[i]), c.h += height(i);
    }
    static double width(const std::vector<Column>& lane) {
        return std::accumulate(lane.begin(), lane.end(), gutter, [](double sum, const Column& c) { return sum + c.w + gutter; });
    }
    static double tallest(const std::vector<Column>& lane) {
        return std::accumulate(lane.begin(), lane.end(), 0., [](double most, const Column& c) { return std::max(most, c.h); });
    }

    /// The largest a cabinet of its own stands: in proportion to the head it belongs to.
    double natural(std::size_t cab, double h) const {
        const double whole = h / chain[cab].face.h;
        return cab > 0 && chain[cab - 1].kind == RigKind::Head ? std::min(whole, scale[cab - 1]) : whole;
    }

    void stack(double larger, double h) {
        back.clear();
        for (std::size_t i = 0; i < chain.size(); ++i) {
            const RigUnit& unit = chain[i];
            if (unit.kind == RigKind::Pedal)
                continue;
            scale[i] = unit.kind == RigKind::Cab ? smallest * natural(i, h) : readable(i, larger);
            Column* last = back.empty() ? nullptr : &back.back();
            bool onHead = unit.kind == RigKind::Cab && i > 0 && chain[i - 1].kind == RigKind::Head;
            if (onHead) {
                const double left = (h - height(i - 1)) / unit.face.h;
                onHead = left >= smallest * scale[i - 1];
                if (onHead)
                    scale[i] = std::min(scale[i - 1], left);
            }
            const bool inRack = last && !amp(i) && last->rack && last->units.size() < 3 && last->h + shelf + height(i) <= h;
            if (!onHead && !inRack)
                last = &back.emplace_back(Column{.rack = !amp(i)});
            last->units.push_back(i);
            measure(*last);
        }
    }

    /// Everything at so many times the size it can be read at; whether the view holds it all.
    bool arrange(Size view, double behind, double onBoard, double higher = 0) {
        for (Column& c : board)
            scale[c.units[0]] = readable(c.units[0], onBoard), measure(c);
        boardHeight = board.empty() ? 0 : tallest(board) + 2 * air;
        double needs = 0;
        for (std::size_t i = 0; i < chain.size(); ++i)
            needs = chain[i].kind == RigKind::Pedal ? needs : std::max(needs, chain[i].kind == RigKind::Cab ? chain[i].least.h : readable(i, behind) * chain[i].face.h);
        backHeight = std::max(needs > 0 ? needs + 2 * air : 0, view.h - aisle - boardHeight) + higher;
        stack(behind, backHeight - 2 * air);
        return boardHeight + aisle + backHeight <= view.h + 0.5 && std::max(width(back), width(board)) <= view.w;
    }

    /// As large as all of it fits, within reason. What doesn't even fit at its tightest stays at its readable size: the lane behind goes up
    /// as high as makes it narrow enough, and the scene scrolls.
    void settle(Size view) {
        constexpr double step = 0.02;
        double behind = 1, onBoard = 1;
        bool fits = arrange(view, behind, onBoard);
        if (!fits)
            air = shelf = snug, fits = arrange(view, behind, onBoard);
        while (!fits && behind > tightest)
            behind = onBoard -= step, fits = arrange(view, behind, onBoard);
        double higher = 0;
        if (!fits) {
            air = roomy, shelf = 8, behind = onBoard = 1;
            double narrowest = std::numeric_limits<double>::max();
            for (double up = 0; up <= highest && narrowest > view.w; up += air)
                if (arrange(view, behind, onBoard, up); width(back) < narrowest - 1)
                    narrowest = width(back), higher = up;
        }
        const std::size_t columns = back.size();  // what stands on each other isn't taken apart to grow
        for (bool more = fits; more;) {
            more = false;
            for (double* lane : {&behind, &onBoard}) {
                *lane += step;
                if (*lane <= largest && arrange(view, behind, onBoard) && back.size() <= columns)
                    more = true;
                else
                    *lane -= step;
            }
        }
        arrange(view, behind, onBoard, higher);
        fill(fits ? view.w : std::numeric_limits<double>::max(), backHeight - 2 * air);
        if (!board.empty()) {
            const double spare = back.empty() ? backHeight : std::max(0., backHeight - 2 * air - tallest(back)) / 2;
            backHeight -= spare, boardHeight += spare;
        }
    }

    /// What is narrower than the rack it is in grows into the height left, and a cabinet of its own into the width left.
    void fill(double w, double h) {
        for (Column& c : back) {
            double others = 0;
            for (const std::size_t i : c.units)
                others += chain[i].kind == RigKind::Other ? height(i) : 0;
            const double room = h - c.h;
            for (const std::size_t i : c.units)
                if (chain[i].kind == RigKind::Other)
                    scale[i] = std::max(scale[i], std::min({scale[i] * (1 + room / others), c.w / chain[i].face.w, sized(i, largest)}));
            measure(c);
        }
        for (Column& c : back)
            if (const std::size_t i = c.units[0]; chain[i].kind == RigKind::Cab) {
                scale[i] = std::clamp(scale[i] + (w - width(back)) / chain[i].face.w, scale[i], natural(i, h));
                measure(c);
            }
    }

    void stand(RigScene& scene, RigScene::Lane& lane, const std::vector<Column>& columns, bool onBoard) {
        lane.extent = width(columns);
        lane.scroll = std::clamp(lane.scroll, 0., lane.furthest());
        const Rect room = lane.area.grown(0, -air);
        double x = lane.area.x + gutter - lane.scroll + std::max(0., lane.area.w - lane.extent) / 2;
        if (onBoard)
            lane.stands.push_back({x - gutter / 2, lane.area.y, lane.extent - gutter, lane.area.h});
        for (const Column& c : columns) {
            double y = onBoard ? room.centre().y - c.h / 2 : room.bottom() - c.h;
            const Rect column{x, y, c.w, c.h};
            if (c.rack)
                lane.stands.push_back(column.grown(shelf, shelf));
            for (const std::size_t i : c.units) {
                const double w = chain[i].face.w * scale[i], h = height(i);
                scene.units[i] = {{x + (c.w - w) / 2, y, w, h}, onBoard};
                columnOf[i] = column;
                y += h + (c.rack ? shelf : 0);
            }
            x += c.w + gutter;
        }
    }

    // --- cables -----------------------------------------------------------------------------------------------

    static std::vector<Point> curve(Point from, Point c1, Point c2, Point to) {
        std::vector<Point> run;
        for (int i = 0; i <= 32; ++i) {
            const double t = i / 32., u = 1 - t;
            run.push_back(from * (u * u * u) + c1 * (3 * u * u * t) + c2 * (3 * u * t * t) + to * (t * t * t));
        }
        return run;
    }

    /// Along the corners given, each of them rounded.
    static std::vector<Point> bent(const std::vector<Point>& corners) {
        std::vector<Point> run{corners.front()};
        for (std::size_t i = 1; i + 1 < corners.size(); ++i) {
            const Point at = corners[i], back = corners[i - 1] - at, on = corners[i + 1] - at;
            const double before = std::max(distance(back, {}), 1e-9), after = std::max(distance(on, {}), 1e-9), round = std::min({30., before / 2, after / 2});
            const auto turn = curve(at + back * (round / before), at + back * (round / before * 0.4), at + on * (round / after * 0.4), at + on * (round / after));
            run.insert(run.end(), turn.begin(), turn.end());
        }
        run.push_back(corners.back());
        return run;
    }

    /// A pedal's cables go in and out the way the board runs, whichever side its own jacks are on: else they would loop round it.
    Jacks jacks(std::size_t i) const {
        Jacks own = chain[i].jacks;
        if (chain[i].kind == RigKind::Pedal)
            own.in.right = first == PedalEnd::Right, own.out.right = !own.in.right;
        return own;
    }

    Point jackAt(const RigScene& scene, std::size_t i, const Jack& jack) const {
        const Rect& r = scene.units[i].face;
        return {jack.right ? r.right() : r.x, r.y + r.h * jack.down};
    }

    /// Cables go only where nothing stands: up and down beside a column, across in the aisle.
    void connect(RigScene& scene) const {
        const double across = scene.back.area.bottom() + aisle / 2;
        for (std::size_t i = 0; i < chain.size(); ++i) {
            // Each a little beside the last, so that they can be told apart.
            const double aside = 20 + 11 * double(i % 4), lane = across + 6 * (double(i % 3) - 1);
            const auto beside = [&](std::size_t unit, bool right) { return right ? columnOf[unit].right() + aside : columnOf[unit].x - aside; };
            Jack in = jacks(i).in;
            if (i == 0) {
                const Point to = jackAt(scene, 0, in);
                if (scene.units[0].onBoard && first == PedalEnd::Right) {
                    const double edge = std::max(scene.board.area.w, columnOf[0].right()) + 400;
                    scene.cables.push_back({curve({edge, to.y + 70}, {edge - 200, to.y + 70}, {to.x + 90, to.y}, to), false, true});
                    continue;
                }
                const double edge = std::min(0., columnOf[0].x) - 400;
                scene.cables.push_back({in.right ? bent({{edge, lane}, {beside(0, true), lane}, {beside(0, true), to.y}, to}) : curve({edge, to.y + 70}, {edge + 200, to.y + 70}, {to.x - 90, to.y}, to), false, true});
                continue;
            }
            Jack out = jacks(i - 1).out;
            if (columnOf[i - 1] == columnOf[i])
                in.right = out.right = true;
            const Point from = jackAt(scene, i - 1, out), to = jackAt(scene, i, in);
            const Rect &a = columnOf[i - 1], &b = columnOf[i];
            if (columnOf[i - 1] == columnOf[i]) {
                scene.cables.push_back({bent({from, {beside(i, true), from.y}, {beside(i, true), to.y}, to})});
            } else if (const double way = b.x > a.x ? 1 : -1; scene.units[i - 1].onBoard == scene.units[i].onBoard && out.right == (way > 0) && in.right == (way < 0)
                                                              && std::abs((way > 0 ? b.x - a.right() : a.x - b.right()) - gutter) < 1) {
                const double upright = beside(i, in.right), low = std::max(from.y, to.y) + 62;
                const Point leaves{(way > 0 ? a.right() : a.x) + way * plugged, from.y}, arrives{(way > 0 ? b.x : b.right()) - way * plugged, to.y};
                const double hang = 0.2 * (arrives.x - leaves.x);
                if (std::abs(from.y - to.y) > 100) {
                    scene.cables.push_back({bent({from, {upright, from.y}, {upright, to.y}, to})});
                    continue;
                }
                auto run = curve(leaves, {leaves.x + hang, low}, {arrives.x - hang, low}, arrives);
                run.insert(run.begin(), from), run.push_back(to);
                scene.cables.push_back({std::move(run)});
            } else {
                const double down = beside(i - 1, out.right), up = beside(i, in.right);
                scene.cables.push_back({bent({from, {down, from.y}, {down, lane}, {up, lane}, {up, to.y}, to})});
            }
        }
    }
};

void slats(Painter& p, const Rect& board) {
    p.fill(Path::roundedRect(board, 8), argb(0xFF141517));
    constexpr int count = 5;
    const double pitch = board.h / count;
    for (int i = 0; i < count; ++i) {
        const Rect slat{board.x + 8, board.y + pitch * i + 5, board.w - 16, pitch - 10};
        p.fill(Path::roundedRect(slat, 3), Paint::linear({0, slat.y}, {0, slat.bottom()}, {{0, argb(0xFF34363A)}, {1, argb(0xFF26282B)}}));
    }
}

void cable(Painter& p, const RigScene::Cable& cable) {
    constexpr double width = 8;
    const auto along = [&](Point by, double thick, Colour c, Cap cap = Cap::Round) {
        Path path;
        for (const Point at : cable.run)
            path.steps.empty() ? path.move(at + by) : path.line(at + by);
        p.stroke(path, c, thick, cap);
    };
    along({3, 5}, width + 5, black(0.12)), along({2.5, 4}, width + 2, black(0.16)), along({2, 3}, width, black(0.2));
    // Round: the light comes from the upper left.
    constexpr Colour jacket = argb(0xFF4A4C50);
    along({}, width, jacket.darker(1.6)), along({-0.5, -0.5}, width * 0.68, jacket.darker(0.3)), along({-0.9, -0.9}, width * 0.38, jacket), along({-1.3, -1.3}, 1, white(0.3));
    const auto plug = [&](Point jack, Point next) {
        const double way = next.x < jack.x ? -1 : 1;
        const auto sleeve = [&](double from, double to, double high, Colour c) {
            const Rect r{std::min(jack.x + way * from, jack.x + way * to), jack.y - high / 2, to - from, high};
            p.fill(Path::roundedRect(r, 2), Paint::linear({0, r.y}, {0, r.bottom()}, {{0, c.brighter(0.4)}, {0.35, c}, {1, c.darker(1.2)}}));
        };
        sleeve(0, 5, 17, argb(0xFF9A9EA2)), sleeve(5, plugged + 2, 13, argb(0xFFB9BDC0));
    };
    if (cable.from)
        plug(cable.run.front(), cable.run[1]);
    if (cable.to)
        plug(cable.run.back(), cable.run[cable.run.size() - 2]);
}

}  // namespace

RigKind rigKindOf(const Look& look) {
    constexpr double widestPedal = 200;  // mm
    if (look.id.starts_with("cabinet"))
        return RigKind::Cab;
    if (look.amp())
        return RigKind::Head;
    if (look.form == "rack")
        return RigKind::Rack;
    return look.form == "wah" || (look.pedal() && look.size.w < widestPedal) ? RigKind::Pedal : RigKind::Other;
}

Jacks jacksOf(const Look& look, RigKind kind) {
    switch (kind) {
    case RigKind::Pedal: return {{false, 0.4}, {true, 0.4}};
    case RigKind::Cab: return {{true, 0.25}, {true, 0.6}};
    default: break;
    }
    Jacks jacks{{false, 0.35}, {true, 0.7}};
    const auto own = std::ranges::find(look.items, Kind::Jack, &Item::kind);
    if (kind == RigKind::Head && own != look.items.end())
        jacks.in.right = own->at.x > look.size.w / 2;
    return jacks;
}

std::map<std::string, Jacks> loadJacks(const std::string& json) {
    using wdf::json::Value;
    Value file;
    std::string error;
    if (!Value::parse(json, file, error))
        throw std::runtime_error("jacks: " + error);
    const auto jack = [](const Value& at) { return Jack{at[0].asDouble() > 0.5, at[1].asDouble()}; };
    std::map<std::string, Jacks> jacks;
    for (const auto& [id, unit] : file.objVal)
        jacks[id] = {jack(unit["in"]), jack(unit["out"])};
    return jacks;
}

RigScene placeRig(const std::vector<RigUnit>& chain, Size view, double scrollBack, double scrollBoard, PedalEnd firstPedalAt) {
    Placer placer{chain, firstPedalAt};
    for (std::size_t i = 0; i < chain.size(); ++i)
        if (chain[i].kind == RigKind::Pedal)
            placer.board.push_back({{i}});
    if (firstPedalAt == PedalEnd::Right)
        std::ranges::reverse(placer.board);
    placer.settle(view);
    RigScene scene;
    scene.units.resize(chain.size());
    scene.height = std::max(view.h, placer.backHeight + aisle + placer.boardHeight);
    scene.air = placer.air;
    scene.back = {.area = {0, 0, view.w, placer.backHeight}, .scroll = scrollBack};
    scene.board = {.area = {0, scene.height - placer.boardHeight, view.w, placer.boardHeight}, .scroll = scrollBoard};
    placer.stand(scene, scene.back, placer.back, false);
    if (!placer.board.empty())
        placer.stand(scene, scene.board, placer.board, true);
    placer.connect(scene);
    return scene;
}

void draw(Painter& p, const RigScene& scene, int selected) {
    const Rect &back = scene.back.area, &board = scene.board.area;
    const double floor = back.bottom() - scene.air;
    p.fill(Path::rect({0, 0, back.w, floor}), Paint::linear({0, 0}, {0, floor}, {{0, argb(0xFF1B1C1F)}, {1, argb(0xFF2A2B2F)}}));
    p.fill(Path::rect({0, floor, back.w, board.bottom() - floor}), Paint::linear({0, floor}, {0, board.bottom()}, {{0, argb(0xFF232427)}, {1, argb(0xFF191A1C)}}));
    for (const Rect& rack : scene.back.stands)
        p.fill(Path::roundedRect(rack, 6), argb(0xFF0D0E0F)), p.stroke(Path::roundedRect(rack, 6), white(0.12), 1);
    for (const Rect& stand : scene.board.stands)
        slats(p, stand);
    for (const RigScene::Cable& each : scene.cables)
        cable(p, each);
    if (selected >= 0) {
        constexpr Colour accent = argb(0xFFF5A623);
        const Rect rim = scene.units[std::size_t(selected)].face.grown(3, 3);
        p.stroke(Path::roundedRect(rim, 8), accent.alpha(0.25), 8);
        p.stroke(Path::roundedRect(rim, 8), accent, 2.5);
    }
}

}  // namespace livewdf::view

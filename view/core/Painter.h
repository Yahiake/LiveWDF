#pragma once

// What the device views are drawn with: plain shapes and the small interface a toolkit implements to show them.

#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace livewdf::view {

struct Point {
    double x = 0, y = 0;
    bool operator==(const Point&) const = default;
    Point operator+(Point o) const { return {x + o.x, y + o.y}; }
    Point operator-(Point o) const { return {x - o.x, y - o.y}; }
    Point operator*(double k) const { return {x * k, y * k}; }
};

/// `length` from `from`, `radians` clockwise from upright.
Point polar(Point from, double length, double radians);
double distance(Point a, Point b);

struct Size {
    double w = 0, h = 0;
};

struct Rect {
    double x = 0, y = 0, w = 0, h = 0;
    bool operator==(const Rect&) const = default;
    static Rect around(Point c, double w, double h) { return {c.x - w / 2, c.y - h / 2, w, h}; }
    double right() const { return x + w; }
    double bottom() const { return y + h; }
    Point centre() const { return {x + w / 2, y + h / 2}; }
    Rect grown(double dx, double dy) const { return {x - dx, y - dy, w + 2 * dx, h + 2 * dy}; }
    bool contains(Point p) const { return p.x >= x && p.x <= right() && p.y >= y && p.y <= bottom(); }
    bool contains(const Rect& o) const { return o.x >= x && o.right() <= right() && o.y >= y && o.bottom() <= bottom(); }
    bool intersects(const Rect& o) const { return x < o.right() && o.x < right() && y < o.bottom() && o.y < bottom(); }
};

struct Affine {
    double xx = 1, yx = 0, xy = 0, yy = 1, dx = 0, dy = 0;  // x' = xx x + xy y + dx, y' = yx x + yy y + dy
    Point map(Point p) const { return {xx * p.x + xy * p.y + dx, yx * p.x + yy * p.y + dy}; }
    /// Of a transform that does not turn.
    Rect map(const Rect& r) const { return {xx * r.x + dx, yy * r.y + dy, xx * r.w, yy * r.h}; }
    Affine inverse() const;
};

struct Colour {
    double r = 0, g = 0, b = 0, a = 1;
    bool operator==(const Colour&) const = default;
    Colour alpha(double to) const { return {r, g, b, to}; }
    Colour brighter(double amount) const;
    Colour darker(double amount) const;
    double brightness() const;
};
constexpr Colour argb(unsigned v) { return {(v >> 16 & 255) / 255., (v >> 8 & 255) / 255., (v & 255) / 255., (v >> 24) / 255.}; }
constexpr Colour black(double a = 1) { return {0, 0, 0, a}; }
constexpr Colour white(double a = 1) { return {1, 1, 1, a}; }
/// WCAG's contrast ratio, 1 to 21.
double contrast(Colour a, Colour b);
/// The widest of the three channels' gaps; up to `alike` a picture in the one colour can stand for the other.
double gap(Colour a, Colour b);
inline constexpr double alike = 32 / 255.;

struct Path {
    enum class Verb { Move, Line, Quad, Cubic, Close };
    struct Step {
        Verb verb;
        Point to, by, then;  // the end, and a curve's control points
    };
    std::vector<Step> steps;

    Path& move(Point to) { return add({Verb::Move, to, {}, {}}); }
    Path& line(Point to) { return add({Verb::Line, to, {}, {}}); }
    Path& quad(Point by, Point to) { return add({Verb::Quad, to, by, {}}); }
    Path& cubic(Point by, Point then, Point to) { return add({Verb::Cubic, to, by, then}); }
    Path& close() { return add({Verb::Close, {}, {}, {}}); }
    /// From wherever the path is; angles in radians clockwise from upright.
    Path& arc(Point centre, double r, double from, double to);

    static Path polygon(const std::vector<Point>& points);
    static Path roundedRect(const Rect& r, double corner);
    static Path rect(const Rect& r) { return polygon({{r.x, r.y}, {r.right(), r.y}, {r.right(), r.bottom()}, {r.x, r.bottom()}}); }
    static Path circle(Point c, double r) { return roundedRect(Rect::around(c, 2 * r, 2 * r), r); }

private:
    Path& add(Step step) { return steps.push_back(step), *this; }
};

/// A stop that fades out keeps its neighbour's RGB: toolkits differ on whether they blend premultiplied.
using Stops = std::vector<std::pair<double, Colour>>;

struct Paint {
    enum class Type { Solid, Linear, Radial } type = Type::Solid;
    Colour colour;
    Point from, to;  // a radial one's centre is `from`
    double radius = 0;
    Stops stops;

    Paint(Colour c) : colour(c) {}
    static Paint linear(Point from, Point to, Stops stops);
    static Paint radial(Point centre, double radius, Stops stops);
};

enum class Cap { Flat, Round };
enum class FillRule { NonZero, EvenOdd };
/// `Number` is the figures of a scale, which may have a family of their own; `Name` and `Brand` are bold.
enum class FontRole { Name, Value, Number, Brand };
struct Font {
    FontRole role = FontRole::Value;
    double height = 0;
};
/// Width and line height of `text`, in the unit of the font's height.
using TextMeasure = std::function<Size(const std::string& text, const Font& font)>;
using ImageId = std::string;

class Painter {
public:
    virtual ~Painter() = default;
    virtual void save() = 0;
    virtual void restore() = 0;
    virtual void transform(const Affine& by) = 0;
    virtual void clip(const Path& path, FillRule rule = FillRule::NonZero) = 0;
    virtual void opacity(double a) = 0;
    virtual void fill(const Path& path, const Paint& paint) = 0;
    virtual void stroke(const Path& path, const Paint& paint, double width, Cap cap = Cap::Flat) = 0;
    /// Text under 12 pixels stands on whole pixels; any is squeezed to `narrowed` of its width.
    virtual void text(const std::string& text, const Font& font, Point centre, double narrowed, Colour colour) = 0;
    virtual Size measure(const std::string& text, const Font& font) const = 0;
    /// `tint` multiplies.
    virtual void image(const ImageId& id, const Rect& into, Colour tint = white()) = 0;
    /// What `draw` paints within `area`, kept under `key`; just calling `draw` is a valid implementation.
    virtual void cached(const std::string& key, const Rect& area, const std::function<void(Painter&)>& draw) = 0;
};

}  // namespace livewdf::view

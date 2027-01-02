#include "Painter.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace livewdf::view {

Point polar(Point from, double length, double radians) { return from + Point{std::sin(radians), -std::cos(radians)} * length; }
double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }

Affine Affine::inverse() const {
    const double d = xx * yy - xy * yx;
    return {yy / d, -yx / d, -xy / d, xx / d, (xy * dy - yy * dx) / d, (yx * dx - xx * dy) / d};
}

Colour Colour::brighter(double amount) const {
    const double keep = 1 / (1 + amount);
    return {1 - keep * (1 - r), 1 - keep * (1 - g), 1 - keep * (1 - b), a};
}

Colour Colour::darker(double amount) const {
    const double keep = 1 / (1 + amount);
    return {r * keep, g * keep, b * keep, a};
}

double Colour::brightness() const { return std::sqrt(0.241 * r * r + 0.691 * g * g + 0.068 * b * b); }

double contrast(Colour a, Colour b) {
    const auto luminance = [](Colour c) {
        const auto linear = [](double v) { return v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4); };
        return 0.2126 * linear(c.r) + 0.7152 * linear(c.g) + 0.0722 * linear(c.b);
    };
    const auto [dark, light] = std::minmax({luminance(a), luminance(b)});
    return (light + 0.05) / (dark + 0.05);
}

double gap(Colour a, Colour b) { return std::max({std::abs(a.r - b.r), std::abs(a.g - b.g), std::abs(a.b - b.b)}); }

Path& Path::arc(Point centre, double r, double from, double to) {
    const int pieces = std::max(1, int(std::ceil(std::abs(to - from) / (std::numbers::pi / 2) - 1e-9)));
    const double turn = (to - from) / pieces, reach = r * 4 / 3 * std::tan(turn / 4);
    const auto along = [](double angle) { return Point{std::cos(angle), std::sin(angle)}; };
    const Point start = polar(centre, r, from);
    steps.empty() ? move(start) : line(start);
    for (int i = 0; i < pieces; ++i) {
        const double a = from + turn * i, b = a + turn;
        cubic(polar(centre, r, a) + along(a) * reach, polar(centre, r, b) - along(b) * reach, polar(centre, r, b));
    }
    return *this;
}

Path Path::polygon(const std::vector<Point>& points) {
    Path path;
    for (const Point point : points)
        path.steps.empty() ? path.move(point) : path.line(point);
    return path.close();
}

Path Path::roundedRect(const Rect& r, double corner) {
    const double c = std::min({corner, r.w / 2, r.h / 2}), quarter = std::numbers::pi / 2;
    if (c <= 0)
        return rect(r);
    return Path()
        .arc({r.x + c, r.y + c}, c, -quarter, 0)
        .arc({r.right() - c, r.y + c}, c, 0, quarter)
        .arc({r.right() - c, r.bottom() - c}, c, quarter, 2 * quarter)
        .arc({r.x + c, r.bottom() - c}, c, 2 * quarter, 3 * quarter)
        .close();
}

Paint Paint::linear(Point from, Point to, Stops stops) {
    Paint paint{Colour{}};
    paint.type = Type::Linear, paint.from = from, paint.to = to, paint.stops = std::move(stops);
    return paint;
}

Paint Paint::radial(Point centre, double radius, Stops stops) {
    Paint paint{Colour{}};
    paint.type = Type::Radial, paint.from = centre, paint.radius = radius, paint.stops = std::move(stops);
    return paint;
}

}  // namespace livewdf::view

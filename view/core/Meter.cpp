#include "Meter.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace livewdf::view::meter {

double angleOf(double db) {
    constexpr double stop = 0.035;
    return sweep * (2 * std::clamp(across(marks, db, &Mark::value, &Mark::at), -stop, 1 + stop) - 1);
}

double toArc(double radians) {
    const double off = pivot - arcTop - arcRadius, aside = off * std::sin(radians);
    return off * std::cos(radians) + std::sqrt(arcRadius * arcRadius - aside * aside);
}

Rect window(const Rect& housing) {
    const double rim = -0.06 * std::min(housing.w, housing.h);
    const Rect room = housing.grown(rim, rim);
    const double h = std::min(room.h, room.w / aspect);
    return Rect::around(room.centre(), aspect * h, h);
}

}  // namespace livewdf::view::meter

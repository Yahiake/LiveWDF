#pragma once

// A moving-coil VU meter. Lengths are in heights of its window, positions run 0..1 along the needle's sweep.

#include "Painter.h"

#include <iterator>

namespace livewdf::view {

/// Linear between the rows of a table that rises or falls throughout, and on past its ends.
template <class Row>
double across(const auto& rows, double x, double Row::*from, double Row::*to) {
    const bool rising = std::end(rows)[-1].*from > rows[0].*from;
    std::size_t i = 1;
    while (i + 1 < std::size(rows) && (rising ? x > rows[i].*from : x < rows[i].*from))
        ++i;
    const Row &a = rows[i - 1], &b = rows[i];
    return a.*to + (b.*to - a.*to) * (x - a.*from) / (b.*from - a.*from);
}

namespace meter {

struct Mark {
    double value, at;
    const char* text;
    double length = 1;
};
inline constexpr Mark marks[]{{-20, 0, "20"}, {-10, 0.12, "10"}, {-7, 0.21, "7"}, {-6, 0.255, "", 0.6}, {-5, 0.30, "5"}, {-4, 0.355, "", 0.6}, {-3, 0.42, "3"},
                              {-2, 0.50, "2"}, {-1, 0.585, "1"}, {0, 0.68, "0"}, {1, 0.78, "1"}, {2, 0.885, "2"}, {3, 1, "3"}};
inline constexpr double aspect = 2;                     // width of the window to its height
inline constexpr double pivot = 1.35;                   // below the window's top edge
inline constexpr double sweep = 44;                     // degrees to each side of upright
inline constexpr double arcTop = 0.38, arcRadius = 1.3;  // the printed arc is flatter than the needle's own circle
inline constexpr double tick = 0.09, numbers = 0.085, line = 0.012, band = 0.02;

/// The needle's angle in degrees from upright, stopped a little past the last mark at either end.
double angleOf(double db);
/// From the pivot to the printed arc.
double toArc(double radians);
/// The glass in the meter's housing.
Rect window(const Rect& housing);

}  // namespace meter
}  // namespace livewdf::view

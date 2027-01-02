#pragma once

// strtod and printf use the process locale's decimal point, and Qt sets that
// locale from the user's. Our files always use '.'. std::from_chars would do,
// but Apple's needs a far newer macOS than we deploy to.

#include <clocale>
#include <string>

namespace wdf {

/// `text` ready for stod, strtod or atof, which then read '.' as the decimal point.
inline std::string toLocalePoint(std::string text) {
    const std::string point = std::localeconv()->decimal_point;
    for (size_t at = 0; (at = text.find('.', at)) != std::string::npos; at += point.size())
        text.replace(at, 1, point);
    return text;
}

/// One number as printf wrote it, with '.' as its decimal point.
inline std::string fromLocalePoint(std::string number) {
    const std::string point = std::localeconv()->decimal_point;
    if (const auto at = number.find(point); at != std::string::npos)
        number.replace(at, point.size(), ".");
    return number;
}

}  // namespace wdf

#pragma once

// Where the controls are in a photograph of a unit: the record that comes with the picture. Places are fractions of the picture, lengths
// that end in _w of its width.

#include "Look.h"

#include <functional>

namespace livewdf::view {

struct FitRecord {
    /// The look with its items where the photograph has them. One without an entry keeps its place on the panel.
    /// Throws std::runtime_error for a look the record was not made of.
    std::function<Look(const Look&)> apply;
    std::optional<Jacks> jacks;
};

/// Nothing for the record of a picture that is not a photograph. Throws std::runtime_error for one the unit cannot be worked from.
std::optional<FitRecord> readFit(const std::string& json, const std::string& pictures);

}  // namespace livewdf::view

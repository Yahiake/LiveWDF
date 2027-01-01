#pragma once

#include <vector>

#include "wdf/RuntimeKernels.h"

namespace wdf::detail {

/// A state step x' = A x + B s in the basis of A's own modes, where no mode feeds another: a real mode is one number, an
/// oscillating pair two. A sample then costs the modes once and the rows read outside, not states squared.
struct ModalMap {
    std::vector<int> states, sources;  ///< the map's input columns that are states, and the others that reach anything
    std::vector<double> toStates, toModes;  ///< row-major
    std::vector<double> own, other, drive;  ///< each mode's gain from itself, from the other of its pair, and a row per source
    std::vector<double> before, now, next;  ///< the modes, then the sources
    TransferMap read;
    std::vector<float> ownF, otherF, driveF, moved, nextF;  ///< the float trial: `own` less one, on what moved since `at`
    std::vector<double> at, base;
    bool seated = false;

    /// `rows` has `width` columns, one per input, and first a row for each state's next value; the rows from `firstRead`
    /// on are read each sample. Not built where the modes are too close to parallel to carry the map, or cost no less.
    void build(const std::vector<double>& rows, int width, std::vector<int> stateColumns, int firstRead);
    bool built() const noexcept { return !read.panels.empty(); }
    void enter(const std::vector<double>& inputs) noexcept;
    void step(const std::vector<double>& inputs) noexcept;
    void commit() noexcept { before.swap(now), now.swap(next); }
    /// The states that `modes` stand for, into their columns of `inputs`.
    void leave(const std::vector<double>& modes, std::vector<double>& inputs) const noexcept;
};

}  // namespace wdf::detail

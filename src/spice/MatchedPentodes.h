#pragma once

#include <cstddef>
#include <span>

namespace wdf {

struct Circuit;

// Fresh circuits only. List every ideal voltage source that can vary
// during playback. The return value counts the removed pentodes.
std::size_t collapseMatchedPentodes(Circuit& circuit, std::span<const std::size_t> varyingVoltageSources = {});

// Triodes on the same plate, grid and cathode as one with several sections. Returns the removed ones.
std::size_t foldParallelTriodes(Circuit& circuit);

} // namespace wdf

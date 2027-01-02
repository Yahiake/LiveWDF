#pragma once

// Photographed fronts from a directory the app names at run time: plates/<look id>.png, the same with its buttons pushed in as
// <look id>.down.png, and the parts that go on any plate as parts/*.png.

#include "core/Draw.h"

#include <filesystem>

namespace livewdf::view {

/// What the directory has for a look; nothing of what is missing, so that it is drawn.
Front loadFront(const std::filesystem::path& directory, const std::string& look);

}  // namespace livewdf::view

#pragma once

// A device of the look file with what its sheet says about the switches, for the tools: no engine behind it.

#include "core/Layout.h"

#include <filesystem>
#include <optional>

namespace livewdf::view {

struct FileDevice {
    Look look;
    std::vector<ControlInfo> controls;  // knobs rest in the middle, switches at their first throw, a pedal switched on
};

/// The look file lies above the sheets. Needs the QGuiApplication to exist.
std::optional<FileDevice> loadDevice(const std::filesystem::path& looks, const std::string& id);

}  // namespace livewdf::view

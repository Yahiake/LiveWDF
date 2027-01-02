#pragma once

// One device's front as schematics/device-looks.json describes it, every length in millimetres.

#include "Painter.h"

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace livewdf::view {

/// `Wave` and `Key` come from the layout alone: a waveform printed beside a switch, one key of a keyboard.
enum class Kind {
    Knob, Slider, Toggle, Button, Rocker, Stomp, Pad, Jack, Cable, Lamp, Meter, Wheel, Keyboard, Legend, Plate, Grille, Cone, Lines, Wedge, Plug, Wave, Key, Unsupported
};

struct Item {
    struct Threshold {
        std::string of;
        std::optional<double> over, under;  // dB
    };
    Kind kind = Kind::Unsupported;
    std::string type;  // as the file has it
    Point at;
    Rect box;
    bool pointed = false;  // placed by its centre, not by a rectangle
    double d = 0, length = 0, width = 0, height = 0, corner = 0, lineWidth = 0;
    std::optional<double> rest;  // where an unbound knob or slider is drawn, 0..1
    std::optional<bool> on;       // which half of an unbound rocker is pressed in
    bool horizontal = false, raised = false, reversed = false, down = false, lit = true, preset = false;
    int count = 1;  // of buttons in a row, or of lines
    int low = 0, high = 0, key = -1;
    FontRole role = FontRole::Value;
    std::string style, pattern, label, text, unit, stop;
    std::string input, output;  // of a patch bay's socket: the one it is
    std::optional<Colour> colour, cap, pointer, ticks, fill, line, piping;
    std::vector<Colour> colours;
    std::vector<std::string> controls, words;
    std::map<std::string, std::string> sets;
    std::vector<Point> scale;  // position 0..1 -> printed reading
    std::optional<Threshold> meter;
    double pipingWidth = 0;
    double secondsTo99 = 0;  // a meter's needle
    Point end;               // of a cable; for a plug the way it points, times its length
    double radius = 0, from = 0, to = 0;  // a wedge's rim, its angles in degrees from three o'clock
    bool socket() const { return !input.empty() || !output.empty(); }
    Point notch;  // where along the top edge a half circle is bitten out, and its radius
};

struct Look {
    std::string id, name, form;
    Size size;
    double split = 0, topInset = 0;
    double depth = 0, handle = 0;  // how far the side below and the handle above the face show
    double left = 0, right = 0, above = 0, below = 0;  // room round the face for what stands out of it
    Colour body{}, top{}, tolex{};
    bool unnumbered = false;
    std::vector<Item> items{};

    bool amp() const { return form.starts_with("combo") || form == "head"; }
    bool pedal() const;
};

std::string slug(const std::string& sheetName);
/// By id, the slug of the sheet's name. Throws std::runtime_error on a file that is not JSON.
std::map<std::string, Look> loadLooks(const std::string& json);

}  // namespace livewdf::view

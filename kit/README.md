# deskkit

The look and the basic controls as one static library: theme tokens, fonts and sizes, the Flat style, the shared painters, the pictured look with its fallbacks, tinted icons, the title-less window and the knob. Needs Qt 6.5 Widgets and Svg, and C++20. `LIVEWDF_BUILD_QT_APPS` builds it, or on its own:

    cmake -S kit -B build && cmake --build build -j2
    build/deskkit-device-window [--skin <dir>] [--shot <file>]

Lifted from a sister Qt app, called the host here, at its commit `50ecb4b3f`. `src` is its `app/src`, `resources` its `app/resources`, `ui` its `ui`; `CMakeLists.txt`, `tokens.cmake` and `example` are its `share/deskkit`.

## Changed on lifting, to repeat on the next sync
- The two environment variables are `LIVEWDF_UI_DIR` (the ui folder, overriding the source tree's) and `LIVEWDF_SKIN_DIR` (the pictures of the "real" look; `:/some/prefix` works for the first too).
- Two knob pictures named after makers have style names in `faceplate.cpp`. A picture pack made for the host needs the same renames, each with its `-shadow`: the one on the Instrument, Nickel, Champagne and Blue plates is `knob-pedal`, the one on the Enamel plate is `knob-amp`.
- `edittarget.h` keeps only the copied value, which the knob uses. The rest is the host's Edit menu.
- `ui/icons` and its index have only the icons the style, the windows and the buttons ask for. Without `assistant`, `audio-track`, `automation`, `pattern-mode` and `route` the clip and mixer painters draw a placeholder.
- `DESKKIT_APP` and `DESKKIT_UI` point here, the tokens' `meta` has our name and no paths, and comments name no other product or file outside this folder.

Fonts: Geist Regular, Medium, SemiBold and Geist Mono Regular, loaded from `ui/fonts` by `theme().apply(app)`, under the SIL Open Font License 1.1 (`ui/fonts/OFL.txt`).

Without Qt: `deskkit/tokens.h`, made from `ui/theme/tokens.json` at every configure, has each token as a plain constant, `color.bg.panel` as `deskkit::color_bg_panel`. Colours are 0xRRGGBBAA, sizes pixels. `tokens.cmake` makes it on its own too.

## What an app does
- Before the first window: `Skin::choose("real", dir)` or `("flat")`, `useSlimWindows()`, then `theme().apply(app)`.
- Wraps `QApplication::notify` in a `Skin::Scope`, as the example does, and sets the property `hardware` on real objects. Only those wear pictures; lists, editors and dialogs stay Flat.
- On `moved`, calls `setValue` and applies the value at once. `gestureStarted` to `gestureFinished` is one undo step.

## Knob
- 200 px of vertical drag is the whole range, 2000 px with Shift or Ctrl, which may change during the drag. The dial sweeps 270 degrees.
- Double-click, Alt+click, or Ctrl+click without moving goes to the default.
- A wheel notch is 1 %, 0.1 % with Shift or Ctrl, one mark on a stepped knob. Notches are one gesture until half a second of rest or other input.
- Typed (menu, Type in value): "440", "1.5k", "1,5", "-6 dB" or a mark's name; kept in range. Enter or a click elsewhere takes it, Escape drops it.

## Window
- No title bar: an 18 px top side with the name left and pop out, maximise, close right. Dragging moves, double-click maximises.
- All edges and corners resize, with a three-line grip in both lower corners. None of it when maximised or of a fixed size.
- The system moves and resizes, so Wayland works. A move starts only after the drag distance, or the double-click is lost.

## For a gesture model without a toolkit
Drag span and fine factor, reset rules, wheel step and the half-second run, value to position (linear, log, points, marks), parsing and formatting of values (`devices/parameter.cpp` needs only Qt Core types), and where a gesture begins and ends. Hit areas, cursor, tip and menu stay in the widget.

## Not in it
Pictures, device panels and catalogue, docking inside a desktop, saving settings. `style.h` and `painters.cpp` still have the host's clip, track and mixer painters; taking them out would make the next sync a merge.

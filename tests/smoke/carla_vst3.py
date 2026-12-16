import argparse
import ctypes
import math
import subprocess
import sys
import time
from pathlib import Path

from carla_backend import (
    BINARY_NATIVE,
    ENGINE_CALLBACK_ERROR,
    ENGINE_CALLBACK_UI_STATE_CHANGED,
    ENGINE_OPTION_OSC_ENABLED,
    ENGINE_OPTION_PATH_BINARIES,
    ENGINE_OPTION_PROCESS_MODE,
    ENGINE_OPTION_TRANSPORT_MODE,
    ENGINE_PROCESS_MODE_CONTINUOUS_RACK,
    ENGINE_TRANSPORT_MODE_INTERNAL,
    PLUGIN_HAS_CUSTOM_UI,
    PLUGIN_OPTIONS_NULL,
    PLUGIN_VST3,
    CarlaHostDLL,
)


def check_parameters(host):
    pot_indexes = {}
    for index in range(host.get_parameter_count(0)):
        name = host.get_parameter_info(0, index)["name"]
        if not name.startswith("Pot "):
            continue
        # Only the default: the current value is the loaded circuit's saved position.
        default = host.get_default_parameter_value(0, index)
        if default != 0.5:
            raise RuntimeError(f"{name} expected default 0.5, got {default:g}")
        pot_indexes[name] = index

    if "Pot 1" not in pot_indexes:
        raise RuntimeError("Carla did not expose LiveWDF's potentiometer parameters")

    first_pot = pot_indexes["Pot 1"]
    for position in (0.0, 1.0):
        host.set_parameter_value(0, first_pot, position)
        if host.get_current_parameter_value(0, first_pot) != position:
            raise RuntimeError(f"Carla could not set Pot 1 to {position:g}")

    print(f"Carla exposed {len(pot_indexes)} pots at 0.5 and accepted both endpoints.")


if sys.platform == "darwin":  # macOS only draws the plugin window from a running main run loop
    cf = ctypes.CDLL("/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation")
    cf.CFRunLoopRunInMode.argtypes = [ctypes.c_void_p, ctypes.c_double, ctypes.c_bool]
    mode = ctypes.c_void_p.in_dll(cf, "kCFRunLoopDefaultMode")

    def wait(seconds):
        cf.CFRunLoopRunInMode(mode, seconds, False)
else:
    wait = time.sleep


def idle(host, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        host.engine_idle()
        wait(0.02)
    if not host.is_engine_running():
        raise RuntimeError("Carla's engine stopped")
    for left in (True, False):
        if not math.isfinite(host.get_output_peak_value(0, left)):
            raise RuntimeError("non-finite output")


def open_editor(host, events, screenshot, windows):
    if not host.get_plugin_info(0)["hints"] & PLUGIN_HAS_CUSTOM_UI:
        raise RuntimeError("Carla found no editor")
    host.show_custom_ui(0, True)
    idle(host, 5)
    title = host.get_plugin_info(0)["name"] + " (GUI)"
    if title not in subprocess.run(windows, shell=True, check=True, capture_output=True, text=True).stdout:
        raise RuntimeError(f"no window named {title} on the desktop")
    # Carla reports a UI state only when the editor fails, crashes or closes on its own.
    if ENGINE_CALLBACK_UI_STATE_CHANGED in events:
        raise RuntimeError(f"the editor did not stay open: state {events[ENGINE_CALLBACK_UI_STATE_CHANGED]}")
    if screenshot:
        subprocess.run(screenshot, shell=True, check=True)
    host.show_custom_ui(0, False)
    idle(host, 1)


def check_bundle(host, library, bundle, screenshot, windows):
    events = {}

    def callback(handle, action, plugin, value1, value2, value3, valuef, text):
        if action == ENGINE_CALLBACK_ERROR:
            print(f"Carla error: {text.decode(errors='replace') if text else ''}")
        events[action] = value1

    host.set_engine_callback(callback)
    host.set_engine_option(ENGINE_OPTION_PATH_BINARIES, 0, str(library.parent))
    host.set_engine_option(ENGINE_OPTION_PROCESS_MODE, ENGINE_PROCESS_MODE_CONTINUOUS_RACK, "")
    host.set_engine_option(ENGINE_OPTION_TRANSPORT_MODE, ENGINE_TRANSPORT_MODE_INTERNAL, "")
    host.set_engine_option(ENGINE_OPTION_OSC_ENABLED, 0, "")
    if not host.engine_init("Dummy", "LiveWDF smoke test"):
        raise RuntimeError(host.get_last_error())
    try:
        if not host.add_plugin(
            BINARY_NATIVE, PLUGIN_VST3, str(bundle), None, None, 0, None, PLUGIN_OPTIONS_NULL
        ):
            raise RuntimeError(host.get_last_error())
        host.set_active(0, True)
        host.transport_play()
        idle(host, 2)
        if host.get_current_transport_frame() == 0:
            raise RuntimeError("Carla's audio thread did not run")
        check_parameters(host)
        open_editor(host, events, screenshot, windows)
    finally:
        host.engine_close()
    if ENGINE_CALLBACK_ERROR in events:
        raise RuntimeError(f"Carla reported an engine error with {bundle.name}")
    print(f"{bundle.name}: loaded, ran in Carla's audio thread and opened and closed its editor.")


def main():
    parser = argparse.ArgumentParser(description="Load each LiveWDF VST3 in Carla, check its knobs and open its editor.")
    parser.add_argument("carla_library", type=Path)
    parser.add_argument("vst3_bundles", type=Path, nargs="+")
    parser.add_argument("--windows", required=True, help="shell command that lists the desktop's window titles")
    parser.add_argument("--screenshot", help="shell command run while the editor is open; {name} is the bundle name")
    args = parser.parse_args()
    library = args.carla_library.resolve(strict=True)
    host = CarlaHostDLL(str(library), False)
    for bundle in args.vst3_bundles:
        bundle = bundle.resolve(strict=True)
        if sys.platform == "win32":  # Carla 2.5.10 on Windows finds no plugin in the bundle folder itself
            bundle = next((bundle / "Contents" / "x86_64-win").glob("*.vst3"))
        screenshot = args.screenshot and args.screenshot.format(name=bundle.stem.replace(" ", "-"))
        check_bundle(host, library, bundle, screenshot, args.windows)


if __name__ == "__main__":
    main()

#pragma once

#include <pluginterfaces/base/funknown.h>

/// The response curve of an EQ at its current knobs, for a VST3 host in the same process. Copy this header, then ask the
/// plugin's IComponent or IEditController for IEqCurve_iid with queryInterface and call eqCurve() from any thread but the
/// audio thread, as often as the display repaints: the curve follows only while it is asked for. It returns 0 and leaves
/// `curve` alone while there is none (no EQ loaded, or not computed yet), else a counter: skip the redraw while it is the
/// one of the last call. The pointer lives as long as the plugin instance.
namespace livewdf {

/// Gain (volts out over volts in) and phase at log-spaced frequencies from 20 Hz to 20 kHz, one curve for both channels.
/// The phase is in degrees, wrapped, and without the plugin's latency.
struct EqCurve {
    static constexpr int points = 256;
    float hz[points], db[points], degrees[points];
};

struct IEqCurve : Steinberg::FUnknown {
    virtual Steinberg::uint32 PLUGIN_API eqCurve(EqCurve& curve) = 0;
};
DECLARE_CLASS_IID(IEqCurve, 0xEE2D35A3, 0xD5B04E42, 0x890FB8BD, 0x59401F67)

} // namespace livewdf

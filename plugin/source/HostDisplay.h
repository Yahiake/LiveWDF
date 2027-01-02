#pragma once

#include <pluginterfaces/base/funknown.h>

/// The curves of the loaded device at its current knobs, for a VST3 host in the same process. Copy this header, then ask
/// the plugin's IComponent or IEditController for IEqCurve_iid, ICompressorCurve_iid, ILiteFitted_iid, IDeviceFacts_iid or IDeviceStart_iid
/// with queryInterface and call it from any thread but the audio thread, as often as the display repaints: a curve follows
/// only while it is asked for, then as fast as it computes, up to 60 times a second. A call
/// returns 0 and leaves `curve` alone while there is none (no such device loaded, or not computed yet), else a counter:
/// skip the redraw while it is the one of the last call. The pointers live as long as the plugin instance.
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

/// The settled output of a 1 kHz sine at each input level, both in dBFS of a sine's peak as the plugin takes and plays them,
/// its output level match included; the read-only parameters "envelope" and "gain-reduction" move along it. The times are the
/// detector's own at the current knobs, fastest and slowest stage, 1 - 1/e; a feedback compressor's gain settles sooner than
/// its detector.
struct CompressorCurve {
    static constexpr int points = 64;
    float inDb[points], outDb[points], attackMs[2], releaseMs[2];
};

struct ICompressorCurve : Steinberg::FUnknown {
    virtual Steinberg::uint32 PLUGIN_API compressorCurve(CompressorCurve& curve) = 0;
    /// The live gain reduction (0 or below) and input level in dB, for a display to read each frame: two loads, nothing
    /// sent to the host. The parameters are for hosts without this header and change ten times a second at most.
    virtual void PLUGIN_API meters(float& gainReductionDb, float& envelopeDb) = 0;
};
DECLARE_CLASS_IID(ICompressorCurve, 0x675605D6, 0x0E904BC0, 0x90A3395E, 0x8842F524)

/// Whether a unit has a Lite at its knobs and switches as they sit: a switch thrown off what its Lite was fitted at leaves
/// it none. Queried like the curves.
struct ILiteFitted : Steinberg::FUnknown {
    /// `unit` counts the circuit places from 0, 4 the amp, whatever the chain's order. Bit 0: the device or power amp has a
    /// Lite; bit 1: an amp whose preamp has its own switch; bit 2: that preamp has a Lite. 0 for an empty or unknown unit.
    virtual Steinberg::int32 PLUGIN_API liteFitted(Steinberg::int32 unit) = 0;
};
DECLARE_CLASS_IID(ILiteFitted, 0x965103FF, 0x6AA74BD7, 0xA7DD77E1, 0x2712FF95)

/// How far a unit's Lite is from Full and what its Full costs, to choose between them. Units and queries as ILiteFitted.
struct IDeviceFacts : Steinberg::FUnknown {
    /// The error the Lite fitted at the switches as they sit states, 0 no difference and growing with it: mel bands, gain curve
    /// and amount of clipping together, no waveform difference. Below zero: unknown. `preamp` 1 asks for an amp's preamp Lite.
    virtual float PLUGIN_API liteError(Steinberg::int32 unit, Steinberg::int32 preamp) = 0;
    /// Full's median and 99.9th percentile microseconds on this computer per 128 samples at 48 kHz, one channel at 1x, an amp's
    /// power amp included. 0: unknown.
    virtual void PLUGIN_API fullCost(Steinberg::int32 unit, float& medianUs, float& p999Us) = 0;
};
DECLARE_CLASS_IID(IDeviceFacts, 0xE6F500A0, 0x9B134F09, 0x8EAF8ACC, 0x95F00418)

/// What a host should start a unit's device on when it is added; LiveWDF's own apps start on Auto. Units and queries as ILiteFitted.
struct IDeviceStart : Steinberg::FUnknown {
    /// Bit 0: the device or power amp starts on its Lite; bit 1: an amp's preamp does. Below zero: a device without a default.
    virtual Steinberg::int32 PLUGIN_API startsOnLite(Steinberg::int32 unit) = 0;
};
DECLARE_CLASS_IID(IDeviceStart, 0xBF1235AC, 0xECDC4991, 0x9981ADB1, 0xA633CE11)

} // namespace livewdf

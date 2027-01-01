#pragma once

#include <pluginterfaces/base/funknown.h>

/// The sound an instance holds (circuits, Lites, delays, tails), kept and taken back, for a VST3 host in the same process
/// that renders ahead and has to go back. Copy this header, then ask the plugin's IComponent for IStateSnapshot_iid with
/// queryInterface. The pointer lives as long as the plugin instance, whatever it loads.
///
/// A restore leaves the device and its solver plan as they are now, so what plays after it is equivalent, not
/// bit-equal: play a few blocks unheard before the sound counts.
namespace livewdf {

enum class SnapshotResult : Steinberg::int32 {
    ok,
    rejected,    ///< no slots set, nothing in the slot, or since the save a circuit was loaded, the plugin prepared or its state changed size
    unsupported, ///< the instance holds sound that cannot be kept: a late reverb, a capture, polyphase oversampling, a long cab, an instrument
    busy         ///< not now: a load, a switch or a fade is under way, or the slots still wait for their memory; try again at a later block
};

struct IStateSnapshot : Steinberg::FUnknown {
    /// How many slots the instance keeps, 0 at first and 16 at most. On the message thread, as it allocates and the
    /// plugin's timer sizes the slots there: after the first canSnapshot() or save(), and again after a load or a prepare.
    virtual void PLUGIN_API setSlots(Steinberg::int32 count) = 0;
    /// These three on the processing thread, between two process calls. They never allocate or wait. Anything but ok leaves
    /// the instance and the slot as they were.
    virtual SnapshotResult PLUGIN_API canSnapshot() = 0;
    virtual SnapshotResult PLUGIN_API save(Steinberg::int32 slot) = 0;
    /// The knobs stay where they are now, or with `knobs` go back to where they were on their way at the save.
    virtual SnapshotResult PLUGIN_API restore(Steinberg::int32 slot, Steinberg::TBool knobs = false) = 0;
};
DECLARE_CLASS_IID(IStateSnapshot, 0xC4E56ACB, 0xA8B440D2, 0xAB6C6DF4, 0x4B6D00FE)

} // namespace livewdf

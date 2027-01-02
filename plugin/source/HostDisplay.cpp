#include "PluginProcessor.h"

#include "Calibration.h"

namespace livewdf {
namespace {

JUCE_BEGIN_IGNORE_WARNINGS_GCC_LIKE("-Wnon-virtual-dtor")
struct HostDisplay final : juce::VST3ClientExtensions, IEqCurve, ICompressorCurve, ILiteFitted, IDeviceFacts, IDeviceStart, IStateSnapshot {
    explicit HostDisplay(LiveWDFPluginProcessor& p) : processor(p) {}
    int32_t queryIEditController(const Steinberg::TUID iid, void** obj) override { return queryInterface(iid, obj); }
    int32_t queryIAudioProcessor(const Steinberg::TUID iid, void** obj) override { return queryInterface(iid, obj); }

    Steinberg::tresult PLUGIN_API queryInterface(const Steinberg::TUID iid, void** obj) override {
        *obj = Steinberg::FUnknownPrivate::iidEqual(iid, IEqCurve_iid) ? static_cast<IEqCurve*>(this)
            : Steinberg::FUnknownPrivate::iidEqual(iid, ICompressorCurve_iid) ? static_cast<ICompressorCurve*>(this)
            : Steinberg::FUnknownPrivate::iidEqual(iid, ILiteFitted_iid) ? static_cast<ILiteFitted*>(this)
            : Steinberg::FUnknownPrivate::iidEqual(iid, IDeviceFacts_iid) ? static_cast<IDeviceFacts*>(this)
            : Steinberg::FUnknownPrivate::iidEqual(iid, IDeviceStart_iid) ? static_cast<IDeviceStart*>(this)
            : Steinberg::FUnknownPrivate::iidEqual(iid, IStateSnapshot_iid) ? static_cast<void*>(static_cast<IStateSnapshot*>(this)) : nullptr;
        return *obj ? Steinberg::kResultOk : Steinberg::kNoInterface;
    }
    // The processor owns it, not its references.
    Steinberg::uint32 PLUGIN_API addRef() override { return 1; }
    Steinberg::uint32 PLUGIN_API release() override { return 1; }

    // A rig answers for the first device of the kind in its chain.
    template <class Curve>
    Steinberg::uint32 first(Curve& curve, bool (LiveWDFPluginProcessor::*shows)() const noexcept, std::uint32_t (LiveWDFPluginProcessor::*read)(Curve&) noexcept) {
        for (const int unit : processor.chainOrder())
            if (unit == chain::ampSlot || (chain::rig && unit < chain::cabUnit))
                if (auto& slot = processor.slot(unit); (slot.*shows)()) {
                    const auto version = (slot.*read)(curve);
                    return version == 0 ? 0 : version * chain::unitCount + static_cast<Steinberg::uint32>(unit);
                }
        return 0;
    }
    Steinberg::uint32 PLUGIN_API eqCurve(EqCurve& curve) override {
        return first(curve, &LiveWDFPluginProcessor::showsEqCurve, &LiveWDFPluginProcessor::eqCurve);
    }
    Steinberg::uint32 PLUGIN_API compressorCurve(CompressorCurve& curve) override {
        return first(curve, &LiveWDFPluginProcessor::showsCompressorCurve, &LiveWDFPluginProcessor::compressorCurve);
    }
    void PLUGIN_API meters(float& gainReductionDb, float& envelopeDb) override { processor.meters(gainReductionDb, envelopeDb); }
    LiveWDFPluginProcessor* loaded(Steinberg::int32 unit) {
        const bool known = unit == chain::ampSlot || (chain::rig && unit >= 0 && unit < chain::cabUnit);
        return known && processor.slot(unit).hasCircuit() ? &processor.slot(unit) : nullptr;
    }
    Steinberg::int32 PLUGIN_API liteFitted(Steinberg::int32 unit) override {
        const auto* slot = loaded(unit);
        return slot != nullptr ? slot->liteFitted() : 0;
    }
    float PLUGIN_API liteError(Steinberg::int32 unit, Steinberg::int32 preamp) override {
        const auto* slot = loaded(unit);
        return slot != nullptr ? slot->liteError(preamp != 0) : -1.f;
    }
    void PLUGIN_API fullCost(Steinberg::int32 unit, float& medianUs, float& p999Us) override {
        const auto* slot = loaded(unit);
        const auto* option = slot != nullptr ? slot->option() : nullptr;
        medianUs = option != nullptr ? static_cast<float>((option->worstUs + option->powerUs) * Calibration::factor()) : 0.f;
        p999Us = option != nullptr ? static_cast<float>(option->fullP999Us * Calibration::factor()) : 0.f;
    }
    Steinberg::int32 PLUGIN_API startsOnLite(Steinberg::int32 unit) override {
        const auto* slot = loaded(unit);
        const auto* option = slot != nullptr ? slot->option() : nullptr;
        return option != nullptr ? static_cast<Steinberg::int32>(option->start) : -1;
    }
    void PLUGIN_API setSlots(Steinberg::int32 count) override { processor.setSnapshotSlots(count); }
    SnapshotResult PLUGIN_API canSnapshot() override { return processor.canSnapshot(); }
    SnapshotResult PLUGIN_API save(Steinberg::int32 slot) override { return processor.saveSnapshot(slot); }
    SnapshotResult PLUGIN_API restore(Steinberg::int32 slot, Steinberg::TBool knobs) override { return processor.restoreSnapshot(slot, knobs != 0); }

    LiveWDFPluginProcessor& processor;
};
JUCE_END_IGNORE_WARNINGS_GCC_LIKE

} // namespace

std::unique_ptr<juce::VST3ClientExtensions> makeHostDisplay(LiveWDFPluginProcessor& processor) {
    return std::make_unique<HostDisplay>(processor);
}

} // namespace livewdf

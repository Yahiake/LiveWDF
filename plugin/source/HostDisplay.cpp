#include "PluginProcessor.h"

namespace livewdf {
namespace {

JUCE_BEGIN_IGNORE_WARNINGS_GCC_LIKE("-Wnon-virtual-dtor")
struct HostDisplay final : juce::VST3ClientExtensions, IEqCurve {
    explicit HostDisplay(LiveWDFPluginProcessor& p) : processor(p) {}
    int32_t queryIEditController(const Steinberg::TUID iid, void** obj) override { return queryInterface(iid, obj); }
    int32_t queryIAudioProcessor(const Steinberg::TUID iid, void** obj) override { return queryInterface(iid, obj); }

    Steinberg::tresult PLUGIN_API queryInterface(const Steinberg::TUID iid, void** obj) override {
        const bool ours = Steinberg::FUnknownPrivate::iidEqual(iid, IEqCurve_iid);
        *obj = ours ? static_cast<IEqCurve*>(this) : nullptr;
        return ours ? Steinberg::kResultOk : Steinberg::kNoInterface;
    }
    // The processor owns it, not its references.
    Steinberg::uint32 PLUGIN_API addRef() override { return 1; }
    Steinberg::uint32 PLUGIN_API release() override { return 1; }

    // A rig answers for the first EQ in its chain.
    Steinberg::uint32 PLUGIN_API eqCurve(EqCurve& curve) override {
        for (const int unit : processor.chainOrder())
            if (unit == chain::ampSlot || (chain::rig && unit < chain::cabUnit))
                if (auto& slot = processor.slot(unit); slot.showsEqCurve()) {
                    const auto version = slot.eqCurve(curve);
                    return version == 0 ? 0 : version * chain::unitCount + static_cast<Steinberg::uint32>(unit);
                }
        return 0;
    }

    LiveWDFPluginProcessor& processor;
};
JUCE_END_IGNORE_WARNINGS_GCC_LIKE

} // namespace

std::unique_ptr<juce::VST3ClientExtensions> makeHostDisplay(LiveWDFPluginProcessor& processor) {
    return std::make_unique<HostDisplay>(processor);
}

} // namespace livewdf

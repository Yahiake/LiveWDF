#pragma once

#include "FittedRate.h"
#include "LitePlayer.h"

#include <array>
#include <limits>
#include <string>

namespace wdf {
enum class PotTaper;
namespace json { struct Value; }
}

namespace livewdf {

/// A knob whose pot changed taper or turned round after its Lite was fitted, while the circuit stayed the same:
/// the Lite plays the position that put the wiper where it is now on the pot it was fitted with.
class PotChange {
public:
    static PotChange read(const wdf::json::Value& knob);
    float fittedPosition(float position) noexcept;

private:
    wdf::PotTaper taper_{}, fittedTaper_{};
    double mid_ = 0., fittedMid_ = 0.;
    bool reversed_ = false, changed_ = false;
    float played_ = std::numeric_limits<float>::quiet_NaN(), fitted_ = 0.f;
};

/// The error against Full a Lite's file states (litefit::LiteError), -1 when it states none or nonsense.
float statedLiteError(const std::string& json);

/// Hundreds of KB: a load keeps its models on the heap, since loads run on worker threads with 1 MB of stack on Android.
class SuperSimplePowerAmp : public LitePlayer<double, desktopLiteLimits> {
public:
    bool load(const std::string& json, double rate = fittedRate);
    int knobIndex(const std::string& name) const noexcept;
    void setKnob(int index, float position) noexcept {
        LitePlayer::setKnob(index, potChanges_[static_cast<size_t>(index)].fittedPosition(position));
    }
    bool fitWarped = false;  // fitted to a card with the 1x warp still in, so it plays behind the correction

private:
    std::array<std::string, maxKnobs> knobNames_{};
    std::array<PotChange, maxKnobs> potChanges_{};
};

} // namespace livewdf

#pragma once

#include "DynamicsLight.h"
#include "SuperSimplePowerAmp.h"
#include "format/Json.h"

#include <cmath>

#include <memory>
#include <string>
#include <utility>
#include <variant>

namespace livewdf {

/// One profile section's Light model. A series section's layers play the samples after its cut; a sidechain
/// section drives its control rail from its sense pin.
class SectionModel {
public:
    /// A profile measured further from its circuit than this is left on Full by Auto while Full fits.
    static constexpr double maxMelP50 = .30, maxLevelDb = 2.0;
    static bool imprecise(const std::string& json) {
        wdf::json::Value root;
        std::string error;
        const auto& precision = wdf::json::Value::parse(json, root, error) ? std::as_const(root)["precision"] : root;
        return precision["mel_p50"].asDouble() > maxMelP50 || std::abs(precision["level_db"].asDouble()) > maxLevelDb;
    }
    bool load(const std::string& type, const std::string& json, double rate) {
        if (type == "dynamics")
            return loadAs<DynamicsLight>(json, rate);
        return loadAs<SuperSimplePowerAmp>(json, rate);
    }
    void reset() noexcept { std::visit([](auto& model) { model.reset(); }, model_); }
    int knobIndex(const std::string& name) const noexcept {
        return std::visit([&](const auto& model) { return model.knobIndex(name); }, model_);
    }
    void setKnob(int index, float position) noexcept {
        std::visit([=](auto& model) { model.setKnob(index, position); }, model_);
    }
    void process(float* samples, int frames) noexcept {
        if (auto* series = layers())
            series->process(samples, frames);
    }
    SuperSimplePowerAmp* layers() noexcept { return std::get_if<SuperSimplePowerAmp>(&model_); }
    DynamicsLight* sidechain() noexcept { return std::get_if<DynamicsLight>(&model_); }

private:
    std::variant<SuperSimplePowerAmp, DynamicsLight> model_;

    template <typename Model>
    bool loadAs(const std::string& json, double rate) {
        const auto model = std::make_unique<Model>();
        if (!model->load(json, rate))
            return false;
        model_ = std::move(*model);
        return true;
    }
};

} // namespace livewdf

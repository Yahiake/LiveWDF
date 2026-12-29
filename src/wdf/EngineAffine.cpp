#include "wdf/Engine.h"

#include <algorithm>
#include <array>
#include <map>
#include <numbers>

namespace wdf {

int Engine::mixedAffineBlock() const noexcept {
    for (size_t b = 0; b < std::min(newtonBlocks_.size(), static_cast<size_t>(blockCount_)); ++b) {
        const auto& block = newtonBlocks_[b];
        // Reconstructing the original voltages costs more than removing a
        // single row in a large coupled block. Skip small reductions.
        if (!block.linearReduction || block.linearDevices.empty() || block.reducedPorts.size() < 3 ||
            block.linearDevices.size() * 8 < block.ports.size())
            continue;
        const auto linear = [&](int index) {
            const auto& dev = rootDevices_[static_cast<size_t>(index)];
            return dev.kind == DeviceKind::OpAmp && !opAmps_[dev.compIndex].hasClassABOutput() &&
                   !opAmps_[dev.compIndex].softRails;
        };
        const auto reduced = [&](int index) {
            const auto kind = rootDevices_[static_cast<size_t>(index)].kind;
            return kind == DeviceKind::Diode || kind == DeviceKind::Bjt ||
                   kind == DeviceKind::Jfet || kind == DeviceKind::Mosfet;
        };
        if (std::all_of(block.linearDevices.begin(), block.linearDevices.end(), linear) &&
            std::all_of(block.reducedDevices.begin(), block.reducedDevices.end(), reduced))
            return static_cast<int>(b);
    }
    return -1;
}

bool Engine::canPrepareMixedAffineReduction(size_t inputSource) const noexcept {
    return !hasAdjustedLiveTransfer() && plays(route::closed) && inputSource < circuit_.src.size() &&
           mixedAffineBlock() >= 0;
}

std::optional<Engine::MixedAffineSetup> Engine::captureMixedAffineSetup(size_t inputSource) const {
    MixedAffineSetup setup(*this, circuit_);
    return captureMixedAffineSetup(setup, inputSource) ? std::optional(std::move(setup)) : std::nullopt;
}

bool Engine::captureMixedAffineSetup(MixedAffineSetup& setup, size_t inputSource) const noexcept {
    auto& circuit = setup.circuit_;
    if (!canPrepareMixedAffineReduction(inputSource) || setup.transfer_.size() != Z_.size() || circuit.res.size() != circuit_.res.size()
        || circuit.pots.size() != circuit_.pots.size() || circuit.varRes.size() != circuit_.varRes.size())
        return false;
    for (size_t i = 0; i < circuit_.res.size(); ++i)
        circuit.res[i].value = circuit_.res[i].value;
    for (size_t i = 0; i < circuit_.pots.size(); ++i)
        circuit.pots[i].position = circuit_.pots[i].position;
    for (size_t i = 0; i < circuit_.varRes.size(); ++i)
        circuit.varRes[i].position = circuit_.varRes[i].position;
    setup.owner_ = this;
    setup.rate_ = fs_;
    setup.input_ = inputSource;
    setup.gridCurrent_ = gridCurrent_;
    setup.revision_ = linearRebuilds();
    std::copy(Z_.begin(), Z_.end(), setup.transfer_.begin());
    return true;
}

void Engine::MixedAffineSetup::build(std::optional<std::span<const unsigned>> cachedMasks) {
    plans_.clear();
    Engine engine(circuit_, rate_, gridCurrent_);
    if (engine.Z_ != transfer_ || !engine.canPrepareMixedAffineReduction(input_))
        return;
    if (cachedMasks)
        engine.compileMixedAffinePlans(*cachedMasks);
    else
        engine.prepareMixedAffineReduction(input_);
    // On a multi-block root a failed reduction costs a block solve on top. Fast uses the
    // reduction there only if replaying the calibration never fails one and saves evaluations.
    // The replay leaves solver state in the plans, so they are copied before it.
    plans_ = engine.newtonBlocks_[static_cast<size_t>(engine.mixedAffineBlock())].alternateLinearSlopes;
    if (engine.blockCount_ > 1) {
        long long plain = 0, reduced = 0;
        engine.reset();
        engine.measureAffineSlopes(input_, 0.36, kFastLiveTolerance, &plain);
        engine.reset();
        engine.mixedAffineHolds_ = true;
        const long long tried = engine.mixedAffineAttempts_, held = engine.mixedAffineAccepted_;
        engine.measureAffineSlopes(input_, 0.36, kFastLiveTolerance, &reduced);
        holds_ = engine.mixedAffineAttempts_ - tried == engine.mixedAffineAccepted_ - held && reduced < 0.9 * plain;
    }
}

std::vector<unsigned> Engine::MixedAffineSetup::slopeMasks() const {
    std::vector<unsigned> masks;
    masks.reserve(plans_.size());
    for (const auto& plan : plans_)
        masks.push_back(plan.linearSlopeMask);
    return masks;
}

bool Engine::installMixedAffineSetup(MixedAffineSetup& setup) {
    if (setup.owner_ != this || setup.revision_ != linearRebuilds() || setup.rate_ != fs_ ||
        !canPrepareMixedAffineReduction(setup.input_) || setup.transfer_ != Z_)
        return false;
    auto& live = newtonBlocks_[static_cast<size_t>(mixedAffineBlock())].alternateLinearSlopes;
    if (!std::equal(live.begin(), live.end(), setup.plans_.begin(), setup.plans_.end(),
                    [](const auto& a, const auto& b) { return a.linearSlopeMask == b.linearSlopeMask; })) {
        ++mixedAffineRevision_;
        circuitPlanRevision_ = -1; // Reprice against the new Fast Live baseline.
    }
    live.swap(setup.plans_);
    mixedAffineHolds_ = setup.holds_;
    return true;
}

size_t Engine::prepareMixedAffineReduction(size_t inputSource, double peakVolts) {
    for (auto& block : newtonBlocks_)
        block.alternateLinearSlopes.clear();
    if (!canPrepareMixedAffineReduction(inputSource) ||
        !(peakVolts > 0.0) || !std::isfinite(peakVolts * 8.0))
        return 0;
    const int index = mixedAffineBlock();
    auto& block = newtonBlocks_[static_cast<size_t>(index)];

    Engine calibration(circuit_, fs_, gridCurrent_);
    if (calibration.mixedAffineBlock() != index ||
        calibration.newtonBlocks_[static_cast<size_t>(index)].linearDevices != block.linearDevices)
        return 0;
    auto patterns = calibration.measureAffineSlopes(inputSource, peakVolts);
    std::stable_sort(patterns.begin(), patterns.end(),
        [](const auto& a, const auto& b) { return a.second > b.second; });
    std::vector<unsigned> masks;
    for (const auto& [mask, count] : patterns) {
        if (count < 16)
            break;
        masks.push_back(mask);
    }
    compileMixedAffinePlans(masks);
    return block.alternateLinearSlopes.size();
}

void Engine::compileMixedAffinePlans(std::span<const unsigned> masks) {
    auto& block = newtonBlocks_[static_cast<size_t>(mixedAffineBlock())];
    const size_t width = block.linearDevices.size();
    const unsigned validBits = width == 32 ? ~0u : (1u << width) - 1u;
    for (const unsigned mask : masks) {
        if (block.alternateLinearSlopes.size() == planLimit)
            break;
        if ((mask & ~validBits) != 0)
            continue;
        NewtonBlock plan;
        plan.devices = block.devices;
        if (solver::RootLinearPlan::build(plan, rootDevices_.data(), Z_.data(), K_,
                                         comp_, opAmps_, ctrlResValues_, fs_, mask))
            block.alternateLinearSlopes.emplace_back(std::move(plan));
    }
}

std::vector<std::pair<unsigned, int>> Engine::measureAffineSlopes(size_t inputSource, double peakVolts, double tol,
                                                                 long long* evaluations) {
    const int index = mixedAffineBlock();
    if (index < 0)
        return {};
    const auto& block = newtonBlocks_[static_cast<size_t>(index)];
    std::vector<double> sources = dcValues_;
    for (const auto& source : circuit_.isrc)
        sources.push_back(source.dc);
    std::vector<double> previous(opAmpVp_.size());
    std::map<unsigned, int> counts;
    constexpr std::array levels{0.0, 1.0 / 24.0, 1.0 / 6.0, 1.0 / 3.0, 1.0, 2.0, 4.0, 8.0};
    constexpr int segment = 1024;
    for (int i = 0; i < segment * static_cast<int>(levels.size()); ++i) {
        leaveStoppedBuild();
        const double t = static_cast<double>(i % segment) / segment;
        const double envelope = std::min({1.0, 12.0 * t, 12.0 * (1.0 - t)});
        const double phase = 2.0 * std::numbers::pi * i / fs_;
        const double signal = 0.6 * std::sin(137.0 * phase) + 0.27 * std::sin(701.0 * phase) +
                              0.13 * std::sin(1921.0 * phase);
        sources[inputSource] = dcValues_[inputSource] + peakVolts * levels[i / segment] * envelope * signal;
        std::copy(opAmpVp_.begin(), opAmpVp_.end(), previous.begin());
        step(sources, kDefaultMaxIterations, tol);
        if (evaluations)
            *evaluations += deviceEvals_;
        if (lastStateRejected() || !lastConverged())
            continue;
        unsigned mask = 0;
        for (size_t d = 0; d < block.linearDevices.size(); ++d) {
            const auto& dev = rootDevices_[static_cast<size_t>(block.linearDevices[d])];
            const auto ci = dev.compIndex;
            const int o = dev.portBase;
            double derivative = 0.0;
            OpAmpEngineLaw::sourceVoltage(opAmps_[ci], vv_[o + 1] - vv_[o + 2], previous[ci],
                opAmpAlpha_[ci], opAmpMaxDv_[ci], false, &derivative);
            if (derivative != 0.0)
                mask |= 1u << d;
        }
        ++counts[mask];
    }
    return {counts.begin(), counts.end()};
}

}  // namespace wdf

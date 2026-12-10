#include <catch2.hpp>

#include <cmath>
#include <limits>

#include "devices/OpAmp.h"

// Op-amp model and one-port root: the PedalKernel contract.
//
// The three-port engine path is tested in tests/engine/test_opamp_engine.cpp.
// These tests pin the model cards and the standalone `OpAmpRoot` ordering:
// gain -> GBW lowpass -> optional soft clip -> rail clamp -> slew limit.

namespace {
constexpr double kFs = 48000.0;
constexpr double kPi = 3.14159265358979323846;

double drive(wdf::OpAmpRoot& root, double a) {
    const double b = root.process(a, 10000.0);
    return 0.5 * (a + b);
}
}  // namespace

TEST_CASE("OP275 audio pole matches the measured open-loop gain", "[opamp][model]") {
    const auto model = wdf::OpAmpModel::fromType(wdf::OpAmpType::Op275);
    const double poleHz = wdf::OpAmpEngineLaw::alpha(model, kFs) * kFs / (2.0 * kPi);
    const double gain = model.openLoopGain / std::hypot(1.0, 15309.059 / poleHz);
    CHECK(20.0 * std::log10(gain) == Approx(60.115).margin(0.01)); // ADI Rev. C, TPC 4
    CHECK(model.gbw == Approx(9.0e6)); // Unity-gain crossover
}

TEST_CASE("MCI2001 card reproduces its published 600 ohm output rating", "[opamp][model]") {
    const auto type = wdf::opAmpTypeFromString("MCI-2001");
    REQUIRE(std::string_view(wdf::opAmpTypeName(type)) == "MCI2001");
    const auto m = wdf::OpAmpModel::fromType(type);
    CHECK(20 * std::log10(m.openLoopGain) == Approx(90.0));
    CHECK(m.gbw / std::pow(10.0, 50.0 / 20.0) == Approx(20000.0));
    CHECK(m.slewRate == Approx(2.3));
    const double loadedPeak = m.railHigh() * 600.0 / (600.0 + m.outputImpedance);
    CHECK(10 * std::log10(loadedPeak * loadedPeak / (2.0 * 600.0 * 0.001)) == Approx(24.0).margin(0.01));
    CHECK(wdf::opAmpSupplyMax(type) == 50.0);
}

TEST_CASE("opamp GBW lowpass coefficient is gain dependent and Nyquist safe", "[opamp][gbw]") {
    const auto tl072 = wdf::OpAmpModel::fromType(wdf::OpAmpType::Tl072);
    const double lowGain = tl072.gbwCoeff(10.0, kFs);
    const double highGain = tl072.gbwCoeff(1000.0, kFs);
    REQUIRE(lowGain > highGain);  // higher gain -> lower closed-loop bandwidth
    REQUIRE(lowGain > 0.0);
    REQUIRE(highGain > 0.0);
    // f_cl >= fs/2 is transparent.
    REQUIRE(tl072.gbwCoeff(0.5, kFs) == Approx(1.0));
    REQUIRE(tl072.gbwCoeff(1.0, kFs) == Approx(1.0));
}

TEST_CASE("opamp signed bounds allow positive single-supply headroom", "[opamp][model]") {
    auto model = wdf::OpAmpModel::fromType(wdf::OpAmpType::M5218Al);
    model.setVRailBounds(1.5, 7.5);
    CHECK(model.evalStatic(-0.1) == 1.5);
    CHECK(model.evalStatic(0.1) == 7.5);
    CHECK(model.evalStatic(4.5 / model.openLoopGain) == Approx(4.5));
}

TEST_CASE("MiSTer class-AB stage has a small-signal slope and bounded drive", "[opamp][model][class-ab]") {
    const auto model = wdf::OpAmpModel::fromType(wdf::OpAmpType::Lm741);
    REQUIRE(model.valid());
    double slope = 0.0;
    CHECK(model.outputCurrent(0.0, slope) == 0.0);
    CHECK(slope == Approx(1.0 / model.outputImpedance));
    CHECK(model.outputCurrent(1.0, slope) == Approx(25e-3));
    CHECK(slope == 0.0);
    CHECK(model.outputCurrent(-1.0, slope) == Approx(-25e-3));
    CHECK(slope == 0.0);

    double unused = 0.0;
    const double below = model.outputCurrent(0.13 - 1e-6, unused);
    const double above = model.outputCurrent(0.13 + 1e-6, unused);
    model.outputCurrent(0.13, slope);
    CHECK(slope == Approx((above - below) / 2e-6).epsilon(1e-7));
}

TEST_CASE("opamp LM308 slew limits a step to the datasheet rate", "[opamp][slew]") {
    auto model = wdf::OpAmpModel::fromType(wdf::OpAmpType::Lm308);
    model.setVRails(100.0, 100.0);
    auto root = wdf::OpAmpRoot::nonInverting(model, 1.0);
    root.setSampleRate(kFs);

    for (int i = 0; i < 100; ++i) {
        root.setVp(0.0);
        drive(root, 0.0);
    }
    root.setVp(10.0);
    const double v1 = drive(root, 0.0);
    const double maxDv = 0.3e6 / kFs;  // 6.25 V per sample
    REQUIRE(v1 == Approx(maxDv).epsilon(1e-9));
    REQUIRE(v1 < 10.0);

    // It takes ceil(10/6.25) = 2 samples to reach the target.
    const double v2 = drive(root, 0.0);
    REQUIRE(v2 == Approx(10.0).epsilon(1e-9));
}

TEST_CASE("opamp soft clip limits feedback-diode output without hard corners", "[opamp][softclip]") {
    auto model = wdf::OpAmpModel::fromType(wdf::OpAmpType::Tl072);
    model.gbw = 1.0e9;
    model.slewRate = 1.0e6;
    model.setVRails(100.0, 100.0);

    auto root = wdf::OpAmpRoot::nonInverting(model, 10.0);
    root.setSampleRate(kFs);
    root.setSoftClip(0.7);
    root.setVp(1.0);  // target 10 V, tanh-limited toward 0.7 V

    const double v = drive(root, 0.0);
    REQUIRE(v > 0.69);
    REQUIRE(v < 0.71);
}

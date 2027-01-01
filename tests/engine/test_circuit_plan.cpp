#include <catch2.hpp>
#include "format/LiveWDFFile.h"
#include "format/ControlGroups.h"
#include "format/PortImpedance.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <numbers>
#include <random>
#include <set>

#include "wdf/Engine.h"

TEST_CASE("Packed Preview drive follows the sparse drive through factory knob turns",
          "[engine][circuit-plan][packed-drive]") {
    struct Engine : wdf::Engine {
        using wdf::Engine::Engine;
        void disablePackedDrive() { packedDrive_ = {}; }
        void useNodeTransfer() { affineNodes_ = {}; }
        bool hasScatteredShortPanel() const {
            return std::ranges::any_of(packedDrive_.panels, [&](const auto& panel) {
                const auto* nodes = packedDrive_.nodes.data() + panel.rowStart;
                return panel.width == wdf::detail::smallDrivePanelWidth &&
                       nodes[panel.width - 1] != nodes[0] + panel.width - 1;
            });
        }
    };
    const bool scattered = GENERATE(false, true);
    const auto file = scattered ? "schematics/amps/EVH 5150 III 100S Stealth.livewdf"
                                : "schematics/studio/eq/SSL 4000 E 82E242 Black EQ.livewdf";
    wdf::LiveWDFDocument document;
    std::string error;
    REQUIRE(document.loadFromFile(file, error));
    if (scattered) {
        wdf::LiveWDFDocument preamp;
        REQUIRE(document.makePreampDocument(preamp, error));
        document = std::move(preamp);
    }
    const auto circuit = wdf::circuitWithPortImpedances(document);
    const auto source = std::ranges::find(circuit.src, document.inputId(), &wdf::Src::name);
    REQUIRE(source != circuit.src.end());
    const size_t input = source - circuit.src.begin();
    Engine preview(circuit, 48000.);
    const int output = preview.nodeIndex(document.outputNet());
    preview.prepareLiveControls();
    preview.prepareCircuitPlan();
    preview.prepareRoutes(input, output, wdf::route::forMode(wdf::route::Mode::previewLive), false, document.previewPeakVolts(), false);
    preview.useRoutes(wdf::route::Mode::preview);
    preview.useNodeTransfer();
    REQUIRE(preview.hasPackedDrivePlan());
    if (scattered)
        REQUIRE(preview.hasScatteredShortPanel());
    Engine reference = preview;
    reference.disablePackedDrive();
    auto sources = preview.dcValues();

    wdf::Engine::LiveTransferSetup stale(circuit);
    for (int sample = 0; sample < 256; ++sample) {
        CAPTURE(sample);
        if (sample >= 128 && sample % 8 == 0) {
            const std::vector<std::pair<int, double>> knob{{0, .35 + .25 * std::abs(std::sin(.05 * sample))}};
            REQUIRE(preview.setLiveControls(knob, {}));
            REQUIRE(reference.setLiveControls(knob, {}));
            REQUIRE(preview.hasAdjustedLiveTransfer());
            REQUIRE(preview.hasPackedDrivePlan());
            if (sample == 128) {
                REQUIRE(preview.captureLiveTransferSetup(stale, false));
                stale.build(input);
                REQUIRE(preview.canInstallLiveTransferSetup(stale));
            } else {
                REQUIRE_FALSE(preview.canInstallLiveTransferSetup(stale));
            }
        }
        sources[input] = document.previewPeakVolts() * .4 * std::sin(.13 * sample);
        REQUIRE(preview.step(sources, 60, wdf::Engine::kFastLiveTolerance) ==
                reference.step(sources, 60, wdf::Engine::kFastLiveTolerance));
        REQUIRE_FALSE(preview.lastStateRejected());
    }

    wdf::Engine::LiveTransferSetup settled(circuit);
    REQUIRE(preview.captureLiveTransferSetup(settled, false));
    settled.build(input);
    settled.prepareRoutes(input, output, wdf::route::forMode(wdf::route::Mode::previewLive), false, document.previewPeakVolts(), false);
    const auto waves = preview.capacitorStates();
    REQUIRE(preview.installLiveTransferSetup(settled));
    REQUIRE(preview.capacitorStates() == waves);
    REQUIRE(preview.hasPackedDrivePlan());
    preview.useNodeTransfer();
    reference = preview;
    reference.disablePackedDrive();
    for (int sample = 0; sample < 128; ++sample) {
        sources[input] = document.previewPeakVolts() * .4 * std::sin(.17 * sample);
        REQUIRE(preview.step(sources, 60, wdf::Engine::kFastLiveTolerance) ==
                reference.step(sources, 60, wdf::Engine::kFastLiveTolerance));
        REQUIRE_FALSE(preview.lastStateRejected());
    }
    REQUIRE(preview.setPotPosition(0, .8));
    REQUIRE_FALSE(preview.hasPackedDrivePlan());
}

TEST_CASE("Compiled loaded BJT predictor retains the full law through clipping and recovery", "[engine][circuit-plan]") {
    wdf::Circuit c;
    c.addSrc("vcc", "0", 5.0);
    c.addSrc("in", "0", 0.65);
    c.addRes("in", "b", 4700);
    c.addRes("vcc", "c", 3300);
    c.addRes("e", "0", 220);
    c.addBjt("c", "b", "e", wdf::findBjtByName("2N3904")->model, "Q1");
    c.addDiode("b", "c", wdf::DiodeModel(2.1e-12, 1.8, 2.0), "D1");
    wdf::Engine compiled(c, 48000.0), reference(c, 48000.0);
    compiled.prepareCircuitPlan();
    compiled.useRoutes(compiled.mode(), compiled.routes() | wdf::route::plan);
    constexpr double tolerance = 1e-7;
    long long hitsBeforeRecovery = 0;
    for (int n = 0; n < 1024; ++n) {
        const double amplitude = n >= 256 && n < 768 ? 1.5 : 1e-5;
        const double inputs[] = {5., 0.65 + amplitude * std::sin(n * 0.07)};
        const auto hits = compiled.circuitPlanHits();
        const auto& expected = reference.step(inputs, 2, 60, 1e-9);
        const auto& actual = compiled.step(inputs, 2, 60, tolerance);
        REQUIRE_FALSE(reference.lastStateRejected());
        REQUIRE_FALSE(compiled.lastStateRejected());
        for (size_t i = 0; i < actual.size(); ++i)
            REQUIRE(actual[i] == Approx(expected[i]).margin(2e-6));
        if (compiled.circuitPlanHits() != hits)
            REQUIRE(compiled.lastResidual() <= tolerance);
        if (n == 255)
            REQUIRE(compiled.circuitPlanHits() > 0);
        if (n == 767)
            hitsBeforeRecovery = compiled.circuitPlanHits();
    }
    REQUIRE(compiled.circuitPlanHits() > hitsBeforeRecovery);
    REQUIRE(compiled.circuitPlanAttempts() > compiled.circuitPlanHits());
    const auto attempts = compiled.circuitPlanAttempts();
    compiled.useRoutes(compiled.mode(), compiled.routes() & ~wdf::route::plan);
    compiled.step(compiled.dcValues());
    REQUIRE(compiled.circuitPlanAttempts() == attempts);
}

TEST_CASE("Screened worker plans follow switch revisions without replacing live state", "[engine][circuit-plan]") {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.0);
    c.addRes("in", "out", 1000, "feed");
    c.addRes("out", "0", 10000);
    c.addCap("out", "0", 10e-9);
    wdf::Engine live(c, 48000), peer(c, 48000);
    wdf::Engine::LiveTransferSetup stale(c), updated(c), different(c);
    REQUIRE(live.captureLiveTransferSetup(stale, true));
    stale.build(0);
    REQUIRE(live.setResistance("feed", 2000));
    REQUIRE_FALSE(live.installLiveTransferSetup(stale));

    REQUIRE(live.captureLiveTransferSetup(updated, true));
    REQUIRE(peer.captureLiveTransferSetup(different, true));
    updated.build(0);
    different.build(0);
    // Different control positions cannot be used as a paired timing comparison.
    REQUIRE_FALSE(updated.screenCircuitPlan(different, 0, live.nodeIndex("out")));
    const double one = 1.0;
    live.step(&one, 1);
    const auto states = live.capacitorStates();
    const auto revision = live.linearRebuilds();
    REQUIRE(live.installLiveTransferSetup(updated));
    REQUIRE(live.circuitPlanPrepared());
    REQUIRE(live.capacitorStates() == states);
    REQUIRE(live.linearRebuilds() == revision);
    REQUIRE_FALSE(live.installLiveTransferSetup(updated));
}

TEST_CASE("Prepared op-amp roots follow physical rails and pole memory across solver changes",
          "[engine][circuit-plan][opamp]") {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.0);
    c.addRes("in", "inv1", 10000);
    c.addRes("out1", "inv1", 33000);
    c.addRes("out1", "inv2", 10000);
    c.addRes("out2", "inv2", 22000);
    c.addRes("out2", "inv1", 330000);
    c.addCap("out2", "inv2", 100e-12);
    c.addRes("out2", "0", 10000);
    auto model = wdf::OpAmpModel::fromType(wdf::OpAmpType::Tl072);
    model.setVRails(5.0, 5.0);
    c.addOpAmp("out1", "inv1", "0", "0", "0", model, "U1");
    c.addOpAmp("out2", "inv2", "0", "0", "0", model, "U2");

    wdf::Engine compiled(c, 48000), reference(c, 48000);
    compiled.prepareCircuitPlan();
    REQUIRE(compiled.hasAffineRootPlan());
    compiled.useRoutes(compiled.mode(), compiled.routes() | wdf::route::plan);
    const auto out = compiled.nodeIndex("out2");
    double peak = 0.0;
    long long hitsBeforeRecovery = 0, attemptsWhileDisabled = 0;
    for (int n = 0; n < 2048; ++n) {
        if (n == 1024 || n == 1536) {
            reference.setAllOpAmpSoftRails(n == 1024);
            compiled.setAllOpAmpSoftRails(n == 1024);
        }
        if (n == 1280 || n == 1408)
            compiled.useRoutes(compiled.mode(), n == 1408 ? compiled.routes() | wdf::route::plan : compiled.routes() & ~wdf::route::plan);
        const double amplitude = (n >= 512 && n < 1024) ? 1.6 : 0.02;
        const double input = amplitude * std::sin(0.026 * n);
        const auto& expected = reference.step(&input, 1);
        const auto& actual = compiled.step(&input, 1, 60, wdf::Engine::kFastLiveTolerance);
        REQUIRE_FALSE(reference.lastStateRejected());
        REQUIRE_FALSE(compiled.lastStateRejected());
        for (size_t node = 0; node < actual.size(); ++node)
            REQUIRE(actual[node] == Approx(expected[node]).margin(2e-6));
        peak = std::max(peak, std::abs(expected[out]));
        if (n == 511)
            REQUIRE(compiled.affineRootHits() > 0);
        if (n == 1023) {
            hitsBeforeRecovery = compiled.affineRootHits();
            REQUIRE(compiled.affineRootAttempts() > hitsBeforeRecovery);
        }
        if (n == 1279)
            attemptsWhileDisabled = compiled.affineRootAttempts();
        if (n == 1407)
            REQUIRE(compiled.affineRootAttempts() == attemptsWhileDisabled);
    }
    REQUIRE(peak > 4.9);
    REQUIRE(compiled.affineRootHits() > hitsBeforeRecovery);
}

TEST_CASE("Enabling a circuit plan preserves hysteresis through positive feedback",
          "[engine][circuit-plan][opamp]") {
    const bool coupled = GENERATE(false, true);
    for (const double initial : {-1.0, 1.0}) {
        CAPTURE(initial, coupled);
        wdf::Circuit c;
        c.addSrc("in", "0", initial);
        c.addRes("positive", "0", 1000);
        c.addRes("out", "0", 10000);
        auto model = wdf::OpAmpModel::fromType(wdf::OpAmpType::Tl072);
        model.setVRails(5.0, 5.0);
        if (!coupled) {
            c.addRes("out", "positive", 19000);
        } else {
            c.addRes("out2", "positive", 4000);
            c.addRes("out", "positive2", 4000);
            c.addRes("positive2", "0", 1000);
            c.addRes("out2", "0", 10000);
            c.addOpAmp("out2", "0", "positive2", "0", "0", model, "U2");
        }
        c.addOpAmp("out", "in", "positive", "0", "0", model, "U1");
        wdf::Engine candidate(c, 48000), reference(c, 48000);
        const int out = reference.nodeIndex("out");
        candidate.prepareCircuitPlan();
        REQUIRE_FALSE(candidate.prepareAffineNodePreview(0, out));
        for (int n = 0; n < 512; ++n) {
            candidate.useRoutes(candidate.mode(), n >= 128 ? candidate.routes() | wdf::route::plan : candidate.routes() & ~wdf::route::plan);
            double input = 0.0;
            if (n < 32)
                input = initial;
            else if (n >= 256 && n < 288)
                input = -initial;
            const auto expected = reference.step(&input, 1, 60, wdf::Engine::kFastLiveTolerance)[out];
            const auto actual = candidate.step(&input, 1, 60, wdf::Engine::kFastLiveTolerance)[out];
            REQUIRE(actual == Approx(expected).margin(2e-6));
            if (n == 255)
                REQUIRE(actual * initial < -4.8);
            if (n == 511)
                REQUIRE(actual * initial > 4.8);
        }
    }
}

TEST_CASE("Loaded junction preview derives antiparallel devices from their ports and cards", "[engine][circuit-plan]") {
    wdf::Circuit c;
    c.addSrc("signal", "0", 0.0);
    c.addRes("signal", "junction", 2200);
    c.addCap("junction", "0", 8.2e-9);
    c.addDiode("junction", "0", wdf::DiodeModel(2e-12, 1.1, 4.0), "left");
    c.addDiode("0", "junction", wdf::DiodeModel(1e-9, 1.6, 12.0), "right");
    for (double fs : {44100.0, 96000.0}) {
        wdf::Engine preview(c, fs), exact(c, fs);
        REQUIRE(preview.prepareLoadedJunctionPreview(0, false));
        const int tap = exact.nodeIndex("junction");
        for (int i = 0; i < 512; ++i) {
            if (i == 32) {
                REQUIRE(preview.loadedJunctionAttempts() == 0);
                preview.useRoutes(wdf::route::Mode::preview);
            }
            const double src = 3.0 * std::sin(i * .08);
            const auto& a = exact.step(&src, 1, 60, 1e-9);
            const auto& b = preview.step(&src, 1, 60, 1e-9);
            REQUIRE(b[tap] == Approx(a[tap]).margin(3e-4));
        }
        REQUIRE(preview.loadedJunctionHits() == 480);
    }
}

TEST_CASE("A diode pair around a clipping op-amp plays from its table, corrected only at the rails, while a knob moves", "[engine][circuit-plan]") {
    struct Engine : wdf::Engine {
        using wdf::Engine::Engine;
        void tabulate() {
            bool unused;
            REQUIRE(buildLoadedJunctionPlan({false}, {}, false, unused));
            prepareBlockTables(loadedJunction_);
        }
    };
    wdf::Circuit c;
    c.addSrc("in", "0", 0.0);
    auto amp = wdf::OpAmpModel::fromType(wdf::OpAmpType::Tl072);
    amp.setVRails(4.5, 4.5);
    c.addOpAmp("out", "minus", "in", "0", "0", amp);
    c.addRes("minus", "0", 4700.0);
    c.addPot("minus", "out", "0", 500e3, .5, wdf::PotTaper::Linear, "DRIVE");
    c.addDiode("minus", "out", wdf::DiodeModel(2.5e-9, 1.75, .6));
    c.addDiode("out", "minus", wdf::DiodeModel(2.5e-9, 1.75, .6));
    Engine table(c, 48000.0), exact(c, 48000.0);
    for (auto* engine : {&table, &exact}) engine->prepareLiveControls();
    table.tabulate();
    table.useRoutes(wdf::route::Mode::preview);
    const int out = exact.nodeIndex("out");
    for (int n = 0; n < 2048; ++n) {
        if (n == 1024) REQUIRE(table.junctionCorrections() == 0);
        if (n % 64 == 0)
            for (auto* engine : {&table, &exact}) REQUIRE(engine->setLiveControls({{0, .1 + .8 * n / 2048.0}}, {}));
        const double input = (n < 1024 ? .2 : 6.0) * std::sin(.05 * n);
        const double expected = exact.step(&input, 1)[out];
        REQUIRE(table.step(&input, 1)[out] == Approx(expected).margin(1e-3));
    }
    REQUIRE(table.loadedJunctionHits() == 2048);
    REQUIRE(table.junctionCorrections() < 128);
}

TEST_CASE("Loaded diode solves high-current steps within the compact correction budget", "[engine][circuit-plan]") {
    wdf::Circuit circuit;
    const wdf::DiodeModel diode(1e-12, 1.4, 1.0);
    circuit.addSrc("in", "0", 0.0);
    circuit.addRes("in", "out", 5.0);
    circuit.addDiode("out", "0", diode, "junction");

    wdf::Engine preview(circuit, 48000.0);
    REQUIRE(preview.prepareLoadedJunctionPreview(0, false));
    preview.useRoutes(wdf::route::Mode::preview);
    const int output = preview.nodeIndex("out");
    for (const double input : {1.0, 2.0, -0.2, 4.0, 0.0, 1.5, 0.0}) {
        CAPTURE(input);
        const auto before = preview.loadedJunctionHits();
        const double voltage = preview.step(&input, 1)[output];
        REQUIRE(preview.loadedJunctionHits() == before + 1);
        double current, conductance;
        diode.eval(voltage, current, conductance);
        CHECK(std::abs((input - voltage) / 5.0 - current) < 2e-6);
    }
}

TEST_CASE("The right lane's transistor of a linked stereo circuit is no buffer just because the left one is played", "[engine][circuit-plan]") {
    struct Screen : wdf::Engine {
        using Engine::Engine;
        std::vector<bool> buffers(size_t input) const {
            std::vector<bool> amps, held(nBjt_);
            screenJunctionDevices(input, amps, held);
            return held;
        }
    };
    wdf::Circuit c;
    c.addSrc("supply", "0", 9.);
    for (const std::string lane : {"", "_R"}) {
        c.addSrc("in" + lane, "0", 0., 0., {}, "in" + lane);
        c.addCap("in" + lane, "base" + lane, 1e-6);
        c.addRes("supply", "base" + lane, 470e3);
        c.addRes("base" + lane, "0", 47e3);
        c.addRes("supply", "collector" + lane, 10e3);
        c.addRes("emitter" + lane, "0", 100.);
        c.addBjt("collector" + lane, "base" + lane, "emitter" + lane, wdf::findBjtByName("2N3904")->model, "Q" + lane);
    }
    CHECK(Screen(c, 48000.).buffers(1) == std::vector<bool>{false, false});
}

TEST_CASE("Loaded junction preview declines a transistor with extra transport terms", "[engine][circuit-plan]") {
    wdf::Circuit c;
    c.addSrc("supply", "0", 5.0);
    c.addRes("supply", "c", 2200);
    c.addRes("b", "supply", 220000);
    c.addRes("e", "0", 470);
    c.addBjt("c", "b", "e", wdf::findBjtByName("2N3904")->model, "device");
    c.addDiode("b", "c", wdf::DiodeModel(1e-12, 1.4, 12.0), "junction");
    wdf::Engine preview(c, 48000.0);
    REQUIRE_FALSE(preview.prepareLoadedJunctionPreview());
    REQUIRE_FALSE(preview.hasLoadedJunctionPreview());
}

TEST_CASE("A VCA whose output copy more than cancels its load plays on the junction route", "[engine][circuit-plan]") {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.);
    c.addSrc("control", "0", .5);
    c.addRes("out", "0", 1000.);
    c.addVCVS("copy", "0", "out", "0", 1.01);
    c.addVCVS("drive", "copy", "in", "0", 1.);
    c.addControlledRes("drive", "out", 10e3 / wdf::VcaControl::minimumGain, "VCA");
    c.ctrlRes.back().vca = wdf::VcaControl{"control", "0"};
    wdf::Engine preview(c, 48000.);
    REQUIRE(preview.prepareLoadedJunctionPreview(0, false));
    preview.useRoutes(wdf::route::Mode::preview);
    const int out = preview.nodeIndex("out");
    auto sources = preview.dcValues();
    for (int i = 0; i < 2048; ++i) {
        const double held = sources[1];
        sources[0] = std::sin(.03 * i);
        sources[1] = .5 + .4 * std::sin(.002 * i);
        CHECK(preview.step(sources)[out] == Approx(sources[0] * 1000. / (10e3 / held - 10.)).margin(1e-6));
    }
    CHECK(preview.loadedJunctionHits() == 2048);
}

TEST_CASE("A MOSFET solves on the loaded junction route with and without a diode clipper", "[engine][circuit-plan]") {
    const bool clipper = GENERATE(true, false);
    wdf::Circuit c;
    const auto mosfet = wdf::MosfetModel::fromK(20.e-3, 2.1, .01);
    const wdf::DiodeModel diode(2.5e-9, 1.75, 0.);
    c.addSrc("gate", "0", 2.4);
    c.addSrc("supply", "0", 9.);
    c.addRes("supply", "drain", 10.e3);
    c.addMosfet("drain", "gate", "0", mosfet, "M1");
    c.addRes("drain", "clip", 4.7e3);
    if (clipper) {
        c.addDiode("clip", "0", diode, "D1");
        c.addDiode("0", "clip", diode, "D2");
    }
    wdf::Engine preview(c, 48000.);
    REQUIRE(preview.prepareLoadedJunctionPreview(0, false));
    preview.useRoutes(wdf::route::Mode::preview);
    const int drain = preview.nodeIndex("drain"), clip = preview.nodeIndex("clip");
    auto sources = preview.dcValues();
    for (int i = 0; i < 2048; ++i) {
        sources[0] = 2.4 + .6 * std::sin(.03 * i) + .2 * std::sin(.41 * i);
        const auto& v = preview.step(sources);
        double forward = 0., backward = 0., forwardSlope = 0., backwardSlope = 0.;
        if (clipper) {
            diode.eval(v[clip], forward, forwardSlope);
            diode.eval(-v[clip], backward, backwardSlope);
        }
        const double clipped = (v[drain] - v[clip]) / 4.7e3;
        CHECK(std::abs((9. - v[drain]) / 10.e3 - mosfet.evaluate(sources[0], v[drain]).id - clipped) < 1e-9);
        CHECK(std::abs(clipped - forward + backward) / (forwardSlope + backwardSlope + 1. / 4.7e3) < 20e-6);
    }
    CHECK(preview.loadedJunctionHits() == 2048);
}

TEST_CASE("A diode on a slow high-impedance node settles finely enough for the junction route", "[engine][circuit-plan]") {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.);
    c.addSrc("bias", "0", 2.);
    c.addRes("in", "slow", 100e3);
    c.addCap("slow", "0", 30e-9);
    c.addRes("bias", "hold", 10e6);
    c.addRes("slow", "hold", 10e6);
    c.addDiode("hold", "0", wdf::DiodeModel(2.5e-9, 1.75, 0.));
    wdf::Engine preview(c, 48000.), generic(c, 48000.);
    REQUIRE(preview.prepareLoadedJunctionPreview(0));
    preview.useRoutes(wdf::route::Mode::preview);
    generic.useRoutes(wdf::route::Mode::fast);
    const int hold = preview.nodeIndex("hold");
    auto sources = preview.dcValues();
    for (int i = 0; i < 2048; ++i) {
        sources[0] = std::sin(.03 * i);
        const double expected = generic.step(sources)[hold];
        CHECK(std::abs(preview.step(sources)[hold] - expected) < 20e-6);
    }
    CHECK(preview.loadedJunctionHits() == 2048);
}

TEST_CASE("A CA3080 with a moving bias solves on the loaded junction route like Fast", "[engine][circuit-plan]") {
    wdf::Circuit c;
    c.addSrc("pos", "0", 0.);
    c.addSrc("control", "0", 5.);
    c.addSrc("vcc", "0", 9.);
    c.addSrc("vee", "0", -9.);
    c.addRes("control", "bias", 47.e3);
    c.addCa3080("out", "0", "pos", "vcc", "vee", "bias", "OTA1");
    c.addRes("out", "0", 22.e3);
    wdf::Engine preview(c, 48000.), fast(c, 48000.);
    REQUIRE(preview.prepareLoadedJunctionPreview(0, false));
    preview.useRoutes(wdf::route::Mode::preview);
    fast.useRoutes(wdf::route::Mode::fast);
    const int out = preview.nodeIndex("out");
    auto sources = preview.dcValues();
    for (int i = 0; i < 2048; ++i) {
        sources[0] = .08 * std::sin(.03 * i);
        sources[1] = 5. + 4. * std::sin(.002 * i);
        const double expected = fast.step(sources)[out];
        CHECK(std::abs(preview.step(sources)[out] - expected) < 20e-6);
    }
    CHECK(preview.loadedJunctionHits() == 2048);
}

TEST_CASE("A chorus oscillator keeps its rate and depth on the loaded junction route", "[engine][circuit-plan][live-junction]") {
    wdf::LiveWDFDocument doc;
    std::string error;
    REQUIRE(doc.loadFromFile("schematics/pedals_fx/EHX Small Clone MN3007.livewdf", error));
    auto circuit = doc.toCircuit();
    circuit.useLinearOutputs();
    wdf::Engine generic(circuit, 48000.), route(circuit, 48000.);
    REQUIRE(route.prepareLoadedJunctionPreview());
    const int node = route.nodeIndex(circuit.bucketBrigades[0].control), rate = route.potIndexByName("Rate");
    int samples = 0;
    for (const auto& [position, seconds] : {std::pair{1., 1}, {.5, 3}, {0., 8}}) {
        std::array<double, 2> period{}, depth{};
        for (const bool routed : {false, true}) {
            auto& engine = routed ? route : generic;
            engine.useRoutes(wdf::route::Mode::preview);
            engine.prepareLiveControls();
            REQUIRE(engine.setLiveControls({{rate, position}}, {}));
            std::vector<double> volts(seconds * 48000);
            for (auto& v : volts) v = engine.step(engine.dcValues(), 60, wdf::Engine::kFastLiveTolerance)[node];
            volts.erase(volts.begin(), volts.begin() + volts.size() / 4);
            const auto [low, high] = std::ranges::minmax(volts);
            std::vector<size_t> rises;
            for (size_t i = 1; i < volts.size(); ++i)
                if (volts[i - 1] < .5 * (low + high) && volts[i] >= .5 * (low + high)) rises.push_back(i);
            CAPTURE(position, routed);
            REQUIRE(rises.size() > 2);
            period[routed] = double(rises.back() - rises.front()) / double(rises.size() - 1);
            depth[routed] = high - low;
        }
        CHECK(period[1] == Approx(period[0]).epsilon(.001));
        CHECK(depth[1] == Approx(depth[0]).epsilon(.01));
        samples += seconds * 48000;
    }
    CHECK(route.loadedJunctionHits() > samples * .999);
}

TEST_CASE("Positive feedback held by a second op-amp is no Schmitt trigger when it clips", "[engine][circuit-plan]") {
    wdf::Circuit c;
    auto amp = wdf::OpAmpModel::fromType(wdf::OpAmpType::Tl072).linearOutput();
    amp.setVRailBounds(-12., 12.);
    c.addSrc("in", "0", 0.);
    c.addRes("in", "sum", 150.e3);
    c.addOpAmp("one", "0", "sum", "", "", amp, "U1");
    c.addRes("one", "sum", 82.e3);
    c.addRes("one", "minus", 10.e3);
    c.addRes("two", "minus", 20.e3);
    c.addOpAmp("two", "minus", "0", "", "", amp, "U2");
    c.addRes("two", "sum", 82.e3);
    wdf::Engine generic(c, 48000.), route(c, 48000.);
    REQUIRE(route.prepareLoadedJunctionPreview(0, false));
    generic.useRoutes(wdf::route::Mode::preview);
    route.useRoutes(wdf::route::Mode::preview);
    const int out = route.nodeIndex("one");
    double worst = 0.;
    for (int i = 0; i < 4800; ++i) {
        const double input = 11. * std::sin(.0131 * i);
        const double expected = generic.step(&input, 1, 60, wdf::Engine::kFastLiveTolerance)[out];
        worst = std::max(worst, std::abs(route.step(&input, 1, 60, wdf::Engine::kFastLiveTolerance)[out] - expected));
    }
    CHECK(route.loadedJunctionHits() > 0);
    CHECK(worst < .005);
}

TEST_CASE("Loaded junction Preview follows a transistor-only fuzz through a depth sweep",
          "[engine][circuit-plan][live-junction]") {
    wdf::LiveWDFDocument doc;
    std::string error;
    REQUIRE(doc.loadFromFile("schematics/pedals_fx/Mosrite Fuzzrite Silicon.livewdf", error));
    const auto circuit = doc.toCircuit();
    const auto source = std::ranges::find(circuit.src, doc.inputId(), &wdf::Src::name);
    REQUIRE(source != circuit.src.end());
    const size_t input = source - circuit.src.begin();
    wdf::Engine reference(circuit, 48000.), preview(circuit, 48000.);
    const int output = reference.nodeIndex(doc.outputNet());
    REQUIRE(output >= 0);
    REQUIRE(circuit.diode.empty());
    REQUIRE(preview.prepareLoadedJunctionPreview(input, false));
    preview.useRoutes(wdf::route::Mode::preview);
    reference.prepareLiveControls();
    preview.prepareLiveControls();
    const int depth = reference.potIndexByName("P1");
    REQUIRE(depth >= 0);

    auto drive = reference.dcValues();
    double signalEnergy = 0., errorEnergy = 0.;
    for (int i = 0; i < 1024; ++i) {
        if (i % 8 == 0) {
            const std::vector<std::pair<int, double>> knob{{depth, .2 + .55 * i / 1024.}};
            REQUIRE(reference.setLiveControls(knob, {}));
            REQUIRE(preview.setLiveControls(knob, {}));
        }
        drive[input] = .55 * (.7 * std::sin(.13 * i) + .3 * std::sin(.63 * i));
        const double expected = reference.step(drive)[output];
        const double actual = preview.step(drive, 60, wdf::Engine::kFastLiveTolerance)[output];
        REQUIRE_FALSE(preview.lastStateRejected());
        signalEnergy += expected * expected;
        errorEnergy += (actual - expected) * (actual - expected);
    }
    CHECK(preview.loadedJunctionHits() > 1000);
    CHECK(errorEnergy < 1e-5 * signalEnergy);
    for (size_t i = 0; i < circuit.cap.size(); ++i)
        CHECK(preview.getCapacitorState(i) == Approx(reference.getCapacitorState(i)).margin(.0005));
}

namespace {
wdf::Circuit bipolarPreviewStage() {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.);
    c.addSrc("supply", "0", 9.);
    c.addRes("in", "base", 330000., "feed");
    c.addRes("supply", "base", 22000.);
    c.addRes("base", "0", 4700.);
    c.addRes("supply", "collector", 3300.);
    c.addRes("emitter", "0", 820.);
    c.addCap("collector", "0", 22.e-9);
    c.addBjt("collector", "base", "emitter", wdf::findBjtByName("2N3904")->model, "Q1");
    return c;
}
}

TEST_CASE("Stereo bipolar Preview qualifies matching snapshots once and keeps channel histories independent",
          "[engine][circuit-plan]") {
    auto c = bipolarPreviewStage();
    wdf::Engine left(c, 48000.), right(c, 48000.), reference(c, 48000.);
    wdf::Engine::LiveTransferSetup a(c);
    auto b = a.makePeer();
    bool shouldShare = true;
    SECTION("same snapshot") {}
    SECTION("different base circuit identity") {
        b = wdf::Engine::LiveTransferSetup(c);
        shouldShare = false;
    }
    SECTION("different resistor values") {
        REQUIRE(right.setResistance("feed", 390000.));
        REQUIRE(reference.setResistance("feed", 390000.));
        shouldShare = false;
    }
    REQUIRE(left.captureLiveTransferSetup(a, true));
    REQUIRE(right.captureLiveTransferSetup(b, true));
    a.build(0);
    b.build(0);
    const int output = left.nodeIndex("collector");
    REQUIRE(a.prepareCompiledPreviewPair(b, 0, output, true, 1.2, false) == shouldShare);
    REQUIRE(left.installLiveTransferSetup(a));
    REQUIRE(right.installLiveTransferSetup(b));
    REQUIRE(reference.prepareBipolarPreview(0, output));
    for (int n = 0; n < 128; ++n) {
        double yLeft, yRight, expected;
        const auto loud = n < 32 ? 2. : 0.;
        if (!left.stepBipolarPreview(loud, yLeft)) {
            const double sources[] = {loud, 9.};
            left.step(sources, 2);
        }
        const auto quiet = .3 * std::sin(n * .039);
        REQUIRE(right.stepBipolarPreview(quiet, yRight));
        REQUIRE(reference.stepBipolarPreview(quiet, expected));
        REQUIRE(yRight == expected);
    }
}

TEST_CASE("Physical stepping and reset resume the reactive state of bipolar Preview", "[engine][circuit-plan]") {
    auto c = bipolarPreviewStage();
    wdf::Engine candidate(c, 48000.), reference(c, 48000.);
    const int output = candidate.nodeIndex("collector");
    REQUIRE(candidate.prepareBipolarPreview(0, output));
    auto sources = candidate.dcValues();
    for (int n = 0; n < 128; ++n) {
        sources[0] = .3 * std::sin(n * .039);
        double voltage;
        REQUIRE(candidate.stepBipolarPreview(sources[0], voltage));
        REQUIRE(voltage == Approx(reference.step(sources)[output]).margin(2e-6));
    }
    REQUIRE(candidate.bipolarPreviewActive());
    REQUIRE(candidate.step(sources)[output] == Approx(reference.step(sources)[output]).margin(2e-6));
    REQUIRE_FALSE(candidate.bipolarPreviewActive());

    double voltage;
    REQUIRE(candidate.stepBipolarPreview(sources[0], voltage));
    candidate.reset();
    reference.reset();
    REQUIRE_FALSE(candidate.bipolarPreviewActive());
    sources[0] = 0.;
    REQUIRE(candidate.stepBipolarPreview(sources[0], voltage));
    REQUIRE(voltage == Approx(reference.step(sources)[output]).margin(1e-8));
    REQUIRE_FALSE(candidate.stepBipolarPreview(5., voltage));
    sources[0] = 5.;
    candidate.step(sources);
    reference.step(sources);
    sources[0] = 0.;
    REQUIRE(candidate.stepBipolarPreview(0., voltage));
    CHECK(voltage == Approx(reference.step(sources)[output]).margin(2e-6));
    candidate.reset();
    REQUIRE(candidate.stepBipolarPreview(0., voltage));
}

TEST_CASE("Optical feedback keeps every loaded junction exact at extreme controls",
          "[engine][circuit-plan][live-junction][photores]") {
    wdf::LiveWDFDocument document;
    std::string error;
    REQUIRE(document.loadFromFile("schematics/studio/dynamics/UREI-LA-3A.livewdf", error));
    for (auto& component : document.components) {
        if (component.id == "GAIN") component.values["pos"] = 1.;
        if (component.id == "SENS") component.values["pos"] = 0.;
    }
    const auto circuit = wdf::circuitWithPortImpedances(document);
    const auto input = std::ranges::find(circuit.src, document.inputId(), &wdf::Src::name);
    REQUIRE(input != circuit.src.end());
    const auto inputIndex = static_cast<size_t>(input - circuit.src.begin());
    wdf::Engine preview(circuit, 48000.), physical(circuit, 48000.);
    physical.useRoutes(wdf::route::Mode::fast, physical.routes());
    REQUIRE(preview.prepareLoadedJunctionPreview(inputIndex));
    preview.useRoutes(wdf::route::Mode::preview);
    auto sources = preview.dcValues();
    const int output = preview.nodeIndex(document.outputNet());
    double maxError = 0.;
    for (int frame = 0; frame < 2048; ++frame) {
        sources[inputIndex] = document.inputVoltsPerFullScale() *
            (.8 * std::sin(.031 * frame) + .2 * std::sin(.137 * frame));
        const double expected = physical.step(sources)[output];
        const double actual = preview.step(sources)[output];
        maxError = std::max(maxError, std::abs(actual - expected));
    }
    CHECK(preview.loadedJunctionHits() > 1900);
    CHECK(maxError < .003);
}

TEST_CASE("Preview expands like Accurate when the control buffer rests on its rail", "[engine][circuit-plan][preview]") {
    wdf::LiveWDFDocument document;
    std::string error;
    REQUIRE(document.loadFromFile("schematics/studio/dynamics/SSL 4000 E 82E10 Channel Dynamics.livewdf", error));
    // Only some thresholds park the buffer where a fixed sweep misses its linear window; 0.3 does.
    for (auto& part : document.components)
        for (const auto& [id, position] : {std::pair{"ETHR", .3}, {"RANGE", 1.}, {"RAT_A", 0.}, {"RAT_B", 0.}})
            if (part.id == id) part.values["pos"] = position;
    const auto circuit = wdf::circuitWithPortImpedances(document);
    const auto input = std::ranges::find(circuit.src, document.inputId(), &wdf::Src::name) - circuit.src.begin();
    wdf::Engine preview(circuit, 48000.), accurate(circuit, 48000.);
    preview.prepareSlowLag();
    preview.useRoutes(wdf::route::Mode::preview);
    const int output = accurate.nodeIndex(document.outputNet());
    double played = 0., expected = 0.;
    for (int i = 0; i < 9600; ++i) {
        auto sources = accurate.dcValues();
        sources[size_t(input)] += document.inputVoltsPerFullScale() * std::pow(10., -70. / 20.) * std::sin(2. * std::numbers::pi * i / 48.);
        const double a = preview.step(sources)[output], b = accurate.step(sources)[output];
        if (i >= 8640) played += a * a, expected += b * b;
    }
    CHECK(10. * std::log10(played / expected) == Approx(0.).margin(.5));
}

TEST_CASE("A resonant EQ control keeps its physical response over a wide live sweep", "[engine][circuit-plan]") {
    wdf::LiveWDFDocument doc;
    std::string error;
    REQUIRE(doc.loadFromFile("schematics/studio/eq/Neve 1081 Gold Label Equalizer.livewdf", error));
    const auto band = std::ranges::find(doc.components, "A4_SW_PRES", &wdf::SchematicComponent::id);
    REQUIRE(band != doc.components.end());
    band->properties["select"] = "1"; // Upper presence at 1.5 kHz.
    const auto circuit = doc.toCircuit();
    const auto source = std::ranges::find(circuit.src, doc.inputId(), &wdf::Src::name);
    REQUIRE(source != circuit.src.end());
    const auto input = size_t(source - circuit.src.begin());
    wdf::Engine preview(circuit, 48000), reference(circuit, 48000);
    const int output = preview.nodeIndex(doc.outputNet()), gain = preview.potIndexByName("A4_RV_PRES");
    REQUIRE(output >= 0);
    REQUIRE(gain >= 0);
    preview.prepareLiveControls();
    reference.prepareLiveControls();
    REQUIRE(preview.prepareBipolarPreview(input, output));
    auto sources = reference.dcValues();
    double actual;
    for (int n = 0; n < 1024; ++n) {
        if (n == 256) {
            REQUIRE(preview.setLiveControls({{gain, .85}}, {}));
            REQUIRE(reference.setLiveControls({{gain, .85}}, {}));
        }
        sources[input] = .52 * std::sin(.19635 * n) + .19 * std::sin(.3927 * n);
        REQUIRE(preview.stepBipolarPreview(sources[input], actual));
        REQUIRE(actual == Approx(reference.step(sources)[output]).margin(2e-4));
    }
    REQUIRE_FALSE(preview.stepBipolarPreview(1.5, actual));
}

TEST_CASE("An isolated series diode path retains its bleed resistor and midpoint voltage", "[engine][circuit-plan]") {
    struct InspectPlan : wdf::Engine {
        using Engine::Engine;
        size_t seriesPaths() const { return loadedJunction_.strings.size(); }
    };
    wdf::Circuit c;
    c.addSrc("audio", "0", 0.0);
    c.addRes("audio", "out", 10000);
    c.addCap("out", "0", 8.2e-9);
    c.addDiode("out", "0", wdf::DiodeModel(1e-10, 1.8, 4.0), "single");
    c.addDiode("0", "mid", wdf::DiodeModel(3e-9, 1.3, 2.0), "first");
    c.addDiode("mid", "out", wdf::DiodeModel(2e-12, 1.9, 18.0), "second");
    c.addRes("mid", "out", 470e3);  // a megohm leak would fold the string into one law before any plan sees it
    for (bool loadedMidpoint : {false, true}) {
        if (loadedMidpoint) c.addCap("mid", "0", 10e-9);
        InspectPlan preview(c, 48000), exact(c, 48000);
        REQUIRE(preview.prepareLoadedJunctionPreview(0, false));
        REQUIRE(preview.seriesPaths() == (loadedMidpoint ? 0 : 1));
        preview.useRoutes(wdf::route::Mode::preview);
        for (int i = 0; i < 512; ++i) {
            const double src = 1.2 * std::sin(.037*i);
            const auto& a = exact.step(&src, 1, 60, 1e-9);
            const auto& b = preview.step(&src, 1, 60, 1e-9);
            for (const char* node : {"mid", "out"}) {
                const int j = exact.nodeIndex(node);
                REQUIRE(b[j] == Approx(a[j]).margin(.002));
            }
        }
        REQUIRE(preview.loadedJunctionHits() > 400);
    }
}

TEST_CASE("Opposed zeners with a leaked midpoint play as one law that settles every sample", "[engine][circuit-plan]") {
    struct InspectPlan : wdf::Engine {
        using Engine::Engine;
        size_t pairs() const { return loadedJunction_.pairs.size(); }
        bool foldStates() { return foldJunctionStates(loadedJunction_, nodeIndex("out")); }
    };
    wdf::Circuit c;
    c.addSrc("audio", "0", 0.0);
    c.addSrc("bias", "0", 0.0);
    c.addRes("audio", "sum", 10e3);
    c.addRes("sum", "out", 470e3);
    c.addCap("sum", "out", 1e-10);
    c.addVCVS("out", "0", "0", "sum", 1e5);
    const wdf::DiodeModel zener(1e-14, 1.0, 10.0, 0.0, 3.4, .005);
    c.addDiode("sum", "mid", zener, "a");
    c.addDiode("out", "mid", zener, "b");
    c.addRes("mid", "bias", 1e8);
    InspectPlan folded(c, 48000);
    wdf::Engine drawn(c, 48000);
    REQUIRE(folded.prepareLoadedJunctionPreview(0, false));
    REQUIRE(folded.pairs() == 1);
    folded.useRoutes(wdf::route::Mode::preview);
    const int out = folded.nodeIndex("out"), drawnOut = drawn.nodeIndex("out");
    for (int i = 0; i < 2000; ++i) {
        const double sources[]{.3 * std::sin(.04 * i) + .2 * std::sin(.31 * i), 0.0};
        const double expected = drawn.step(sources, 2, 60, 1e-9)[drawnOut];
        REQUIRE(folded.step(sources, 2, 60, 1e-9)[out] == Approx(expected).margin(.008));
    }
    CHECK(folded.loadedJunctionHits() == 2000);

    // Behind 900 kOhm the leak passes the signal once its far end holds the pair open, or in breakdown.
    const auto gate = [](double supply, double breakdown, double load = 900e3) {
        wdf::Circuit g;
        g.addSrc("audio", "0", 0.0);
        g.addSrc("supply", "0", supply);
        g.addDiode("mid", "audio", wdf::DiodeModel(1e-14, 1.0, 10.0, 0.0, breakdown, .005));
        g.addDiode("mid", "out", wdf::DiodeModel(1e-14, 1.0, 10.0, 0.0, breakdown, .005));
        g.addRes("mid", "supply", 1e8);
        g.addRes("out", "0", load);
        return g;
    };
    for (const double breakdown : {0.0, 3.4}) {
        InspectPlan biased(gate(9.0, breakdown), 48000);
        biased.reset();
        biased.prepareLoadedJunctionPreview(0);
        CHECK(biased.pairs() == 0);
    }
    InspectPlan loaded(gate(0.0, 3.4, 10e6), 48000);  // the leak alone would move this end
    loaded.prepareLoadedJunctionPreview(0);
    CHECK(loaded.pairs() == 0);
    InspectPlan moved(gate(0.0, 3.4), 48000);
    wdf::Engine exact(gate(0.0, 3.4), 48000);
    REQUIRE(moved.prepareLoadedJunctionPreview(0));
    REQUIRE(moved.pairs() == 1);
    moved.useRoutes(wdf::route::Mode::preview);
    for (const bool states : {false, true}) {
        CAPTURE(states);
        if (states) REQUIRE(moved.foldStates());
        for (const double supply : {9.0, 0.0, -9.0, 0.0}) {
            CAPTURE(supply);
            const auto hits = moved.loadedJunctionHits(), refusals = moved.junctionRefusals();
            for (int i = 0; i < 500; ++i) {
                const double sources[]{.04 * std::sin(.04 * i), supply};
                const double expected = exact.step(sources, 2, 60, 1e-9)[exact.nodeIndex("out")];
                REQUIRE(moved.step(sources, 2, 60, 1e-9)[moved.nodeIndex("out")] == Approx(expected).margin(.008));
            }
            // Leaving the state step replays the sample before over every node, which counts as one hit.
            CHECK((moved.loadedJunctionHits() <= hits + 1) == (supply != 0.0));
            CHECK((moved.junctionRefusals() > refusals) == (supply != 0.0));
        }
    }
}

TEST_CASE("Compiled op-amp nodes keep every probe and reactive history through overload",
          "[engine][circuit-plan][opamp]") {
    struct Candidate : wdf::Engine {
        using Engine::Engine;
        using EngineStep::buildAffineNodePreview;
    };
    wdf::Circuit c;
    c.addSrc("in", "0", 0.05);
    c.addSrc("bias", "0", .03);
    c.addRes("in", "sum", 10000, "feed");
    c.addRes("out", "sum", 47000);
    c.addCap("sum", "out", 2.2e-9);
    c.addInd("out", "tap", .001);
    c.addRes("tap", "0", 800);
    auto model = wdf::OpAmpModel::fromType(wdf::OpAmpType::Tl072);
    model.setVRails(5.0, 5.0);
    c.addOpAmp("out", "sum", "bias", "0", "0", model, "U");
    Candidate preview(c, 48000);
    wdf::Engine reference(c, 48000);
    REQUIRE(preview.buildAffineNodePreview());
    preview.useRoutes(wdf::route::Mode::preview);
    long long beforeDisable = 0, beforeEdit = 0;
    for (int i = 0; i < 2050; ++i) {
        if (i == 512) {
            beforeDisable = preview.affineNodePreviewHits();
            REQUIRE(beforeDisable > 0);
            preview.setAllOpAmpSoftRails(true);
            reference.setAllOpAmpSoftRails(true);
        }
        if (i == 768) {
            REQUIRE(preview.affineNodePreviewHits() == beforeDisable);
            preview.setAllOpAmpSoftRails(false);
            reference.setAllOpAmpSoftRails(false);
        }
        if (i == 1536) {
            beforeEdit = preview.affineNodePreviewHits();
            REQUIRE(beforeEdit > beforeDisable);
            REQUIRE(reference.setResistance("feed", 15000));
            REQUIRE(preview.setResistance("feed", 15000));
        }
        const double drive = .05 + (i >= 768 && i < 1024 ? 2. : .025) * std::sin(.03 * i);
        const double sources[]{drive, .03 + .01 * std::cos(.07 * i)};
        const auto& expected = reference.step(sources, 2);
        const auto& actual = preview.step(sources, 2, 60, wdf::Engine::kFastLiveTolerance);
        REQUIRE(preview.lastStateRejected() == reference.lastStateRejected());
        for (int node = 0; node < preview.nodeCount(); ++node)
            REQUIRE(actual[node] == Approx(expected[node]).margin(2e-6));
        REQUIRE(preview.capacitorStates()[0] == Approx(reference.capacitorStates()[0]).margin(2e-6));
        REQUIRE(preview.inductorStates()[0] == Approx(reference.inductorStates()[0]).margin(2e-6));
    }
    REQUIRE(preview.affineNodePreviewHits() == beforeEdit);
}

TEST_CASE("The output-only state step hands over to the generic solve and back without a trace", "[engine][circuit-plan]") {
    struct Candidate : wdf::Engine {
        using Engine::Engine;
        using EngineStep::buildAffineNodePreview;
    };
    const auto file = GENERATE("schematics/studio/eq/SSL 4000 E 82E242 Black EQ.livewdf",
                               "schematics/studio/eq/API 560 Graphic EQ Gyrator Model.livewdf");
    CAPTURE(file);
    wdf::LiveWDFDocument document;
    std::string error;
    REQUIRE(document.loadFromFile(file, error));
    const auto circuit = wdf::circuitWithPortImpedances(document);
    const size_t input = std::ranges::find(circuit.src, document.inputId(), &wdf::Src::name) - circuit.src.begin();
    Candidate preview(circuit, 48000.);
    wdf::Engine reference(circuit, 48000.);
    const int output = preview.nodeIndex(document.outputNet());
    REQUIRE(preview.buildAffineNodePreview(output));
    auto sources = preview.dcValues();
    double difference = 0., peak = 0.;
    int stepped = 0;
    for (int i = 0; i < 6000; ++i) {
        // Generic samples in between by choice, and in the hot stretch because op-amps rail. Accurate's stops on both
        // sides: Preview's looser ones move a railed sample by more than the hand-over does.
        preview.useRoutes(wdf::route::Mode::accurate, reference.routes() | (i % 97 < 80 ? wdf::route::states : 0u));
        sources[input] = (i < 2000 ? .5 : i < 3000 ? 40. : 0.) * std::sin(.13 * i);
        const auto hits = preview.affineNodePreviewHits();
        const double played = preview.step(sources)[output], expected = reference.step(sources)[output];
        stepped += preview.affineNodePreviewHits() > hits;
        difference = std::max(difference, std::abs(played - expected));
        peak = std::max(peak, std::abs(expected));
    }
    CHECK(stepped > 3000);
    CHECK(stepped < 4900);
    CHECK(difference < 1e-9 * peak);
}

TEST_CASE("A linear circuit stepped by its modes plays its whole map through a knob ramp", "[engine][circuit-plan]") {
    struct Candidate : wdf::Engine {
        using Engine::Engine;
        using EngineStep::affineNodes_;
        using EngineStep::buildAffineNodePreview;
    };
    wdf::Circuit c;
    c.addSrc("in", "0", 0.);
    c.addRes("in", "sum", 1000.);
    c.addPot("sum", "out", "0", 10000.);
    for (int band = 0; band < 6; ++band) {  // the last two alike
        const std::string coil = "l" + std::to_string(band), tail = "c" + std::to_string(band);
        const double scale = std::pow(2., std::min(band, 4));
        c.addRes("sum", coil, 300.);
        c.addInd(coil, tail, .5 / scale);
        c.addCap(tail, "0", 1e-6 / scale);
    }
    Candidate modal(c, 48000.), whole(c, 48000.);
    const int out = modal.nodeIndex("out");
    const auto prepare = [&] {
        REQUIRE(modal.buildAffineNodePreview(out));
        REQUIRE(whole.buildAffineNodePreview(out));
        REQUIRE(modal.affineNodes_.modes.built());
        whole.affineNodes_.modes = {};
    };
    for (auto* engine : {&modal, &whole}) {
        engine->prepareLiveControls();
        engine->useRoutes(wdf::route::Mode::preview);
    }
    prepare();
    double difference = 0., peak = 0.;
    for (int i = 0; i < 6000; ++i) {
        const std::vector<std::pair<int, double>> knob{{0, .5 + .4 * std::clamp((i - 2000) / 1000., 0., 1.)}};
        if (i >= 2000 && i < 3000 && i % 8 == 0)
            for (auto* engine : {&modal, &whole}) REQUIRE(engine->setLiveControls(knob, {}));
        if (i == 3000) {
            for (auto* engine : {&modal, &whole}) REQUIRE(engine->setParametersByIndex(knob, {}, {}));
            prepare();
        }
        const double source = std::sin(.13 * i) + std::sin(.011 * i);
        const double played = modal.step(&source, 1)[out], expected = whole.step(&source, 1)[out];
        difference = std::max(difference, std::abs(played - expected));
        peak = std::max(peak, std::abs(expected));
    }
    CHECK(modal.affineNodePreviewHits() > 4900);
    CHECK(difference < 1e-11 * peak);
}

TEST_CASE("Bipolar Preview takes over the states a junction plan's modes stand for", "[engine][circuit-plan]") {
    struct Candidate : wdf::Engine {
        using Engine::Engine;
        using EngineStep::loadedJunction_;
    };
    wdf::LiveWDFDocument document;
    std::string error;
    REQUIRE(document.loadFromFile("schematics/studio/preamps/Neve BA283 Mix Amplifier.livewdf", error));
    auto circuit = document.toCircuit();
    circuit.useLinearOutputs();
    const auto in = size_t(std::ranges::find(circuit.src, document.inputId(), &wdf::Src::name) - circuit.src.begin());
    Candidate modal(circuit, 48000.), whole(circuit, 48000.);
    const int out = modal.nodeIndex(document.outputNet());
    for (auto* engine : {&modal, &whole}) {
        engine->prepareLiveControls();
        engine->prepareRoutes(in, out, wdf::route::forMode(wdf::route::Mode::previewLive), true, document.previewPeakVolts());
        engine->useRoutes(wdf::route::Mode::previewLive);
        engine->capSolve(true);
    }
    REQUIRE(modal.loadedJunction_.states.modes.built());
    whole.loadedJunction_.states.modes = {};
    auto sources = modal.dcValues();
    const double rest = sources[in];
    double difference = 0., peak = 0., before = 0.;
    int taken = 0;
    for (int i = 0; i < 48000; ++i) {
        sources[in] = rest + document.inputVoltsPerFullScale() * (i % 6000 < 3000 ? .5 : .01) * std::sin(.05 * i);
        double played[2];
        for (int e = 0; e < 2; ++e) {
            auto& engine = e ? whole : modal;
            const bool active = engine.bipolarPreviewActive();
            if (!engine.stepOutputOnly(sources[in], played[e])) played[e] = engine.step(sources)[out];
            taken += !e && i && !active && engine.bipolarPreviewActive();
        }
        if (i) peak = std::max(peak, std::abs(played[1] - before));
        before = played[1];
        difference = std::max(difference, std::abs(played[0] - played[1]));
    }
    CAPTURE(difference, peak, taken);
    CHECK(taken > 1);
    CHECK(modal.affineNodePreviewHits() > 1000);
    CHECK(difference < 1e-5 * peak);
}

TEST_CASE("Bipolar Preview follows a qualified control and preserves state on fallback",
          "[engine][circuit-plan][live-controls]") {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.);
    c.addSrc("supply", "0", 9.);
    c.addPot("in", "tap", "0", 10000.);
    c.addPot("tap", "level", "0", 47000.);
    c.addRes("level", "feed", 330000.);
    c.addCap("feed", "base", 100e-9);
    c.addRes("supply", "base", 22000.);
    c.addRes("base", "0", 4700.);
    c.addRes("supply", "collector", 3300.);
    c.addVarRes("emitter", "0", 1640., .5);
    c.addCap("collector", "0", 22e-9);
    c.addBjt("collector", "base", "emitter", wdf::findBjtByName("2N3904")->model, "Q1");

    wdf::Engine preview(c, 48000.), physical(c, 48000.);
    preview.prepareLiveControls();
    const int output = preview.nodeIndex("collector");
    REQUIRE(preview.prepareBipolarPreview(0, output));
    auto sources = physical.dcValues();
    const auto movePot = [&](int index, double position) {
        REQUIRE(preview.setLiveControls({{index, position}}, {}));
        REQUIRE(physical.setPotPosition(index, position));
    };
    for (int i = 0; i < 640; ++i) {
        CAPTURE(i);
        if (i == 128) movePot(0, .13);
        if (i == 256) movePot(1, .8);  // Both control networks differ from the qualified plan.
        if (i == 320) movePot(0, .5);
        if (i == 384 || i == 448) {
            const double setting = i == 384 ? .50001 : .5;  // This rheostat changes the DC bias.
            REQUIRE(preview.setLiveControls({}, {{0, setting}}));
            REQUIRE(physical.setVarResPosition(0, setting));
        }
        if (i == 512) {
            REQUIRE(preview.setPotPosition(1, .35));  // A new base transfer invalidates the old plan.
            REQUIRE(physical.setPotPosition(1, .35));
        }
        sources[0] = .06 * std::sin(.02 * i);
        const double expected = physical.step(sources)[output];
        double voltage = 0.;
        const bool active = preview.stepBipolarPreview(sources[0], voltage);
        REQUIRE(active == (i < 384 || (i >= 448 && i < 512)));
        if (!active) voltage = preview.step(sources)[output];
        REQUIRE(voltage == Approx(expected).margin(50e-6));
    }
}

TEST_CASE("Loaded junction preview follows a live pot and its return under clipping",
          "[engine][circuit-plan][live-junction]") {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.);
    c.addRes("in", "a", 2200);
    c.addPot("a", "mid", "b", 4700, .5, wdf::PotTaper::Linear, "Gain");
    c.addRes("b", "0", 3300);
    c.addCap("b", "0", 4.7e-9);
    for (auto n : {"a", "mid", "b"})
        c.addDiode(n, "0", wdf::DiodeModel(2e-12, 1.1, 4.0), n);
    struct PreviewEngine : wdf::Engine {
        using Engine::Engine;
        using EngineStep::swapLoadedJunctionPreview;
    };
    PreviewEngine preview(c, 48000);
    wdf::Engine worker(c, 48000), accurate(c, 48000);
    preview.prepareLiveControls();
    accurate.prepareLiveControls();
    REQUIRE(worker.prepareLoadedJunctionPreview(0, false));
    REQUIRE(preview.setLiveControls({{0, .7}}, {}));
    REQUIRE(preview.setLiveControls({{0, .5}}, {}));
    REQUIRE(preview.liveControlRevision() != worker.liveControlRevision());
    preview.swapLoadedJunctionPreview(worker);
    REQUIRE(preview.hasLoadedJunctionPreview());
    preview.useRoutes(wdf::route::Mode::preview);
    int frame = 0;
    for (const auto position : {.5, .86, .2, .5, .86, .5}) {
        CAPTURE(position);
        REQUIRE(preview.setLiveControls({{0, position}}, {}));
        REQUIRE(accurate.setLiveControls({{0, position}}, {}));
        const auto before = preview.loadedJunctionHits();
        for (int i = 0; i < 256; ++i) {
            const double input = 3.2 * std::sin(.07 * frame++) + .9 * std::sin(.31 * i);
            const auto& ref = accurate.step(&input, 1, 60, 1e-9);
            const auto& signal = preview.step(&input, 1, 60, 1e-9);
            for (auto n : {"a", "mid", "b"}) {
                const auto j = accurate.nodeIndex(n);
                REQUIRE(signal[j] == Approx(ref[j]).margin(.001));
            }
        }
        CHECK(preview.loadedJunctionHits() - before > 230);
    }
}

TEST_CASE("Loaded junctions keep playing while twelve independent resistors change at once",
          "[engine][circuit-plan][live-junction]") {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.);
    const std::vector<std::string> nodes{"a", "b", "c", "d", "e", "f", "g", "h", "i", "j", "k", "l"};
    for (const auto& n : nodes) {
        c.addVarRes("in", n, 10000, .5, wdf::PotTaper::Linear, n);
        c.addRes(n, "0", 2200);
        c.addDiode(n, "0", wdf::DiodeModel(2e-12, 1.1, 4.0), n);
    }
    for (int rank : {4, 5, 12}) {
        CAPTURE(rank);
        wdf::Engine preview(c, 48000), accurate(c, 48000);
        preview.prepareLiveControls();
        accurate.prepareLiveControls();
        REQUIRE(preview.prepareLoadedJunctionPreview(0, false));
        preview.useRoutes(wdf::route::Mode::preview);
        std::vector<std::pair<int, double>> settings;
        for (int i = 0; i < rank; ++i)
            settings.emplace_back(i, .15 + .06 * i);
        for (auto* engine : {&preview, &accurate})
            REQUIRE(engine->setLiveControls({}, settings));
        const double input = 2.;
        const auto& ref = accurate.step(&input, 1);
        const auto& signal = preview.step(&input, 1);
        CHECK(preview.hasLoadedJunctionPreview());
        CHECK(preview.loadedJunctionHits() == 1);
        for (const auto& n : nodes)
            CHECK(signal[accurate.nodeIndex(n)] == Approx(ref[accurate.nodeIndex(n)]).margin(1e-5));
    }
}

TEST_CASE("Clippers that share nothing solve one by one on the junction route",
          "[engine][circuit-plan]") {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.);
    for (int i = 0; i < 32; ++i) {
        const auto node = "n" + std::to_string(i);
        c.addRes("in", node, 10e3);
        c.addDiode(i % 2 ? node : "0", i % 2 ? "0" : node, wdf::DiodeModel(2e-12, 1.1, 4.0), node);
    }
    wdf::Engine engine(c, 48000);
    CHECK(engine.prepareLoadedJunctionPreview(0));
}

TEST_CASE("The Klon dual-gang gain control preserves the coupled junction solve",
          "[engine][circuit-plan][live-junction]") {
    wdf::LiveWDFDocument doc;
    std::string error;
    REQUIRE(doc.loadFromFile("schematics/pedals_fx/Klon Centaur.livewdf", error));
    auto circuit = doc.toCircuit();
    wdf::Engine preview(circuit, 48000), accurate(circuit, 48000);
    preview.prepareLiveControls();
    accurate.prepareLiveControls();
    const auto source = std::ranges::find(circuit.src, doc.inputId(), &wdf::Src::name);
    REQUIRE(source != circuit.src.end());
    const auto input = size_t(source - circuit.src.begin());
    const auto output = preview.nodeIndex(doc.outputNet());
    REQUIRE(output >= 0);
    REQUIRE(preview.prepareLoadedJunctionPreview(input, false));
    preview.useRoutes(wdf::route::Mode::preview);
    const auto gains = wdf::potControlGroups(doc);
    const auto gain = std::ranges::find(gains, "GAIN", &wdf::LiveControlGroup::name);
    REQUIRE(gain != gains.end());
    REQUIRE(gain->members.size() == 2);
    auto sources = preview.dcValues();
    int frame = 0;
    for (const double position : {.75, .15, 1., 0., .5}) {
        CAPTURE(position);
        std::vector<std::pair<int, double>> gang;
        for (const auto& member : gain->members)
            gang.emplace_back(preview.potIndexByName(member.id), position);
        REQUIRE(accurate.setLiveControls(gang, {}));
        REQUIRE(preview.setLiveControls(gang, {}));
        auto hits = preview.loadedJunctionHits();
        for (int i = 0; i < 256; ++i, ++frame) {
            sources[input] = .55 * std::sin(.11 * frame) + .25 * std::sin(.039 * frame);
            const auto voltage = preview.step(sources)[output];
            REQUIRE(voltage == Approx(accurate.step(sources)[output]).margin(2e-4));
        }
        REQUIRE(preview.loadedJunctionHits() - hits > 240);
    }
}

namespace {
struct ReversePlanProbe : wdf::Engine {
    using Engine::Engine;
    size_t cutoffCount() const { return loadedJunction_.reverseCutoffs.size(); }
    double cutoffVoltage() const { return loadedJunction_.reverseCutoffs.at(0).maxVbc; }
    double omittedVoltageResidual() const {
        const auto& guard = loadedJunction_.reverseCutoffs.at(0);
        const auto& bjt = bjts_[guard.device];
        const double reverse = bjt.Is * std::exp(guard.maxVbc / bjt.nrVt);
        double worst = 0.;
        for (int i = 0; i < K_; ++i) {
            const auto* row = Z_.data() + i * K_;
            const double omitted = reverse * (row[guard.port] / bjt.alphaR - row[guard.port + 1] / bjt.Br);
            worst = std::max(worst, std::abs(omitted));
        }
        return worst;
    }
    std::vector<std::uint8_t> crossReverseCutoffs(size_t input) {
        std::vector<std::uint8_t> crossed(nBjt_);
        screenJunctionBenefit(input, crossed);
        return crossed;
    }
    bool retryWithFullReverse(size_t input, std::span<const std::uint8_t> crossed) {
        std::vector<bool> linearAmps(nOpAmp_), buffers(nBjt_);
        screenJunctionDevices(input, linearAmps, buffers);
        bool negativeReverse = false;
        return buildLoadedJunctionPlan(linearAmps, buffers, true, negativeReverse, crossed);
    }
    bool prepareGuardedVariant() {
        bool negativeReverse = false;
        return buildLoadedJunctionPlan(std::vector<bool>(nOpAmp_, false),
                                       std::vector<bool>(nBjt_, false), true, negativeReverse);
    }
    bool prepareBufferedVariant() {
        bool negativeReverse = false;
        return buildLoadedJunctionPlan(std::vector<bool>(nOpAmp_, false),
                                       std::vector<bool>(nBjt_, true), false, negativeReverse);
    }
};
}

TEST_CASE("A transistor off at rest follows its full card from cutoff to conduction on the junction route", "[engine][circuit-plan][bjt]") {
    const bool leaky = GENERATE(false, true);
    wdf::Circuit c;
    c.addSrc("drive", "0", 0.);
    c.addSrc("rail", "0", 5.);
    c.addRes("rail", "collector", 4700.);
    c.addRes("drive", "base", 10e3);
    c.addRes("emitter", "0", 220.);
    c.addBjt("collector", "base", "emitter",
             leaky ? wdf::withLowCurrentCorrections(wdf::makeEM(1e-9, 230., 15., 1.13, 1.14), 38., 1e-7, 1.2, 5.)
                   : wdf::withLowCurrentCorrections(wdf::makeEM(1e-14, 200., 4., 1., 1.), 100., 1e-12, 1.5), "Q");

    ReversePlanProbe preview(c, 48000.);
    wdf::Engine generic(c, 48000.);
    REQUIRE(preview.prepareBufferedVariant());
    preview.useRoutes(wdf::route::Mode::preview);
    generic.useRoutes(wdf::route::Mode::fast);
    const int collector = preview.nodeIndex("collector"), base = preview.nodeIndex("base");
    auto sources = preview.dcValues();
    for (int i = 0; i < 2048; ++i) {
        sources[0] = 3. * std::sin(.03 * i);
        const auto& expected = generic.step(sources);
        const auto& played = preview.step(sources);
        CAPTURE(leaky, i);
        CHECK(std::abs(played[collector] - expected[collector]) < 40e-6);
        CHECK(std::abs(played[base] - expected[base]) < 40e-6);
    }
    CHECK(preview.loadedJunctionHits() > 2040);
}

TEST_CASE("Guarded reverse transport returns to physical solving before BJT saturation",
          "[engine][circuit-plan][reverse-cutoff]") {
    for (double sign : {1.0, -1.0}) {
        CAPTURE(sign);
        wdf::Circuit c;
        c.addSrc("rail", "0", sign * 5.);
        c.addSrc("drive", "0", sign * .53);
        c.addRes("rail", "collector", 470.);
        c.addRes("drive", "base", 330.);
        c.addRes("emitter", "0", 220.);
        c.addCap("collector", "0", 1e-9);
        const auto model = sign > 0. ? wdf::makeEM(1.428e-14, 126.9, 4.0, 1.0, 1.0) : wdf::makeEM(1e-14, 200.0, 4.0, 1.0, 1.0, true);
        c.addBjt("collector", "base", "emitter", model, "Q");
        c.addDiode("base", "emitter", wdf::DiodeModel(1e-14, 1.6, 4.0), "D");

        ReversePlanProbe preview(c, 48000.);
        wdf::Engine physical(c, 48000.);
        REQUIRE(preview.prepareGuardedVariant());
        REQUIRE(preview.cutoffCount() == 1);
        preview.useRoutes(wdf::route::Mode::preview);
        const int b = physical.nodeIndex("base");
        const int collector = physical.nodeIndex("collector");
        auto sources = physical.dcValues();
        int forwardHits = 0, saturationFallbacks = 0, recoveryHits = 0;
        for (int i = 0; i < 384; ++i) {
            sources[0] = sign * (i >= 128 && i < 192 ? -.1 : 5.);
            sources[1] = sign * (.53 + .015 * std::sin(.07 * i));
            const auto& expected = physical.step(sources);
            const auto hits = preview.loadedJunctionHits();
            const auto& actual = preview.step(sources);
            const bool used = preview.loadedJunctionHits() != hits;
            REQUIRE_FALSE(preview.lastStateRejected());
            REQUIRE(actual[collector] == Approx(expected[collector]).margin(3e-4));
            const double vbc = sign * (expected[b] - expected[collector]);
            if (vbc > 0.) {
                REQUIRE_FALSE(used);
                ++saturationFallbacks;
            } else if (i < 128 && used) {
                ++forwardHits;
            } else if (i > 224 && used) {
                ++recoveryHits;
            }
        }
        REQUIRE(forwardHits > 100);
        REQUIRE(saturationFallbacks > 40);
        REQUIRE(recoveryHits > 100);
    }
}

TEST_CASE("High leakage and resistance narrow the permissible reverse-junction range",
          "[engine][circuit-plan][reverse-cutoff]") {
    wdf::Circuit c;
    c.addSrc("rail", "0", 9.);
    c.addVarRes("rail", "collector", 2e6, .5);
    c.addRes("base", "0", 1000.);
    const wdf::BjtModel model{1e-7, 100., 1., 1., 1.};
    c.addBjt("collector", "base", "0", model, "Q");
    c.addDiode("base", "0", wdf::DiodeModel(1e-14, 1.6, 4.0), "D");
    ReversePlanProbe preview(c, 48000.);
    preview.prepareLiveControls();
    REQUIRE(preview.prepareGuardedVariant());
    REQUIRE(preview.cutoffCount() == 1);
    // Even through the 1 MΩ collector, the omitted IC contribution stays
    // below the Fast Live root residual budget.
    const double cutoff = preview.cutoffVoltage();
    REQUIRE(cutoff < -12. * model.Nr * model.Vt);
    REQUIRE(preview.omittedVoltageResidual() <= wdf::Engine::kFastLiveTolerance + 1e-18);
    preview.useRoutes(wdf::route::Mode::preview);
    REQUIRE(preview.setLiveControls({}, {{0, 1.}}));
    preview.step(preview.dcValues());
    REQUIRE(preview.cutoffVoltage() < cutoff);
    REQUIRE(preview.omittedVoltageResidual() <= wdf::Engine::kFastLiveTolerance + 1e-18);
}

TEST_CASE("The loaded solver retries a negative reverse-branch resistance on a compressor",
          "[engine][circuit-plan][reverse-cutoff]") {
    wdf::LiveWDFDocument doc;
    std::string err;
    REQUIRE(doc.loadFromFile("schematics/studio/dynamics/UREI-LA-3A.livewdf", err));
    const auto circuit = doc.toCircuit();
    ReversePlanProbe preview(circuit, 48000.);
    wdf::Engine physical(circuit, 48000.);
    REQUIRE(preview.prepareLoadedJunctionPreview(0, false));
    REQUIRE(preview.cutoffCount() == 5);
    for (auto* engine : std::array<wdf::Engine*, 2>{&preview, &physical}) {
        REQUIRE(engine->setPotPosition("GAIN", .45));
        REQUIRE(engine->setPotPosition("SENS", .90));
        engine->reset();
        engine->preparePlainBjts();
    }
    physical.useRoutes(wdf::route::Mode::fast, physical.routes());
    REQUIRE(preview.prepareLoadedJunctionPreview(0, false));
    REQUIRE(preview.cutoffCount() > 0);
    preview.useRoutes(wdf::route::Mode::preview);
    auto sources = physical.dcValues();
    const auto inputSource = std::find_if(circuit.src.begin(), circuit.src.end(),
        [&](const auto& s) { return s.name == doc.inputId(); });
    REQUIRE(inputSource != circuit.src.end());
    const auto input = size_t(inputSource - circuit.src.begin());
    const int output = physical.nodeIndex(doc.outputNet());
    double signalEnergy = 0., errorEnergy = 0.;
    for (int i = 0; i < 2048; ++i) {
        sources[input] = .35 * std::sin(.07 * i);
        const double actual = preview.step(sources)[output];
        const double expected = physical.step(sources)[output];
        REQUIRE_FALSE(preview.lastStateRejected());
        signalEnergy += expected * expected;
        errorEnergy += (actual - expected) * (actual - expected);
    }
    REQUIRE(preview.loadedJunctionHits() > 1900);
    REQUIRE(errorEnergy < 1e-6 * signalEnergy);
}

TEST_CASE("A contracting BJT root stays on Preview across a fresh compressor transient",
          "[engine][circuit-plan][live-junction]") {
    wdf::LiveWDFDocument doc;
    std::string error;
    REQUIRE(doc.loadFromFile("schematics/studio/dynamics/UREI-LA-3A.livewdf", error));
    auto circuit = doc.toCircuit();
    for (auto& pot : circuit.pots) {
        if (pot.name == "GAIN") pot.position = .45;
        if (pot.name == "SENS") pot.position = .85;
    }
    wdf::Engine preview(circuit, 48000.), accurate(circuit, 48000.);
    accurate.useRoutes(wdf::route::Mode::fast, accurate.routes());
    const auto source = std::ranges::find(circuit.src, doc.inputId(), &wdf::Src::name);
    REQUIRE(source != circuit.src.end());
    const int input = static_cast<int>(source - circuit.src.begin());
    const int output = preview.nodeIndex(doc.outputNet());
    REQUIRE(output >= 0);
    REQUIRE(preview.prepareLoadedJunctionPreview(input, false));
    preview.useRoutes(wdf::route::Mode::preview);

    auto sources = accurate.dcValues();
    auto previousHits = preview.loadedJunctionHits();
    double energy = 0., errorEnergy = 0.;
    for (int i = 0; i < 1280; ++i) {
        if (i == 1024) previousHits = preview.loadedJunctionHits();
        const double envelope = std::exp(-double(i % 1024) / 192.);
        sources[input] = envelope * (std::sin(.158*i) + .35*std::sin(.47*i));
        const double actual = preview.step(sources, wdf::Engine::kDefaultMaxIterations,
                                           wdf::Engine::kFastLiveTolerance)[output];
        const double expected = accurate.step(sources)[output];
        energy += expected * expected;
        errorEnergy += (actual - expected) * (actual - expected);
    }
    CHECK(preview.loadedJunctionHits() - previousHits == 255);
    CHECK(errorEnergy < 1.e-5 * energy);
}

TEST_CASE("A compressor sidechain retains the full reverse laws that cross cutoff on transients",
          "[engine][circuit-plan][reverse-cutoff]") {
    wdf::LiveWDFDocument doc;
    std::string reason;
    REQUIRE(doc.loadFromFile("schematics/studio/dynamics/UREI-1176LN-Rev-D.livewdf", reason));
    // With the drawn two-deck ratio switch only all buttons in drives the line amp out of reverse cutoff.
    for (auto& component : doc.components) {
        if (component.id == "R1") component.values["pos"] = .65;
        if (component.type == "switch_res" && component.id.starts_with("RATIO")) component.properties["select"] = "4";
    }
    const auto circuit = doc.toCircuit();
    const auto input = std::find_if(circuit.src.begin(), circuit.src.end(),
                                    [&](const auto& source) { return source.name == doc.inputId(); });
    REQUIRE(input != circuit.src.end());
    const auto source = size_t(input - circuit.src.begin());
    ReversePlanProbe preview(circuit, 48000.);
    wdf::Engine reference(circuit, 48000.);
    reference.useRoutes(wdf::route::Mode::fast, reference.routes());
    REQUIRE(preview.prepareLoadedJunctionPreview(source, false));
    const auto before = preview.cutoffCount();
    const auto crossed = preview.crossReverseCutoffs(source);
    const auto count = std::count(crossed.begin(), crossed.end(), std::uint8_t{1});
    REQUIRE(count > 0);
    REQUIRE(size_t(count) < before);
    REQUIRE(preview.retryWithFullReverse(source, crossed));
    REQUIRE(preview.cutoffCount() == before - size_t(count));
    preview.useRoutes(wdf::route::Mode::preview);
    auto values = reference.dcValues();
    const int output = reference.nodeIndex(doc.outputNet());
    double refEnergy = 0., errEnergy = 0.;
    for (int i = 0; i < 3072; ++i) {
        const double time = double(i) / 48000.;
        const double envelope = std::exp(-double(i % 512) / 115.);
        values[source] = 1.3 * envelope * (.7 * std::sin(5100.*time) + .3 * std::sin(45800.*time));
        const double actual = preview.step(values, 60, wdf::Engine::kFastLiveTolerance)[output];
        const double expected = reference.step(values)[output];
        REQUIRE_FALSE(preview.lastStateRejected());
        REQUIRE(std::abs(actual - expected) < .002);
        refEnergy += expected * expected;
        errEnergy += (actual - expected) * (actual - expected);
    }
    REQUIRE(errEnergy < 1e-6 * refEnergy);
    REQUIRE(preview.loadedJunctionHits() > 3000);
}

namespace {
struct AffineControlProbe : wdf::Engine {
    using Engine::Engine;
    bool enableForTest() {
        prepareLiveControls();
        if (!buildAffineNodePreview()) return false;
        prepareAffineMotion();
        useRoutes(wdf::route::Mode::preview);
        return bool(affineNodes_.motion);
    }
    bool ownsSeparateWorkspace(const AffineControlProbe& other) const {
        return affineNodes_.motion->root.inverse.data() != other.affineNodes_.motion->root.inverse.data() &&
               affineNodes_.motion->scratch.full.data() != other.affineNodes_.motion->scratch.full.data();
    }
};
}

TEST_CASE("Affine live controls preserve frequency and gain on the SSL EQ while both move",
          "[engine][circuit-plan][affine-motion]") {
    wdf::LiveWDFDocument doc;
    std::string reason;
    REQUIRE(doc.loadFromFile("schematics/studio/eq/SSL 4000 E 82E242 Black EQ.livewdf", reason));
    const auto circuit = doc.toCircuit();
    AffineControlProbe preview(circuit, 48000.);
    wdf::Engine reference(circuit, 48000.);
    REQUIRE(preview.enableForTest());
    const AffineControlProbe copy = preview;
    REQUIRE(preview.ownsSeparateWorkspace(copy));
    reference.prepareLiveControls();
    const auto src = std::find_if(circuit.src.begin(), circuit.src.end(),
                                  [&](const auto& s) { return s.name == doc.inputId(); });
    REQUIRE(src != circuit.src.end());
    const int gain = preview.potIndexByName("G_HMF");
    const int freqA = preview.potIndexByName("F_HMF_A");
    const int freqB = preview.potIndexByName("F_HMF_B");
    REQUIRE(std::min({gain, freqA, freqB}) >= 0);
    auto sources = reference.dcValues();
    for (int i = 0; i < 1536; ++i) {
        if (i % 8 == 0) {
            const double phase = std::sin(i * .007);
            const double f = .4 + .23 * phase;
            const std::vector<std::pair<int,double>> pots{{gain, .54 - .25 * phase}, {freqA, f}, {freqB, f}};
            REQUIRE(preview.setLiveControls(pots, {}));
            REQUIRE(reference.setLiveControls(pots, {}));
        }
        sources[size_t(src - circuit.src.begin())] = .35 * std::sin(.13*i) + .13 * std::sin(.027*i);
        const auto& expected = reference.step(sources);
        const auto& actual = preview.step(sources, 60, wdf::Engine::kFastLiveTolerance);
        REQUIRE_FALSE(preview.lastStateRejected());
        for (int node = 0; node < preview.nodeCount(); ++node)
            REQUIRE(actual[node] == Approx(expected[node]).margin(2e-6));
    }
    REQUIRE(preview.affineRootHits() > 1400);
}

TEST_CASE("An op-amp feedback control can revoke uniqueness and recover it",
          "[engine][circuit-plan][affine-motion]") {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.);
    c.addRes("in", "negative", 10000.);
    c.addRes("out", "negative", 10000.);
    c.addRes("positive", "0", 10000.);
    c.addVarRes("out", "positive", 100000., .99);
    c.addRes("out", "0", 10000.);
    c.addCap("out", "negative", 100e-12);
    auto op = wdf::OpAmpModel::fromType(wdf::OpAmpType::Tl072);
    op.setVRails(5., 5.);
    c.addOpAmp("out", "negative", "positive", "0", "0", op, "U");

    AffineControlProbe preview(c, 48000.);
    wdf::Engine reference(c, 48000.);
    REQUIRE(preview.enableForTest());
    reference.prepareLiveControls();
    const int out = reference.nodeIndex("out");
    const std::array positions{.90, .001, .90, .85, .95};
    std::array<long long, positions.size()> hits{};
    for (size_t section = 0; section < positions.size(); ++section) {
        REQUIRE(preview.setLiveControls({}, {{0, positions[section]}}));
        REQUIRE(reference.setLiveControls({}, {{0, positions[section]}}));
        const auto before = preview.affineRootHits();
        for (int i = 0; i < 512; ++i) {
            const auto t = int(section) * 512 + i;
            const double input = section == 1 ? (i < 50 ? 5. : 0.) :
                                 section == 3 ? 18. * std::sin(.03 * t) : .1 * std::sin(.09 * t);
            const auto& expected = reference.step(&input, 1);
            const auto& actual = preview.step(&input, 1, 60, wdf::Engine::kFastLiveTolerance);
            REQUIRE(preview.lastStateRejected() == reference.lastStateRejected());
            REQUIRE(actual[out] == Approx(expected[out]).margin(2e-6));
        }
        hits[section] = preview.affineRootHits() - before;
    }
    REQUIRE(hits[0] > 480);
    REQUIRE(hits[1] == 0);
    REQUIRE(hits[2] > 480);
    REQUIRE(hits[3] < 480);
    REQUIRE(hits[4] > 480);
}

namespace {

wdf::Circuit largeLoadedOpAmpChain(int amps) {
    wdf::Circuit circuit;
    circuit.addSrc("in", "0", 0.0);
    circuit.addPot("in", "drive", "0", 10000.0, .5, wdf::PotTaper::Linear, "Level");
    auto model = wdf::OpAmpModel::fromType(wdf::OpAmpType::Tl072);
    model.setVRails(5.0, 5.0);
    std::string previous = "drive";
    for (int index = 0; index < amps; ++index) {
        const auto output = "stage" + std::to_string(index);
        circuit.addOpAmp(output, output, previous, "0", "0", model,
                         "U" + std::to_string(index));
        circuit.addRes(output, "0", 100000.0);
        previous = output;
    }
    circuit.addRes(previous, "out", 2200.0);
    circuit.addCap("out", "0", 10e-9);
    circuit.addDiode("out", "0", wdf::DiodeModel(2e-12, 1.1, 4.0), "D1");
    circuit.addDiode("0", "out", wdf::DiodeModel(2e-12, 1.1, 4.0), "D2");
    return circuit;
}

} // namespace

TEST_CASE("Large loaded junction plans retain live controls and op-amp overload recovery",
          "[engine][circuit-plan][live-junction][large-junction]") {
    auto circuit = largeLoadedOpAmpChain(21);
    wdf::Engine preview(circuit, 48000.0), accurate(circuit, 48000.0);
    REQUIRE(preview.rootCount() == 65);
    preview.prepareLiveControls();
    accurate.prepareLiveControls();
    REQUIRE(preview.prepareLoadedJunctionPreview(0, false));
    preview.useRoutes(wdf::route::Mode::preview);
    const auto output = preview.nodeIndex("out");
    REQUIRE(output >= 0);
    long long quietHits = 0, recoveryHits = 0;
    for (int frame = 0; frame < 2048; ++frame) {
        if (frame == 256 || frame == 768 || frame == 1536) {
            const double position = frame == 768 ? .8 : .3;
            REQUIRE(preview.setLiveControls({{0, position}}, {}));
            REQUIRE(accurate.setLiveControls({{0, position}}, {}));
        }
        const bool overload = frame >= 768 && frame < 1024;
        const double input = (overload ? 20.0 : .08) * std::sin(.079 * frame);
        const auto previousHits = preview.loadedJunctionHits();
        const auto& expectedNodes = accurate.step(&input, 1, 60, 1e-9);
        const auto& actualNodes = preview.step(&input, 1, 60, 1e-9);
        const double expected = expectedNodes[output];
        const double actual = actualNodes[output];
        for (size_t node = 0; node < actualNodes.size(); ++node)
            REQUIRE(actualNodes[node] == Approx(expectedNodes[node]).margin(.001));
        REQUIRE(preview.getCapacitorState(0) == Approx(accurate.getCapacitorState(0)).margin(.002));
        REQUIRE(std::isfinite(actual));
        REQUIRE_FALSE(preview.lastStateRejected());
        REQUIRE_FALSE(accurate.lastStateRejected());
        REQUIRE(actual == Approx(expected).margin(.001));
        const bool hit = preview.loadedJunctionHits() != previousHits;
        if (frame < 768) quietHits += hit;
        if (frame >= 1536) recoveryHits += hit;
    }
    CHECK(quietHits > 600);
    CHECK(recoveryHits > 400);
    CHECK(preview.hasLoadedJunctionPreview());
}

TEST_CASE("A microphone preamp refused at line level takes the junction route at its own, and stays right far louder", "[engine][circuit-plan]") {
    wdf::LiveWDFDocument document;
    std::string error;
    REQUIRE(document.loadFromFile("schematics/studio/preamps/Helios Type 69 Mic Preamp MCC1.livewdf", error));
    const auto circuit = wdf::circuitWithPortImpedances(document);
    const size_t input = std::ranges::find(circuit.src, document.inputId(), &wdf::Src::name) - circuit.src.begin();
    const double peak = document.previewPeakVolts();
    wdf::Engine preview(circuit, 48000.), fast(circuit, 48000.);
    const int output = preview.nodeIndex(document.outputNet());
    preview.prepareLiveControls();
    preview.prepareCircuitPlan();
    preview.prepareRoutes(input, output, wdf::route::forMode(wdf::route::Mode::previewLive), false, peak, false, std::array{output});
    REQUIRE(preview.hasLoadedJunctionPreview());
    preview.useRoutes(wdf::route::Mode::previewLive);
    fast.useRoutes(wdf::route::Mode::fast);
    auto sources = preview.dcValues();
    double largest = 0., worst = 0.;
    for (int n = 0; n < 2400; ++n) {
        sources[input] = preview.dcValues()[input] + peak * (n < 1200 ? .5 : 8.) * std::sin(.13 * n);
        const double expected = fast.step(sources)[output];
        worst = std::max(worst, std::abs(preview.step(sources)[output] - expected));
        largest = std::max(largest, std::abs(expected));
    }
    CHECK(worst < 1e-3 * largest);
}

TEST_CASE("Loaded junction port capacity is bounded consistently",
          "[engine][circuit-plan][large-junction]") {
    auto supported = largeLoadedOpAmpChain((wdf::LoadedJunctionPlan::maxPorts - 2) / 3);
    wdf::Engine boundary(supported, 48000.0);
    REQUIRE(boundary.rootCount() <= wdf::LoadedJunctionPlan::maxPorts);
    REQUIRE(boundary.prepareLoadedJunctionPreview(0, false));
    auto oversized = largeLoadedOpAmpChain((wdf::LoadedJunctionPlan::maxPorts - 2) / 3 + 1);
    wdf::Engine declined(oversized, 48000.0);
    REQUIRE(declined.rootCount() > wdf::LoadedJunctionPlan::maxPorts);
    CHECK_FALSE(declined.prepareLoadedJunctionPreview(0, false));
}

TEST_CASE("Tube Preview follows the Soldano normal preamp changes without rejected samples",
          "[engine][circuit-plan][triode-preview]") {
    wdf::LiveWDFDocument full, document;
    std::string error;
    REQUIRE(full.loadFromFile("schematics/amps/Soldano SLO-100.livewdf", error));
    REQUIRE(full.makePreampDocument(document, error));
    const auto circuit = wdf::circuitWithPortImpedances(document);
    const auto source = std::ranges::find(circuit.src, document.inputId(), &wdf::Src::name);
    REQUIRE(source != circuit.src.end());
    const auto input = static_cast<size_t>(source - circuit.src.begin());
    const auto controls = wdf::potControlGroups(document);
    const auto normal = std::ranges::find(controls, "Normal Preamp", &wdf::LiveControlGroup::name);
    REQUIRE(normal != controls.end());
    REQUIRE(normal->members.size() == 1);

    wdf::Engine preview(circuit, 48000.), accurate(circuit, 48000.);
    preview.useRoutes(wdf::route::Mode::previewLive);
    preview.prepareLiveControls();
    accurate.prepareLiveControls();
    const int knob = preview.potIndexByName(normal->members.front().id);
    const int output = preview.nodeIndex(document.outputNet());
    REQUIRE(knob >= 0);
    REQUIRE(output >= 0);
    auto sources = preview.dcValues();
    double signalEnergy = 0., errorEnergy = 0., peakError = 0.;
    for (int sample = 0; sample < 8192; ++sample) {
        if (sample == 512 || sample == 1792 || sample == 2560) {
            const double position = sample == 1792 ? .05 : 1.;
            REQUIRE(preview.setLiveControls({{knob, position}}, {}));
            REQUIRE(accurate.setLiveControls({{knob, position}}, {}));
        }
        const double signal = .75 * std::sin(.055 * sample) + .17 * std::sin(.13 * sample);
        sources[input] = sample < 4096 ? document.inputVoltsPerFullScale() * signal : 0.;
        const double expected = accurate.step(sources)[output];
        const double actual = preview.step(sources)[output];
        const double delta = actual - expected;
        signalEnergy += expected * expected;
        errorEnergy += delta * delta;
        peakError = std::max(peakError, std::abs(delta));
    }
    CHECK(preview.triodePreviewHits() > 8000);
    CHECK(preview.stateRejectCount() == 0);
    CHECK(errorEnergy < 1.e-6 * signalEnergy);
    CHECK(peakError / document.outputFullScaleVolts() < .001);
}

TEST_CASE("Junction state steps mixed with all-node samples play what all-node samples play", "[engine][circuit-plan]") {
    struct Candidate : wdf::Engine {
        using Engine::Engine;
        using EngineStep::foldJunctionStates;
        using EngineStep::loadedJunction_;
        using EngineStep::railedJunctions_;
    };
    const auto file = GENERATE("schematics/studio/dynamics/API-2500.livewdf", "schematics/studio/dynamics/Lindell-7X-500-VIN.livewdf",
                               "schematics/pedals_fx/MXR Carbon Copy Analog Delay.livewdf", "schematics/studio/dynamics/dbx-160-VU.livewdf");
    CAPTURE(file);
    wdf::LiveWDFDocument document;
    std::string error;
    REQUIRE(document.loadFromFile(file, error));
    const auto circuit = wdf::circuitWithPortImpedances(document);
    const size_t input = std::ranges::find(circuit.src, document.inputId(), &wdf::Src::name) - circuit.src.begin();
    Candidate preview(circuit, 48000.), reference(circuit, 48000.);
    const int output = preview.nodeIndex(document.outputNet());
    for (auto* engine : {&preview, &reference}) {
        engine->prepareLiveControls();
        REQUIRE(engine->prepareLoadedJunctionPreview(input, false));
    }
    const std::array read{preview.nodeIndex(circuit.opamp.front().out)};
    REQUIRE(read[0] >= 0);
    REQUIRE(preview.foldJunctionStates(preview.loadedJunction_, output, read));
    for (auto& plan : preview.railedJunctions_) preview.foldJunctionStates(plan, output, read);
    const unsigned routes = wdf::route::forMode(wdf::route::Mode::preview) & ~wdf::route::states;
    reference.useRoutes(wdf::route::Mode::preview, routes);
    const double position = circuit.pots[0].position;
    auto sources = preview.dcValues();
    double difference = 0., peak = 0.;
    for (int i = 0; i < 6000; ++i) {
        preview.useRoutes(wdf::route::Mode::preview, routes | (i % 97 < 80 ? wdf::route::states : 0u));
        // A knob that returns to where the maps were built leaves the transfer unadjusted but the junction maps moved.
        if (i == 1000 || i == 1100)
            for (auto* engine : {&preview, &reference})
                REQUIRE(engine->setLiveControls({{0, i == 1000 ? .5 * position : position}}, {}));
        sources[input] = (i < 2000 ? .5 : i < 3000 ? 12. : 0.) * std::sin(.13 * i);
        const auto &expected = reference.step(sources), &played = preview.step(sources);
        for (const int node : {output, read[0]})
            difference = std::max(difference, std::abs(played[node] - expected[node]));
        peak = std::max(peak, std::abs(expected[output]));
    }
    CHECK(preview.affineNodePreviewHits() > 4000);
    CHECK(difference < 1e-6 * peak);
}

TEST_CASE("Junction laws that do not couple are counted apart, however many there are", "[engine][circuit-plan]") {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.);
    for (int i = 0; i < 90; ++i) {
        const auto node = i == 89 ? std::string("out") : "n" + std::to_string(i);
        c.addRes("in", node, 1e3 * (i + 1));
        c.addDiode(node, "0", wdf::DiodeModel(2.52e-9, 1.752, 0.));
    }
    wdf::Engine route(c, 48000.), generic(c, 48000.);
    REQUIRE(route.prepareLoadedJunctionPreview(0, false));
    route.useRoutes(wdf::route::Mode::preview);
    for (int i = 0; i < 200; ++i) {
        const double input = 2. * std::sin(.1 * i);
        const double expected = generic.step(&input, 1, 60, 1e-9)[generic.nodeIndex("out")];
        REQUIRE(route.step(&input, 1, 60, 1e-9)[route.nodeIndex("out")] == Approx(expected).margin(1e-5));
    }
    CHECK(route.loadedJunctionHits() == 200);
}

TEST_CASE("Only the op-amps on their rails play as laws", "[engine][circuit-plan]") {
    struct Candidate : wdf::Engine {
        using Engine::Engine;
        using EngineStep::loadedJunction_;
    };
    wdf::Circuit c;
    auto amp = wdf::OpAmpModel::fromType(wdf::OpAmpType::Tl072).linearOutput();
    amp.setVRailBounds(-12., 12.);
    c.addSrc("in", "0", 0.);
    c.addDiode("in", "peak", wdf::DiodeModel(2.52e-9, 1.752, 0.));
    c.addRes("peak", "held", 10.e3);  // slow enough that the first probe ends before the envelope amp rails
    c.addCap("held", "0", 4.7e-6);
    c.addRes("held", "0", 22.e3);
    c.addOpAmp("envelope", "minus", "held", "", "", amp, "U1");
    c.addRes("envelope", "minus", 100.e3);
    c.addRes("minus", "0", 4.7e3);
    c.addOpAmp("signal", "half", "in", "", "", amp, "U2");
    c.addRes("signal", "half", 10.e3);
    c.addRes("half", "0", 20.e3);
    c.addRes("envelope", "out", 10.e3);
    c.addRes("signal", "out", 10.e3);
    c.addRes("out", "0", 10.e3);
    Candidate route(c, 48000.);
    wdf::Engine generic(c, 48000.);
    REQUIRE(route.prepareLoadedJunctionPreview(0, false));
    route.useRoutes(wdf::route::Mode::preview);
    const int output = route.nodeIndex("out");
    double worst = 0.;
    // Quiet, the envelope amp on its rail, both on their rails, and back.
    for (const auto& [volts, laws] : {std::pair{.1, 1u}, {3., 2u}, {10., 3u}, {3., 2u}, {0., 1u}}) {
        for (int i = 0; i < 24000; ++i) {
            const double input = volts * std::sin(.05 * i);
            const double expected = generic.step(&input, 1)[output];
            worst = std::max(worst, std::abs(route.step(&input, 1, 60, wdf::Engine::kFastLiveTolerance)[output] - expected));
        }
        CAPTURE(volts);
        CHECK(route.loadedJunction_.laws.size() == laws);
    }
    CHECK(worst < 1e-5);
}

TEST_CASE("Capacitor-coupled transistor stages step one by one and land where the joint solve does", "[engine][circuit-plan]") {
    struct Candidate : wdf::Engine {
        using Engine::Engine;
        using EngineStep::loadedJunction_;
    };
    wdf::Circuit c;
    c.addSrc("in", "0", 0.);
    c.addSrc("rail", "0", 9.);
    std::string from = "in";
    for (const std::string n : {"1", "2", "3", "4", "5"}) {
        c.addCap(from, "b" + n, 1e-7);
        c.addRes("rail", "b" + n, 470e3);
        c.addRes("b" + n, "0", 100e3);
        c.addRes("rail", "c" + n, 10e3);
        c.addBjt("c" + n, "b" + n, "e" + n, wdf::findBjtByName("2N3904")->model);
        c.addRes("e" + n, "0", 2.2e3);
        from = "c" + n;
    }
    Candidate route(c, 48000.), joint(c, 48000.);
    for (auto* engine : {&route, &joint}) {
        REQUIRE(engine->prepareLoadedJunctionPreview(0, false));
        engine->useRoutes(wdf::route::Mode::preview);
    }
    const auto& plan = route.loadedJunction_;
    REQUIRE(plan.ends[0] == 10);
    CHECK(std::set(plan.stages.begin(), plan.stages.end()).size() == 5);
    CHECK(plan.staged);
    joint.loadedJunction_.staged = false;
    double worst = 0.;
    for (int i = 0; i < 9600; ++i) {
        const double sources[] = {(i < 4800 ? .02 : 1.) * std::sin(.05 * i), 9.};
        const double expected = joint.step(sources, 2, 60, wdf::Engine::kFastLiveTolerance)[joint.nodeIndex("c5")];
        worst = std::max(worst, std::abs(route.step(sources, 2, 60, wdf::Engine::kFastLiveTolerance)[route.nodeIndex("c5")] - expected));
    }
    CHECK(route.loadedJunctionHits() > 9000);
    INFO("worst " << worst);
    CHECK(worst < 2e-3);
}

TEST_CASE("A note's junction route plays a switching transistor and a stage behind it as the regular solve does", "[engine][circuit-plan]") {
    const auto card = wdf::findBjtByName("2N3906")->model;
    wdf::Circuit circuit;
    circuit.addSrc("saw", "0");
    circuit.addSrc("gate", "0");
    circuit.addRes("saw", "c", 15e3);
    circuit.addRes("gate", "b", 68e3);
    circuit.addBjt("c", "b", "0", card);
    circuit.addRes("c", "mix", 68e3);
    circuit.addRes("mix", "0", 10e3);
    circuit.addVCVS("drive", "0", "mix", "0", 3.);
    circuit.addRes("drive", "out", 1e3);
    circuit.addDiode("0", "out", wdf::DiodeModel(2.52e-9, 1.752, 0.));
    circuit.addCap("out", "0", 1e-8);
    wdf::Engine compiled(circuit, 48000.), regular(circuit, 48000.);
    std::vector<double> note;
    for (int n = 0; n < wdf::Engine::noteSamples; ++n)
        note.insert(note.end(), {-12. * std::fmod(n / 109.1, 1.), n / 190 % 2 ? -15. : 0.});
    const int out = compiled.nodeIndex("out");
    wdf::fixedPlanScreen = 1;
    const bool taken = compiled.prepareNoteRoutes(note, out);
    wdf::fixedPlanScreen = 0;
    INFO(compiled.declineReason_);
    REQUIRE(taken);
    for (auto* engine : {&compiled, &regular})
        engine->useRoutes(wdf::route::Mode::preview), engine->capSolve(true);
    double difference = 0.;
    for (int n = 0; n < wdf::Engine::noteSamples; ++n) {
        const double expected = regular.step(&note[size_t(2 * n)], 2, 60, wdf::Engine::kFastLiveTolerance)[size_t(out)];
        difference = std::max(difference, std::abs(compiled.step(&note[size_t(2 * n)], 2, 60, wdf::Engine::kFastLiveTolerance)[size_t(out)] - expected));
    }
    CHECK(compiled.affineNodePreviewHits() > wdf::Engine::noteSamples * 9 / 10);
    CHECK(difference < wdf::Engine::kPreviewTolerance);
}

TEST_CASE("Preview with every route off plays a random catalogue pick like Preview with all of them",
          "[engine][circuit-plan][routes]") {
    const char* replay = std::getenv("LIVEWDF_ROUTES_SEED");
    const unsigned seed = replay ? unsigned(std::stoul(replay)) : std::random_device{}();
    std::printf("routes seed %u (LIVEWDF_ROUTES_SEED replays it)\n", seed);
    std::mt19937 pick(seed);
    // Circuits where all-off agrees; the other amps, TS-808 and DS-1A differ (route-mask-2026-12-11 README).
    const std::vector<std::vector<const char*>> pools{
        {"amps/Peavey 5150", "amps/Fender Super Reverb AB763", "amps/Hiwatt DR103", "amps/Mesa Boogie Mark IIC+",
         "amps/Fender Deluxe Reverb AB763"},
        {"pedals_fx/Fuzz Face", "pedals_fx/EHX Small Clone MN3007", "pedals_fx/Dan Armstrong Orange Squeezer",
         "pedals_fx/Marshall Guv'nor", "pedals_fx/EHX Big Muff Pi Ram's Head Violet"},
        {"studio/preamps/Neve 1073 Line Preamp EH10023", "studio/eq/Pultec MEQ-5 Mid-Range Equalizer"}};
    for (const auto& pool : pools) {
        const std::string file = std::string("schematics/") + pool[pick() % pool.size()] + ".livewdf";
        CAPTURE(seed, file);
        wdf::LiveWDFDocument document;
        std::string error;
        REQUIRE(document.loadFromFile(file, error));
        const auto circuit = wdf::circuitWithPortImpedances(document);
        const size_t input = size_t(std::ranges::find(circuit.src, document.inputId(), &wdf::Src::name) - circuit.src.begin());
        wdf::Engine on(circuit, 48000.), off(circuit, 48000.);
        const size_t output = size_t(on.nodeIndex(document.outputNet()));
        on.prepareLiveControls();
        on.prepareCircuitPlan();
        on.prepareRoutes(input, int(output), wdf::route::forMode(wdf::route::Mode::previewLive), false, document.previewPeakVolts(), false);
        on.useRoutes(wdf::route::Mode::previewLive);
        off.useRoutes(wdf::route::Mode::previewLive, 0);
        on.reset();
        off.reset();
        auto sources = on.dcValues();
        const double bias = sources[input], peak = .5 * document.previewPeakVolts();
        double signal = 0., difference = 0.;
        for (int n = 0; n < 14400; ++n) {
            const double t = (n % 4800) / 48000.;
            sources[input] = bias + peak * std::exp(-20. * t) * (std::sin(1232. * t) + .5 * std::sin(2073. * t));
            const double a = on.step(sources, 60, wdf::Engine::kPreviewTolerance)[output];
            const double b = off.step(sources, 60, wdf::Engine::kPreviewTolerance)[output];
            signal += n < 2400 ? 0. : a * a;
            difference += n < 2400 ? 0. : (a - b) * (a - b);
        }
        // The line the 20 µV stop was accepted on: past settling, within 84 dB (about 14 bits) of the signal.
        CHECK(10. * std::log10(difference / signal + 1e-300) < -84.);
    }
}

TEST_CASE("Six laws in two halves that hardly feel each other are solved as two blocks in turns", "[circuit-plan]") {
    wdf::LoadedJunctionPlan plan;
    plan.split = true;
    plan.laws.resize(6);
    plan.order.resize(6);
    plan.ends.resize(6);
    plan.reads.resize(6);
    plan.rank.resize(6);
    plan.stages.resize(6);
    plan.stageSizes.resize(6);
    plan.columns.resize(36);
    plan.gateColumns.resize(36);
    plan.mutual.assign(36, 0.);
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j) plan.mutual[size_t(i * 6 + j)] = i / 3 == j / 3 ? 1. : 1e-5;
    plan.orderLaws();
    CHECK(plan.ends[0] == 3);
    CHECK(plan.ends[3] == 6);
    CHECK(plan.resweep);
}

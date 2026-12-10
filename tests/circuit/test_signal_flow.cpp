#include <catch2.hpp>

#include <chrono>
#include <filesystem>
#include <string>
#include <vector>

#include "circuit/SignalFlow.h"
#include "circuit/spqr/SpqrDecompose.h"
#include "format/Document.h"
#include "support/CircuitCases.h"
#include "wdf/Engine.h"

// Tests for directed signal flow graph analysis, stage decomposition,
// and upgraded SPQR tree reduction with pendant extraction.

namespace {

wdf::Circuit triodeCascade3Stage() {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.0);
    c.addSrc("B+", "0", 250.0);

    // Stage 1
    c.addRes("in", "g1", 68e3);
    c.addRes("g1", "0", 1e6);
    c.addRes("B+", "p1", 100e3);
    c.addRes("k1", "0", 1.5e3);
    c.addCap("k1", "0", 22e-6);
    c.addTri("g1", "p1", "k1", "g1", lwdf_test::gridlessQuadric());

    // Coupling 1 -> 2
    c.addCap("p1", "vol1_top", 22e-9);
    c.addRes("vol1_top", "g2", 10e3);
    c.addRes("g2", "0", 1e6);

    // Stage 2
    c.addRes("B+", "p2", 100e3);
    c.addRes("k2", "0", 1.5e3);
    c.addCap("k2", "0", 22e-6);
    c.addTri("g2", "p2", "k2", "g2", lwdf_test::gridlessQuadric());

    // Coupling 2 -> 3
    c.addCap("p2", "vol2_top", 22e-9);
    c.addRes("vol2_top", "g3", 10e3);
    c.addRes("g3", "0", 1e6);

    // Stage 3
    c.addRes("B+", "p3", 100e3);
    c.addRes("k3", "0", 1.5e3);
    c.addCap("k3", "0", 22e-6);
    c.addTri("g3", "p3", "k3", "g3", lwdf_test::gridlessQuadric());

    // Output
    c.addCap("p3", "out", 22e-9);
    c.addRes("out", "0", 1e6);

    return c;
}

}  // namespace

TEST_CASE("SignalFlow: 3-stage triode cascade partitions into 3 sequential stages",
          "[signal_flow][cascade]") {
    wdf::Circuit c = triodeCascade3Stage();
    wdf::FlowGraph fg = wdf::analyzeSignalFlow(c);

    REQUIRE(fg.numElements == 3);
    REQUIRE(fg.stages.size() == 3);

    // Stage 0: V1 (element 0)
    REQUIRE(fg.stages[0].devices.size() == 1);
    CHECK(fg.stages[0].devices[0] == 0);
    CHECK_FALSE(fg.stages[0].hasFeedback);

    // Stage 1: V2 (element 1)
    REQUIRE(fg.stages[1].devices.size() == 1);
    CHECK(fg.stages[1].devices[0] == 1);
    CHECK_FALSE(fg.stages[1].hasFeedback);

    // Stage 2: V3 (element 2)
    REQUIRE(fg.stages[2].devices.size() == 1);
    CHECK(fg.stages[2].devices[0] == 2);
    CHECK_FALSE(fg.stages[2].hasFeedback);

    // Verify forward flow connections: 0 -> 1 -> 2
    CHECK(std::find(fg.flowAdj[0].begin(), fg.flowAdj[0].end(), 1) != fg.flowAdj[0].end());
    CHECK(std::find(fg.flowAdj[1].begin(), fg.flowAdj[1].end(), 2) != fg.flowAdj[1].end());

    // Verify no backward connections: 2 does not feed 1 or 0
    CHECK(std::find(fg.flowAdj[2].begin(), fg.flowAdj[2].end(), 1) == fg.flowAdj[2].end());
    CHECK(std::find(fg.flowAdj[2].begin(), fg.flowAdj[2].end(), 0) == fg.flowAdj[2].end());
}

TEST_CASE("SignalFlow: shared cathode pair forms 1 stage with mutual feedback",
          "[signal_flow][shared_cathode]") {
    wdf::Circuit c = lwdf_test::sharedCathodePair();
    wdf::FlowGraph fg = wdf::analyzeSignalFlow(c);

    REQUIRE(fg.numElements == 2);
    // Both triodes share cathode node 'k', so they form 1 SCC
    REQUIRE(fg.stages.size() == 1);
    REQUIRE(fg.stages[0].devices.size() == 2);
    CHECK(fg.stages[0].hasFeedback);
}

TEST_CASE("SignalFlow: shared cathode pair + 2 diodes partitions into 3 stages",
          "[signal_flow][shared_cathode_diodes]") {
    wdf::Circuit c = lwdf_test::sharedCathodePair();
    // Add two independent diodes
    c.addSrc("d1_in", "0", 0.0);
    c.addRes("d1_in", "d1_node", 1e3);
    c.addDiode("d1_node", "0", wdf::DiodeModel(1e-9, 1.0, 0.0), "D1");

    c.addSrc("d2_in", "0", 0.0);
    c.addRes("d2_in", "d2_node", 1e3);
    c.addDiode("d2_node", "0", wdf::DiodeModel(1e-9, 1.0, 0.0), "D2");

    wdf::FlowGraph fg = wdf::analyzeSignalFlow(c);

    REQUIRE(fg.numElements == 4); // 2 triodes + 2 diodes
    REQUIRE(fg.stages.size() == 3); // 1 triode pair stage + 2 single diode stages
}

TEST_CASE("SignalFlow: OpAmp with feedback diode clipper forms single stage",
          "[signal_flow][opamp_clipper]") {
    wdf::Circuit c;
    c.addSrc("in", "0", 0.0);
    c.addRes("in", "neg", 10e3);
    c.addRes("pos", "0", 10e3);
    c.addRes("neg", "out", 100e3); // feedback resistor
    // Anti-parallel clipping diodes in feedback loop
    c.addDiode("neg", "out", wdf::DiodeModel(1e-9, 1.0, 0.0), "D1");
    c.addDiode("out", "neg", wdf::DiodeModel(1e-9, 1.0, 0.0), "D2");
    wdf::OpAmpModel opm;
    c.addSrc("V+", "0", 15.0);
    c.addSrc("V-", "0", -15.0);
    c.addOpAmp("out", "neg", "pos", "V+", "V-", opm, "U1");

    wdf::FlowGraph fg = wdf::analyzeSignalFlow(c);

    // Active elements: D1 (0), D2 (1), U1 (2)
    REQUIRE(fg.numElements == 3);
    // Because they are all in the feedback loop, they form 1 SCC
    REQUIRE(fg.stages.size() == 1);
    REQUIRE(fg.stages[0].devices.size() == 3);
    CHECK(fg.stages[0].hasFeedback);
}

TEST_CASE("SPQR Pendant: extractPendants peels ground-terminated capacitors",
          "[spqr][pendant]") {
    using wdf::LeafKind;
    using wdf::NetEdge;

    // T-junction lowpass: Vin - R1 - junction - R2 - Vout
    // with C1 from junction to GND
    std::vector<NetEdge> edges = {
        {"in", "0", LeafKind::VoltageSource, "Vin", true},
        {"in", "j", LeafKind::Resistor, "R1", false},
        {"j", "0", LeafKind::Capacitor, "C1", false},
        {"j", "out", LeafKind::Resistor, "R2", false},
        {"out", "0", LeafKind::Resistor, "Rload", false},
    };

    std::unordered_set<std::string> rails = {"0", "gnd"};
    auto [core, pendants] = wdf::extractPendants(edges, rails);

    // C1 and Rload touch rail '0', so they are extracted as pendants
    CHECK(pendants.size() >= 1);
    for (const auto& p : pendants) {
        INFO("Pendant: " << p.edge.name << " at " << p.junction);
        CHECK((p.edge.name == "C1" || p.edge.name == "Rload"));
        CHECK((p.junction == "j" || p.junction == "out"));
    }

    // Core edges survive with reduced junction degrees
    CHECK(core.size() < edges.size());
}

TEST_CASE("SPQR Pendant: reduceToTreeWithPendants produces valid tree for T-filter",
          "[spqr][pendant_tree]") {
    using wdf::LeafKind;
    using wdf::NetEdge;

    std::vector<NetEdge> edges = {
        {"in", "0", LeafKind::VoltageSource, "Vin", true},
        {"in", "j", LeafKind::Resistor, "R1", false},
        {"j", "0", LeafKind::Capacitor, "C1", false},
        {"j", "out", LeafKind::Resistor, "R2", false},
    };

    wdf::Tree tree = wdf::reduceToTreeWithPendants(edges, {"0"});
    REQUIRE(tree.root >= 0);
    // Verify tree has all 4 components as leaves
    int leaves = 0;
    for (const auto& n : tree.nodes) {
        if (n.kind == wdf::NodeKind::Leaf)
            ++leaves;
    }
    CHECK(leaves == 4);
    std::string rendered = wdf::renderTree(tree);
    CHECK(!rendered.empty());
}

static void runUserCircuitTest(const std::string& path, bool preampOnly = false) {
    if (!std::filesystem::exists(path)) {
        WARN("user circuit not found, skipping: " << path);
        return;
    }
    std::string err;
    wdf::LiveWDFDocument doc;
    if (!doc.loadFromFile(path, err)) {
        FAIL("Failed to load " << path << ": " << err);
        return;
    }
    if (preampOnly) {
        wdf::LiveWDFDocument preamp;
        REQUIRE(doc.makePreampDocument(preamp, err));
        doc = std::move(preamp);
    }
    wdf::Circuit c = doc.toCircuit();
    (void)wdf::analyzeSignalFlow(c);
    wdf::Engine engine(c, 44100.0);

    std::vector<double> srcVals(c.src.size(), 0.0);
    for (size_t i = 0; i < c.src.size(); ++i)
        srcVals[i] = c.src[i].dc;

    int inSrcIdx = -1;
    for (size_t i = 0; i < c.src.size(); ++i) {
        if (c.src[i].name.rfind("IN", 0) == 0 || c.src[i].name == "Vin" || c.src[i].name == "in") {
            inSrcIdx = static_cast<int>(i);
            break;
        }
    }
    if (inSrcIdx < 0 && !c.src.empty()) inSrcIdx = 0;

    std::vector<double> dcNodes, dcRoots;
    engine.solveDc(dcNodes, dcRoots);

    auto t0 = std::chrono::high_resolution_clock::now();
    for (int n = 0; n < 1000; ++n) {
        if (inSrcIdx >= 0)
            srcVals[inSrcIdx] = c.src[inSrcIdx].dc + 0.1 * std::sin(2.0 * 3.14159265358979323846 * 440.0 * n / 44100.0);
        engine.step(srcVals);
    }
    auto t1 = std::chrono::high_resolution_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    CHECK(ms < 1000.0);
    // A real user circuit that chose a block partition must solve through that
    // partition. A fallback is allowed only as a guard against a stale or
    // mis-partitioned graph, not as a steady-state way of hiding a solver bug.
    const bool blockPathActive = engine.blockRoots() || engine.runtimeBlockCount() > 1;
    if (blockPathActive)
        REQUIRE(engine.blockFallbackCount() == 0);
    if (engine.blockRoots() || engine.lastRuntimeBlockUsed())
        REQUIRE(engine.lastBlockResidual() < 1e-9);
}

TEST_CASE("User Circuit: Fuzz Face (Germanium BJT)", "[user_circuits][fuzz_face]") {
    runUserCircuitTest("schematics/pedals_fx/Fuzz Face.livewdf");
}

TEST_CASE("User Circuit: Dunlop Cry Baby GCB-95", "[user_circuits][cry_baby]") {
    runUserCircuitTest("schematics/pedals_fx/Dunlop Cry Baby GCB-95.livewdf");
}

TEST_CASE("User Circuit: Ibanez TS-808 Tube Screamer", "[user_circuits][ts808]") {
    runUserCircuitTest("schematics/pedals_fx/Ibanez TS_808.livewdf");
}

TEST_CASE("User Circuit: Klon Centaur", "[user_circuits][klon]") {
    runUserCircuitTest("schematics/pedals_fx/Klon Centaur.livewdf");
}

TEST_CASE("User Circuit: Orange Rockerverb 50w", "[user_circuits][rockerverb]") {
    runUserCircuitTest("schematics/amps/Orange Rockerverb 50w.livewdf", true);
}

TEST_CASE("User Circuit: Mesa Boogie Dual Rectifier", "[user_circuits][dual_rectifier]") {
    runUserCircuitTest("schematics/amps/Mesa Boogie Dual Rectifier.livewdf", true);
}

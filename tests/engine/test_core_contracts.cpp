#include <catch2.hpp>

#include <vector>

#include "circuit/RootLayout.h"
#include "spice/Compiled.h"

// Contract guard for the pentode's root port order: the netlist names
// { plate, screen, grid, cathode }, the root ports are { pk, gk, sk } (grid
// before screen). That order is what every solver, Jacobian, DC seed and Z
// column sees; if this test fails, a port reorder has leaked into it.

TEST_CASE("pentode root layout is plate, control grid, screen grid", "[corecontracts]") {
    wdf::Circuit circuit;
    circuit.addPentode("p", "s", "g", "k", wdf::kEL34, "V1");  // nodes sort g, k, p, s
    const wdf::RootLayout layout = wdf::buildRootLayout(wdf::compile(circuit, {}));

    REQUIRE(layout.K == 3);
    REQUIRE(layout.devices.size() == 1);

    const auto& dev = layout.devices.front();
    REQUIRE(dev.kind == wdf::RootKind::Pentode);
    REQUIRE(dev.compIndex == 0);
    REQUIRE(dev.portBase == 0);
    REQUIRE(dev.numPorts == 3);
    REQUIRE(dev.numActiveRows == 3);
    REQUIRE(dev.activePorts[0] == 0);
    REQUIRE(dev.activePorts[1] == 1);
    REQUIRE(dev.activePorts[2] == 2);

    REQUIRE(layout.ports.size() == 3);
    REQUIRE(layout.ports[0].a == 2);  // plate
    REQUIRE(layout.ports[0].b == 1);  // cathode
    REQUIRE(layout.ports[1].a == 0);  // control grid
    REQUIRE(layout.ports[1].b == 1);
    REQUIRE(layout.ports[2].a == 3);  // screen grid
    REQUIRE(layout.ports[2].b == 1);

    REQUIRE(layout.redCol == std::vector<int>{0, 1, 2});
    REQUIRE(layout.redRow == std::vector<int>{0, 1, 2});
    REQUIRE(layout.nodeCol == std::vector<int>{0, 1, 2});
}

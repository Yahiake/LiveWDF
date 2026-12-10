#pragma once

// The root-port layout, in one place.
//
// A root device owns a contiguous run of R-type ports, and only some of those
// ports are independent unknowns in the reduced Newton system. Before this
// header those two facts were spelled out separately in `Network::buildNetwork`,
// `EngineCore::allocateBuffers`, `EngineCompile::solveDc` and `EngineSolve`'s
// group helpers. A new root device therefore had to be added in four places,
// and the compiler could not tell us when one of them was missed.
//
// `buildRootLayout` is the single description. It is deliberately data, not a
// solver: the device laws and the group solve still live in the engine, but the
// port order, the active rows/columns and the reduced-system mapping do not.
//
// Order is part of the contract because the closed forms and tests address
// ports by offset: devices come in `RootDevices` order, each with the ports
// its definition's `rootPorts` lists.

#include <algorithm>
#include <array>
#include <cstddef>
#include <vector>

#include "spice/Compiled.h"

namespace wdf {

/// A root device's place in `RootDevices`.
enum class RootKind {
    Triode,
    Diode,
    ControlledRes,
    Pentode,
    Jfet,
    Mosfet,
    Bjt,
    OpAmp
};

struct RootDeviceLayout {
    RootKind kind = RootKind::Triode;
    int compIndex = 0;      // index into the matching `Compiled` vector
    int portBase = 0;       // first root port
    int numPorts = 0;       // ports owned by this device
    int activeRowBase = 0;  // first reduced row/column
    int numActiveRows = 0;  // independent unknowns
    // Port offsets (relative to `portBase`) that carry the active rows. Only
    // the first `numActiveRows` entries are meaningful. The same offsets are
    // used for columns because every current root device is symmetric in that
    // respect; a future device that is not can grow this into two arrays.
    std::array<int, 3> activePorts{0, 0, 0};
};

struct RootLayout {
    std::vector<RootDeviceLayout> devices;
    std::vector<Port> ports;  // `ports[portBase + q]`, in root order
    int K = 0;                // number of device root ports
    int nRed = 0;             // size of the reduced Newton system
    std::vector<int> redCol;  // reduced column -> root port
    std::vector<int> redRow;  // root port -> reduced row, or -1
    // Root ports whose currents physically enter the linear network and hence
    // belong in node reconstruction. This is deliberately not `redCol`: the
    // BJT's e0 port is dependent (`iE = -(iC + iB)`) already represented by
    // the ce/be returns.
    std::vector<int> nodeCol;
};

inline RootLayout buildRootLayout(const Compiled& c) {
    RootLayout layout;
    int kind = 0;
    RootDevices::forEach([&]<class D>(D) {
        const auto& list = c.of<D>();
        for (int i = 0; i < static_cast<int>(list.size()); ++i) {
            const auto& e = list[static_cast<size_t>(i)];
            RootDeviceLayout dev;
            dev.kind = static_cast<RootKind>(kind);
            dev.compIndex = i;
            dev.portBase = layout.K;
            dev.numPorts = static_cast<int>(e.port.size());
            dev.activeRowBase = layout.nRed;
            if constexpr (requires { D::activeRows(e.model); })
                dev.numActiveRows = D::activeRows(e.model);
            else
                dev.numActiveRows = static_cast<int>(D::active.size());
            std::copy(D::active.begin(), D::active.end(), dev.activePorts.begin());
            int nodePorts = dev.numPorts;
            if constexpr (requires { D::nodePorts; })
                nodePorts = D::nodePorts;
            for (int q = 0; q < nodePorts; ++q)
                layout.nodeCol.push_back(dev.portBase + q);
            layout.devices.push_back(dev);
            layout.ports.insert(layout.ports.end(), e.port.begin(), e.port.end());
            layout.K += dev.numPorts;
            layout.nRed += dev.numActiveRows;
        }
        ++kind;
    });

    layout.redCol.resize(static_cast<size_t>(layout.nRed), 0);
    layout.redRow.assign(static_cast<size_t>(layout.K), -1);
    for (const auto& dev : layout.devices) {
        for (int q = 0; q < dev.numActiveRows; ++q) {
            const int port = dev.portBase + dev.activePorts[static_cast<size_t>(q)];
            layout.redCol[static_cast<size_t>(dev.activeRowBase + q)] = port;
            layout.redRow[static_cast<size_t>(port)] = dev.activeRowBase + q;
        }
    }

    return layout;
}

}  // namespace wdf

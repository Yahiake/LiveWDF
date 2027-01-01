#include "wdf/EngineStep.h"
#include "wdf/DenseSolve.h"

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>

namespace wdf {
namespace {

/// v(u, R) at every knot, from the law's own loaded current i(x) at the resistance it was solved for: v = x - R0 i.
BlockTable tabulate(const LoadedJunctionPlan::Law& law) {
    BlockTable t;
    t.nodes.resize(size_t(t.rows) * 2 * t.columns);
    for (int r = 0; r < t.rows; ++r)
        for (int side = 0; side < 2; ++side) {
            const double R = t.ohms(r), more = R - law.resistance;
            for (int k = 0; k < t.columns; ++k) {
                const double u = (side ? 1.0 : -1.0) * t.volts * (t.at<t.perOctave>(k) - 1.0);
                double low = law.lowest, high = law.highest, x = std::clamp(0.0, low, high), i, slope;
                // Newton kept inside its bracket: x + (R - R0) i(x) rises with x.
                for (int n = 0; n < 100; ++n) {
                    i = law.at(x, slope);
                    const double f = x + more * i - u;
                    (f > 0.0 ? high : low) = x;
                    double next = x - f / (1.0 + more * slope);
                    if (!(next > low && next < high)) next = .5 * (low + high);
                    if (std::abs(next - x) <= 1e-13 * (1.0 + std::abs(x))) break;
                    x = next;
                }
                const double du = (1.0 - law.resistance * slope) / (1.0 + more * slope);
                t.nodes[(2 * r + side) * t.columns + k] = {float(x - law.resistance * i), float(du), float(-i * du), 0.f};
            }
        }
    for (int r = 0; r < t.rows; ++r)
        for (int k = 0; k < 2 * t.columns; ++k) {
            const int a = std::max(r - 1, 0), b = std::min(r + 1, t.rows - 1);
            const auto du = [&](int row) { return t.nodes[size_t(row) * 2 * t.columns + k].du; };
            double slope = (du(b) - du(a)) / (t.ohms(b) - t.ohms(a));
            if (a < r && b > r) {  // the parabola through three uneven rows
                const double ha = t.ohms(r) - t.ohms(a), hb = t.ohms(b) - t.ohms(r);
                slope = ((du(r) - du(a)) / ha * hb + (du(b) - du(r)) / hb * ha) / (ha + hb);
            }
            t.nodes[size_t(r) * 2 * t.columns + k].both = float(slope);
        }
    return t;
}

std::filesystem::path cacheFile(std::uint64_t key) {
    const char *cache = std::getenv("XDG_CACHE_HOME"), *home = std::getenv("HOME");
    if (!cache && !home) return {};
    char name[32];
    std::snprintf(name, sizeof name, "%016llx.bin", static_cast<unsigned long long>(key));
    return (cache ? std::filesystem::path(cache) : std::filesystem::path(home) / ".cache") / "LiveWDF" / "block-tables" / name;
}

} // namespace

std::uint64_t EngineStep::blockKey(const LoadedJunctionPlan::Law& law) const {
    std::uint64_t key = 14695981039346656037ull;
    const auto add = [&](double v) { key = (key ^ std::bit_cast<std::uint64_t>(v)) * 1099511628211ull; key ^= key >> 29; };
    for (const double grid : {double(BlockTable::rows), double(BlockTable::columns), BlockTable::volts, double(BlockTable::lowestOctave)}) add(grid);
    for (int n = -200; n <= 200; ++n)
        for (const int d : {law.diode, law.opposite}) {
            double i = 0.0, slope;
            if (d >= 0) comp_.of<DiodeDevice>()[d].model.eval(.00001 * n * n * n / 8.0, i, slope);
            add(i);
        }
    if (law.string >= 0)
        for (const double drop : loadedJunction_.strings[law.string].firstDrop) add(drop);
    return key;
}

/// Off the audio thread: finds the groups of one diode law and its op-amps, and computes or reads their tables.
void EngineStep::prepareBlockTables() {
    auto& p = loadedJunction_;
    p.tabled.resize(p.laws.size());
    p.tables.resize(p.laws.size());
    for (int from = 0; from < int(p.laws.size()); from = p.ends[from]) {
        const int law = recogniseBlock(p, from);
        if (law < 0) continue;
        auto& table = p.tables[law];
        const auto file = cacheFile(blockKey(p.laws[law]));
        const size_t nodes = size_t(BlockTable::rows) * 2 * BlockTable::columns, bytes = nodes * sizeof(BlockTable::Node);
        table.nodes.resize(nodes);
        if (std::ifstream in(file, std::ios::binary); in.read(reinterpret_cast<char*>(table.nodes.data()), std::streamsize(bytes))) continue;
        table = tabulate(p.laws[law]);
        std::error_code failed;
        std::filesystem::create_directories(file.parent_path(), failed);
        auto part = file;
        part += std::to_string(reinterpret_cast<std::uintptr_t>(&table));
        std::ofstream(part, std::ios::binary).write(reinterpret_cast<const char*>(table.nodes.data()), std::streamsize(bytes));
        std::filesystem::rename(part, file, failed);
    }
    p.tabledRevision = -1;
}

/// The one diode law of the group at `from` when op-amps are all it has beside it, else -1.
int EngineStep::recogniseBlock(LoadedJunctionPlan& p, int from) noexcept {
    auto& b = p.tabled[from];
    b = {};
    for (int k = from; k < p.ends[from]; ++k) {
        const int i = p.order[k];
        const auto& law = p.laws[i];
        if (law.pole >= 0 && !law.regenerative() && b.amps < b.maxAmps) b.amp[b.amps++] = i;
        else if (law.diode >= 0 && law.pair < 0 && b.law < 0) b.law = i;
        else return b.law = -1;
    }
    return b.law;
}

/// The group's currents from its table. Another pass only where an op-amp reaches or leaves a limit within the sample.
bool EngineStep::solveTabledBlock(int from) noexcept {
    auto& p = loadedJunction_;
    if (p.tabled.empty()) return false;
    const int m = int(p.laws.size());
    if (p.tabledRevision != p.controlRevision) {  // a knob moved the couplings, and may have moved the groups
        for (int at = 0; at < m; at = p.ends[at])
            if (const int law = recogniseBlock(p, at); law >= 0 && p.tables[law].nodes.empty()) p.tabled[at].law = -1;
        p.tabledRevision = p.controlRevision;
    }
    auto& b = p.tabled[from];
    if (b.law < 0) return false;
    const int n = b.amps, l = b.law;
    const auto z = [&](int i, int j) { return p.mutual[i * m + j]; };
    std::array<double, TabledBlock::maxAmps + 1> held, drive, q;
    const auto member = [&](int k) { return k < n ? b.amp[k] : l; };
    for (int k = 0; k <= n; ++k) held[k] = std::exchange(p.q[member(k)], 0.0);
    for (int k = 0; k <= n; ++k) drive[k] = p.drive[member(k)] + detail::dot(&p.mutual[member(k) * m], p.q.data(), m);
    const auto putBack = [&] { for (int k = 0; k <= n; ++k) p.q[member(k)] = held[k]; return false; };
    for (int pass = 0; pass <= 2 * n; ++pass) {
        if (pass && capSolves_ && --cap_.remaining <= kRouteSteps) break;
        if (!b.eliminated) {
            // (1 - gain Z) of the free op-amps, inverted; its last column is their answer to the part's current.
            std::array<double, TabledBlock::maxAmps * TabledBlock::maxAmps> lu{};
            std::array<int, TabledBlock::maxAmps> pivot;
            for (int a = 0; a < n; ++a)
                for (int c = 0; c < n; ++c)
                    lu[a * n + c] = (a == c) - (b.side[a] || b.side[c] ? 0.0 : z(b.amp[a], b.amp[c]) / (1.0 + p.laws[b.amp[a]].resistance));
            if (n && !detail::factorLUData(lu.data(), pivot.data(), n)) return putBack();
            double R = p.laws[l].resistance - z(l, l);
            b.perMilliamp.fill(0.0);
            for (int c = 0; c < n; ++c) {
                std::array<double, TabledBlock::maxAmps> x{};
                x[c] = b.side[c] ? 0.0 : 1.0 / (1.0 + p.laws[b.amp[c]].resistance);
                detail::solveLUData(lu.data(), pivot.data(), x.data(), n);
                for (int a = 0; a < n; ++a) b.free[a * n + c] = x[a], b.perMilliamp[a] += x[a] * z(b.amp[c], l);
            }
            for (int a = 0; a < n; ++a) R -= z(l, b.amp[a]) * b.perMilliamp[a];
            b.row = BlockTable::row(R);
            if (b.row.row < 0) return putBack();
            b.eliminated = true;
        }
        std::array<double, TabledBlock::maxAmps> x;
        double u = drive[n];
        for (int a = 0; a < n; ++a) q[a] = b.side[a] < 0 ? p.low[b.amp[a]] : b.side[a] > 0 ? p.high[b.amp[a]] : 0.0;
        for (int a = 0; a < n; ++a) {
            x[a] = drive[a];
            for (int c = 0; c < n; ++c) if (b.side[c]) x[a] += z(b.amp[a], b.amp[c]) * q[c];
        }
        for (int a = 0; a < n; ++a) {
            if (!b.side[a]) for (int c = 0; c < n; ++c) q[a] += b.free[a * n + c] * x[c];
            u += z(l, b.amp[a]) * q[a];
        }
        double v;
        work_ += tableWork + 3 * n * n + m * (n + 1);
        if (!p.tables[l].volt(b.row, u, v)) return putBack();
        const double i = (u - v) / b.row.R;
        bool moved = false;
        for (int a = 0; a < n; ++a) q[a] += b.perMilliamp[a] * i;
        for (int a = 0; a < n; ++a) {
            const int amp = b.amp[a], was = b.side[a];
            double y = q[a];
            if (was) {
                y = drive[a] + z(amp, l) * i;
                for (int c = 0; c < n; ++c) y += z(amp, b.amp[c]) * q[c];
                y /= 1.0 + p.laws[amp].resistance;
            }
            b.side[a] = y < p.low[amp] ? -1 : y > p.high[amp] ? 1 : 0;
            moved |= b.side[a] != was;
        }
        if (!moved) {
            for (int a = 0; a < n; ++a) p.q[b.amp[a]] = q[a];
            p.q[l] = i;
            p.raw[l] = v + p.laws[l].resistance * i;
            return std::isfinite(i) || putBack();
        }
        b.eliminated = false;
    }
    return putBack();
}

} // namespace wdf

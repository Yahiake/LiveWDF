#include "wdf/EngineStep.h"
#include "wdf/DenseSolve.h"

#include <algorithm>

namespace wdf {
namespace {

BlockTable tabulate(const LoadedJunctionPlan::Law& law) {
    BlockTable t;
    for (int row = 0; row < t.rows; ++row)
        for (const double side : {-t.volts, t.volts}) {
            const double more = t.power(t.leastOhms + double(row) / t.rowsPerOctave) - law.resistance;
            double x = 0.0;
            for (int k = 0; k < t.knots; ++k) {
                const double u = side * (t.power(double(k) / t.perOctave) - 1.0);
                // Newton kept inside its bracket, from the last knot's answer: x + (R - R0) i(x) rises with x.
                double low = law.lowest, high = law.highest, i, slope;
                for (int n = 0; n < 60; ++n) {
                    i = law.at(x, slope);
                    const double f = x + more * i - u, last = x;
                    (f > 0.0 ? high : low) = x;
                    x -= f / (1.0 + more * slope);
                    if (!(x > low && x < high)) x = .5 * (low + high);
                    if (std::abs(x - last) < 1e-6) break;
                }
                t.value.push_back(float(x - law.resistance * law.at(x, slope)));
            }
        }
    return t;
}

} // namespace

/// Off the audio thread: a table for every group of one diode law and its op-amps the screen had to correct more than once a sample.
void EngineStep::prepareBlockTables(LoadedJunctionPlan& p) {
    p.tabled.resize(p.laws.size());
    p.tables.resize(p.laws.size());
    for (int from = 0; from < int(p.laws.size()); from = p.ends[from])
        if (const int law = recogniseBlock(p, from); law >= 0 && 4 * p.corrections[from] >= 5 * p.solves) p.tables[law] = tabulate(p.laws[law]);
    p.tabledRevision = -1;
}

/// The one diode law of the group at `from` when op-amps are all it has beside it, else -1.
int EngineStep::recogniseBlock(LoadedJunctionPlan& p, int from) noexcept {
    auto& b = p.tabled[from] = {};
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
    if (p.tables.empty()) return false;
    const int m = int(p.laws.size());
    if (p.tabledRevision != p.controlRevision) {  // a knob moved the couplings, and may have moved the groups
        for (int at = 0; at < m; at = p.ends[at])
            if (const int law = recogniseBlock(p, at); law >= 0 && p.tables[law].value.empty()) p.tabled[at].law = -1;
        p.tabledRevision = p.controlRevision;
    }
    auto& b = p.tabled[from];
    if (b.law < 0) return false;
    const int n = b.amps, l = b.law;
    const auto& law = p.laws[l];
    const auto z = [&](int i, int j) { return p.mutual[i * m + j]; };
    const auto member = [&](int k) { return k < n ? b.amp[k] : l; };
    std::array<double, TabledBlock::maxAmps + 1> held, drive, q;
    for (int k = 0; k <= n; ++k) held[k] = std::exchange(p.q[member(k)], 0.0);
    for (int k = 0; k <= n; ++k) drive[k] = p.drive[member(k)] + detail::dot(&p.mutual[member(k) * m], p.q.data(), m);
    for (int pass = 0; pass <= 2 * n; ++pass) {
        if (pass && capSolves_ && --cap_.remaining <= kRouteSteps) break;
        if (!b.eliminated) {
            for (int a = 0; a < n; ++a) {
                for (int c = 0; c < n; ++c)
                    b.factors[a * n + c] = (a == c ? b.side[a] ? 1.0 : 1.0 + p.laws[b.amp[a]].resistance : 0.0) - (b.side[a] ? 0.0 : z(b.amp[a], b.amp[c]));
                b.perMilliamp[a] = b.side[a] ? 0.0 : z(b.amp[a], l);
            }
            if (!detail::factorLUData(b.factors.data(), b.pivot.data(), n)) break;
            detail::solveLUData(b.factors.data(), b.pivot.data(), b.perMilliamp.data(), n);
            b.R = law.resistance - z(l, l);
            for (int a = 0; a < n; ++a) b.R -= z(l, b.amp[a]) * b.perMilliamp[a];
            b.eliminated = true;
        }
        for (int a = 0; a < n; ++a) q[a] = b.side[a] < 0 ? p.low[b.amp[a]] : b.side[a] > 0 ? p.high[b.amp[a]] : drive[a];
        detail::solveLUData(b.factors.data(), b.pivot.data(), q.data(), n);
        double u = drive[n], v, slope;
        for (int a = 0; a < n; ++a) u += z(l, b.amp[a]) * q[a];
        work_ += tableWork + 3 * n * n + m * (n + 1);
        if (!p.tables[l].volt(u, b.R, v)) break;
        const double more = b.R - law.resistance, x = v + law.resistance * (u - v) / b.R, y = law.at(x, slope);
        const double step = (u - x - more * y) / (1.0 + more * slope), i = y + slope * step;
        bool moved = false;
        for (int a = 0; a < n; ++a) q[a] += b.perMilliamp[a] * i;
        for (int a = 0; a < n; ++a) {
            const int amp = b.amp[a];
            double free = drive[a] + z(amp, l) * i;
            for (int c = 0; c < n; ++c) free += z(amp, b.amp[c]) * q[c];
            free /= 1.0 + p.laws[amp].resistance;
            const int was = std::exchange(b.side[a], free < p.low[amp] ? -1 : free > p.high[amp] ? 1 : 0);
            moved |= b.side[a] != was;
        }
        if (moved) {
            b.eliminated = false;
            continue;
        }
        if (!std::isfinite(i)) break;
        for (int a = 0; a < n; ++a) p.q[b.amp[a]] = q[a];
        p.q[l] = i;
        p.raw[l] = x + step;
        return true;
    }
    for (int k = 0; k <= n; ++k) p.q[member(k)] = held[k];
    return false;
}

} // namespace wdf

#pragma once

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>

#include "wdf/DenseTopology.h"

namespace wdf::solver {

/// Root devices that answer each other within a sample, as a small root of their own. The other groups' currents reach
/// it as part of its open-circuit voltages.
struct FeedbackGroup {
    std::vector<RootDevice> devices;  ///< on the group's own ports
    std::vector<int> ports, active, others;  ///< root ports: all its own, those that conduct, and those whose currents reach it
    std::vector<int> activeRow, used, pivots;
    std::vector<unsigned char> pins;  ///< a triode's plate domain, by its first port
    std::vector<double> Z, in;  ///< by local port: its own active currents, and the others'
    std::vector<double> Zused;  ///< the columns of `Z` that conduct now, `used`
    std::vector<double> open, by, next, v, i, J, A, b, c;

    FeedbackGroup(const std::vector<int>& members, const std::vector<RootDevice>& root, const std::vector<double>& z, int K) {
        for (const int g : members) {
            RootDevice dev = root[static_cast<size_t>(g)];
            const int from = dev.portBase;
            dev.portBase = static_cast<int>(ports.size());
            for (int k = 0; k < dev.numActiveRows; ++k)
                activeRow.push_back(activePort(dev, k)), active.push_back(activeRow.back() - dev.portBase + from);
            for (int r = 0; r < dev.numPorts; ++r)
                ports.push_back(from + r);
            devices.push_back(dev);
        }
        for (const RootDevice& dev : root)
            for (int k = 0; k < dev.numActiveRows; ++k)
                if (const int c = activePort(dev, k); std::ranges::find(ports, c) == ports.end() &&
                        std::ranges::any_of(ports, [&](int r) { return std::abs(z[static_cast<size_t>(r) * K + c]) > 1e-9; }))
                    others.push_back(c);
        const size_t n = ports.size(), m = active.size();
        for (auto* x : {&open, &by, &next, &v, &i})
            x->assign(n, 0.0);
        Z.assign(n * m, 0.0), in.assign(n * others.size(), 0.0), J.assign(n * n, 0.0), A.assign(m * m, 0.0), b.assign(m, 0.0), c = b, Zused = Z;
        used.reserve(m), pivots.assign(m, 0), pins.assign(n, 0);
        read(z, K);
    }

    void read(const std::vector<double>& z, int K) noexcept {
        for (size_t r = 0; r < ports.size(); ++r) {
            const double* row = z.data() + static_cast<size_t>(ports[r]) * K;
            for (size_t c = 0; c < active.size(); ++c)
                Z[r * active.size() + c] = row[active[c]];
            for (size_t c = 0; c < others.size(); ++c)
                in[r * others.size() + c] = row[others[c]];
        }
        used.clear();
    }

    /// Leave out the currents that are zero whatever the step, such as a grid's below conduction.
    void use() noexcept {
        const int n = static_cast<int>(ports.size()), m = static_cast<int>(active.size());
        int u = 0;
        bool same = true;
        for (int k = 0; k < m; ++k) {
            const double* s = J.data() + activeRow[k] * n;
            if (i[activeRow[k]] == 0.0 && std::all_of(s, s + n, [](double x) { return x == 0.0; }))
                continue;
            same &= u < static_cast<int>(used.size()) && used[u] == k;
            u < static_cast<int>(used.size()) ? void(used[u] = k) : used.push_back(k);
            ++u;
        }
        if (same && u == static_cast<int>(used.size()))
            return;
        used.resize(u);
        for (int r = 0; r < n; ++r)
            for (int k = 0; k < u; ++k)
                Zused[r * u + k] = Z[r * m + used[k]];
    }

    /// The devices whose currents loop through each other by more than `weakLoop` within a sample, in signal order.
    /// `slope` is each device's own response with its ports loaded. Judged current by current: the worst case
    /// multiplied along a whole path puts every compressor into one group.
    static std::vector<std::vector<int>> find(const std::vector<RootDevice>& root, const std::vector<double>& z, int K, const std::vector<double>& slope) {
        constexpr double weakLoop = .03;
        const int n = static_cast<int>(root.size());
        const auto gain = [&](const RootDevice& to, int i, int j) {
            double sum = 0.0;
            for (int k = to.portBase; k < to.portBase + to.numPorts; ++k)
                sum += slope[static_cast<size_t>(i) * K + k] * std::abs(z[static_cast<size_t>(k) * K + j]);
            return sum;
        };
        std::vector<int> of(static_cast<size_t>(n));
        std::iota(of.begin(), of.end(), 0);
        std::vector<double> drive(static_cast<size_t>(n) * n, 0.0);
        for (int g = 0; g < n; ++g)
            for (int h = 0; h < g; ++h) {
                double loop = 0.0;
                for (int a = 0; a < root[g].numActiveRows; ++a)
                    for (int b = 0; b < root[h].numActiveRows; ++b) {
                        const int i = activePort(root[g], a), j = activePort(root[h], b);
                        const double to = gain(root[g], i, j), back = gain(root[h], j, i);
                        loop = std::max(loop, to * back);
                        drive[g * n + h] = std::max(drive[g * n + h], to), drive[h * n + g] = std::max(drive[h * n + g], back);
                    }
                if (loop > weakLoop)
                    std::ranges::replace(of, int(of[g]), int(of[h]));
            }
        std::vector<std::vector<int>> left, ordered;
        for (int first = 0; first < n; ++first) {
            std::vector<int> members;
            for (int g = 0; g < n; ++g)
                if (of[g] == first)
                    members.push_back(g);
            if (!members.empty())
                left.push_back(members);
        }
        // Next comes the group that what is left drives least.
        while (!left.empty()) {
            const auto driven = [&](const std::vector<int>& group) {
                double most = 0.0;
                for (const auto& other : left)
                    for (const int g : group)
                        for (const int h : other)
                            if (&other != &group)
                                most = std::max(most, drive[g * n + h]);
                return most;
            };
            const auto next = std::ranges::min_element(left, {}, driven);
            ordered.push_back(*next);
            left.erase(next);
        }
        return ordered;
    }
};

} // namespace wdf::solver

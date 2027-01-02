#include "wdf/ModalMap.h"

#include <algorithm>
#include <cmath>

#include "spice/Dense.h"
#include "wdf/DenseSolve.h"
#include "wdf/Eigenvalues.h"

namespace wdf::detail {

void ModalMap::build(const std::vector<double>& rows, int width, std::vector<int> stateColumns, int firstRead) {
    *this = {};
    const int n = int(stateColumns.size()), count = int(rows.size()) / width, lanes = (n + 3) & ~3;
    std::vector<double> a;
    for (int r = 0; r < n; ++r)
        for (const int column : stateColumns) a.push_back(rows[size_t(r) * width + column]);
    auto roots = eigenvalues(a, n);
    std::erase_if(roots, [](Complex root) { return root.imag() < 0.0; });
    std::ranges::stable_partition(roots, [](Complex root) { return root.imag() > 0.0; });

    // A mode's shape by inverse iteration from a start of its own, so that equal roots get shapes of their own.
    Dense shapes(n, std::vector<double>(n)), modes(n, std::vector<double>(n));
    int mode = 0;
    for (const Complex root : roots) {
        std::vector<double> start(size_t(n) * 2);
        for (int i = 0; i < n; ++i) start[2 * i] = std::cos(double(i + 1) * (mode + 1));
        for (int pass = 0; pass < 3; ++pass) {
            const auto x = resolvent(a, start, n, root + 1e-14 * std::max(1.0, std::abs(root)));
            double size = 0.0;
            for (int i = 0; i < n; ++i) size = std::hypot(size, std::abs(x[2 * i] + Complex(0, 1) * x[2 * i + 1]));
            for (int i = 0; i < n; ++i) {
                const Complex shape = (x[2 * i] + Complex(0, 1) * x[2 * i + 1]) / size;
                start[2 * i] = shape.real(), start[2 * i + 1] = shape.imag();
            }
        }
        for (int pair = 0; pair <= (root.imag() > 0.0) && mode < n; ++pair, ++mode)
            for (int i = 0; i < n; ++i) shapes[i][mode] = start[2 * i + pair];
    }
    if (!n || mode != n) return;
    for (int i = 0; i < n; ++i) modes[i][i] = 1.0;
    auto factors = shapes;
    if (!solveInPlace(factors, modes)) return;

    const auto size = [](const Dense& m) {
        double sum = 0.0;
        for (const auto& row : m) sum += dot(row.data(), row.data(), int(row.size()));
        return std::sqrt(sum);
    };
    if (!(size(shapes) * size(modes) < 1e9)) return;
    const auto byMode = [&](const double* row, int column) {
        double sum = 0.0;
        for (int i = 0; i < n; ++i) sum += row[i] * shapes[i][column];
        return sum;
    };
    // What one mode still hands another is rounding, or the basis is not one of modes.
    own.resize(lanes), other.resize(lanes);
    const int paired = 2 * int(std::ranges::count_if(roots, [](Complex root) { return root.imag() > 0.0; }));
    for (int c = 0; c < n; ++c) {
        std::vector<double> moved(n);
        for (int r = 0; r < n; ++r) moved[r] = byMode(&a[size_t(r) * n], c);
        for (int r = 0; r < n; ++r) {
            const double gain = dot(modes[r].data(), moved.data(), n);
            if (r == c) own[r] = gain;
            else if (r < paired && r == (c ^ 1)) other[r] = gain;
            else if (!(std::abs(gain) < 1e-9)) return;
        }
    }

    for (int column = 0; column < width; ++column) {
        bool any = false;
        for (int r = 0; r < count; ++r) any |= rows[size_t(r) * width + column] != 0.0;
        if (!any || std::ranges::find(stateColumns, column) != stateColumns.end()) continue;
        sources.push_back(column);
        for (int r = 0; r < lanes; ++r) {
            double sum = 0.0;
            for (int i = 0; r < n && i < n; ++i) sum += modes[r][i] * rows[size_t(i) * width + column];
            drive.push_back(sum);
        }
    }
    const int inputs = (lanes + int(sources.size()) + 3) & ~3;
    seen.resize(size_t(count - firstRead) * inputs);
    for (int r = firstRead; r < count; ++r) {
        double* out = &seen[size_t(r - firstRead) * inputs];
        const double* row = &rows[size_t(r) * width];
        std::vector<double> byState;
        for (const int column : stateColumns) byState.push_back(row[column]);
        for (int c = 0; c < n; ++c) out[c] = byMode(byState.data(), c);
        for (size_t s = 0; s < sources.size(); ++s) out[lanes + s] = row[sources[s]];
    }
    // Slow modes that are nearly parallel can pass all that and still settle elsewhere than the whole map.
    const int fed = int(sources.size());
    Dense loop(n, std::vector<double>(n)), settled(n, std::vector<double>(fed));
    for (int r = 0; r < n; ++r) {
        for (int c = 0; c < n; ++c) loop[r][c] = (r == c) - a[size_t(r) * n + c];
        for (int s = 0; s < fed; ++s) settled[r][s] = rows[size_t(r) * width + sources[s]];
    }
    if (!solveInPlace(loop, settled)) return;
    std::vector<double> dc(size_t(n) * fed);
    for (int r = 0; r < n; ++r) {
        const int mate = r < paired ? r ^ 1 : r;
        // A capacitor straight across a source has its mode at -1 in the whole map too.
        if (!(own[r] * own[mate] - other[r] * other[mate] < 1.0 + 1e-12)) return;
        const double rest = (1.0 - own[r]) * (1.0 - own[mate]) - other[r] * other[mate];
        for (int s = 0; s < fed; ++s)
            dc[size_t(r) * fed + s] = ((1.0 - own[mate]) * drive[size_t(s) * lanes + r] + other[r] * drive[size_t(s) * lanes + mate]) / rest;
    }
    for (int r = firstRead; r < count; ++r)
        for (int s = 0; s < fed; ++s) {
            double whole = 0.0, modal = 0.0;
            for (int i = 0; i < n; ++i) {
                whole += rows[size_t(r) * width + stateColumns[i]] * settled[i][s];
                modal += seen[size_t(r - firstRead) * inputs + i] * dc[size_t(i) * fed + s];
            }
            if (!(std::abs(whole - modal) <= 1e-6 * std::max(1.0, std::abs(whole)))) return;
        }
    for (int i = 0; i < n; ++i) {
        toStates.insert(toStates.end(), shapes[i].begin(), shapes[i].end());
        toModes.insert(toModes.end(), modes[i].begin(), modes[i].end());
    }
    states = std::move(stateColumns);
    for (auto* x : {&before, &now, &next}) x->resize(inputs);
    span.resize(size_t(modeSpan + 1) * inputs), heard.resize(size_t(count - firstRead) * modeSpan);
    if (TransferMap whole(rows, width), part(seen, inputs); 2 * own.size() + drive.size() + part.values.size() < whole.values.size())
        read = std::move(part);
}

void ModalMap::enter(const std::vector<double>& inputs) noexcept {
    const size_t n = states.size();
    for (size_t m = 0; m < n; ++m) {
        now[m] = 0.0;
        for (size_t i = 0; i < n; ++i) now[m] += toModes[m * n + i] * inputs[states[i]];
    }
}

void ModalMap::leave(const std::vector<double>& modes, std::vector<double>& inputs) const noexcept {
    const size_t n = states.size();
    for (size_t i = 0; i < n; ++i) inputs[states[i]] = dot(&toStates[i * n], modes.data(), int(n));
}

void ModalMap::step(const std::vector<double>& inputs) noexcept {
    const size_t modes = own.size();
    for (size_t s = 0; s < sources.size(); ++s) now[modes + s] = inputs[sources[s]];
    runtimeKernels().stepModes(own.data(), other.data(), drive.data(), now.data(), next.data(), int(modes), int(sources.size()));
    read.apply(now);
}

// A bank of parallel second-order sections, a vector of modes and a block of samples at a time (as chowdsp_utils' ModalFilterBank).
void ModalMap::run(const std::vector<double>& inputs, int column, const double* moving) noexcept {
    const auto& kernels = runtimeKernels();
    const size_t modes = own.size(), width = now.size();
    std::copy_n(now.begin(), modes, span.begin());
    for (int t = 0; t < modeSpan; ++t) {
        double* x = &span[size_t(t) * width];
        for (size_t s = 0; s < sources.size(); ++s) x[modes + s] = sources[s] == column ? moving[t] : inputs[sources[s]];
        kernels.stepModes(own.data(), other.data(), drive.data(), x, x + width, int(modes), int(sources.size()));
    }
    kernels.readModes(seen.data(), span.data(), heard.data(), int(seen.size() / width), int(width));
}

void ModalMap::commit(int samples) noexcept {
    const double* last = &span[size_t(samples - 1) * now.size()];
    std::copy_n(last, own.size(), before.begin());
    std::copy_n(last + now.size(), own.size(), now.begin());
}

}  // namespace wdf::detail

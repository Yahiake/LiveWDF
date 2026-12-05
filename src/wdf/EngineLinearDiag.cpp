// Diag only, not for merging: measure the linear network per sample and the
// direct maps (states, sources, ii) -> vOc, next states, read nodes.
#include "wdf/EngineStep.h"

#include <atomic>
#include <cstdio>
#include <set>

namespace wdf {

namespace {
std::atomic<int> nextLinDiagId{0};

double dot(const double* row, const double* x, int width) noexcept {
    double s = 0.0;
    for (int j = 0; j < width; ++j)
        s += row[j] * x[j];
    return s;
}

void countNonzeros(const std::vector<double>& map, int rows, int width, long long& exact, long long& pruned) {
    exact = pruned = 0;
    for (int r = 0; r < rows; ++r) {
        const double* row = map.data() + size_t(r) * width;
        double big = 0.0;
        for (int j = 0; j < width; ++j)
            big = std::max(big, std::abs(row[j]));
        for (int j = 0; j < width; ++j) {
            exact += row[j] != 0.0;
            pruned += std::abs(row[j]) > 1e-12 * big;
        }
    }
}
}  // namespace

void EngineStep::linDiagBuild() {
    auto& d = linDiag_;
    d.revision = linearRebuilds();
    ++d.rebuilds;
    const int S = nCaps_ + nInds_, src = S, one = S + nsrc_, isrc = one + 1, roots = isrc + nIsrc_;
    const int W = d.width = roots + K_;
    d.x.assign(W, 0.0);
    d.nodeMap.assign(size_t(N_ + 1) * W, 0.0);
    const auto addOffset = [&](double* row, const AffineOffset& off, double gain) {
        row[one] += gain * off.c0;
        for (const auto& [s, f] : off.coef)
            if (s < nsrc_)
                row[src + s] += gain * f;
    };
    for (int n = 0; n < N_; ++n) {
        double* row = d.nodeMap.data() + size_t(n) * W;
        for (int j = xeRowOffsets_[n]; j < xeRowOffsets_[n + 1]; ++j) {
            const int port = net_.liveCols[xeCols_[j]];
            const double gain = xeVals_[j];
            if (net_.capOf[port] >= 0) row[net_.capOf[port]] += gain;
            if (net_.indOf[port] >= 0) row[nCaps_ + net_.indOf[port]] -= gain;
            addOffset(row, net_.eoffAff[port], -gain);
        }
        for (int j = xrRowOffsets_[n]; j < xrRowOffsets_[n + 1]; ++j)
            row[roots + xrCols_[j]] -= xrVals_[j];
    }
    for (const auto& e : isrcRows_)
        d.nodeMap[size_t(e.node) * W + isrc + e.src] -= e.val;
    const auto node = [&](int n) { return d.nodeMap.data() + size_t(n < 0 ? N_ : n) * W; };

    d.vocMap.assign(size_t(K_) * W, 0.0);
    for (int r = 0; r < K_; ++r) {
        double* row = d.vocMap.data() + size_t(r) * W;
        const double *a = node(rootPortInfo_[r].a), *b = node(rootPortInfo_[r].b);
        for (int j = 0; j < roots; ++j)
            row[j] = a[j] - b[j];
        addOffset(row, net_.roffAff[r], 1.0);
    }
    d.stateMap.assign(size_t(S) * W, 0.0);
    const auto state = [&](int col, int a, int b, int port, double self) {
        double* row = d.stateMap.data() + size_t(col) * W;
        const double *pa = node(a), *pb = node(b);
        for (int j = 0; j < W; ++j)
            row[j] = 2.0 * (pa[j] - pb[j]);
        addOffset(row, net_.eoffAff[port], 2.0);
        row[col] += self;
    };
    for (const auto& u : capBoth_) state(u.capIdx, u.epA, u.epB, u.portIdx, -1.0);
    for (const auto& u : capToGnd_) state(u.capIdx, u.ep, -1, u.portIdx, -1.0);
    for (const auto& u : capFromGnd_) state(u.capIdx, -1, u.ep, u.portIdx, -1.0);
    for (const auto& u : capZero_) state(u.capIdx, -1, -1, u.portIdx, -1.0);
    for (const auto& u : indBoth_) state(nCaps_ + u.indIdx, u.epA, u.epB, u.portIdx, 1.0);
    for (const auto& u : indToGnd_) state(nCaps_ + u.indIdx, u.ep, -1, u.portIdx, 1.0);
    for (const auto& u : indFromGnd_) state(nCaps_ + u.indIdx, -1, u.ep, u.portIdx, 1.0);
    for (const auto& u : indZero_) state(nCaps_ + u.indIdx, -1, -1, u.portIdx, 1.0);

    std::set<int> reads(d.external.begin(), d.external.end());
    const auto sense = [&](int a, int b) { reads.insert(a); reads.insert(b); };
    for (const auto& p : photoresistors_) sense(p.sensePos, p.senseNeg);
    for (const auto& v : vcas_) sense(v.control, v.reference);
    for (const auto& o : otas_) sense(o.bias.pos, o.bias.neg);
    for (const auto& b : dbx200Biases_) sense(b.bases.pos, b.bases.neg);
    for (const auto& b : bucketBrigades_) { sense(b.input.pos, b.input.neg); sense(b.clock.pos, b.clock.neg); }
    for (const auto& r : rmsDetectors_) sense(r.input.pos, r.input.neg);
    for (const auto& h : heldRails_)
        for (const auto& [j, sign] : h.ports) sense(net_.epA[j], net_.epB[j]);
    reads.erase(-1);
    reads.erase(N_);
    d.reads.assign(reads.begin(), reads.end());

    d.colMax.assign(W, 0.0);
    for (int n = 0; n < N_; ++n)
        for (int j = 0; j < W; ++j)
            d.colMax[j] = std::max(d.colMax[j], std::abs(d.nodeMap[size_t(n) * W + j]));
    std::vector<double> readMap;
    for (int n : d.reads)
        readMap.insert(readMap.end(), node(n), node(n) + W);
    countNonzeros(d.vocMap, K_, W, d.nnzVoc, d.nnzVocTiny);
    countNonzeros(d.stateMap, S, W, d.nnzState, d.nnzStateTiny);
    countNonzeros(readMap, int(d.reads.size()), W, d.nnzRead, d.nnzReadTiny);
}

void EngineStep::linDiagInputs(const double* sources, size_t count, int variant) {
    auto& d = linDiag_;
    if (!d.init) {
        d.init = true;
        const char* env = std::getenv("LIVEWDF_LINEAR_DIMS");
        d.on = env && *env == '1';
        d.id = nextLinDiagId++;
    }
    if (!d.on)
        return;
    if (variant >= 0) {
        ++d.variants[variant];
        return;
    }
    if (d.revision != linearRebuilds())
        linDiagBuild();
    const int S = nCaps_ + nInds_;
    std::copy(capState_.begin(), capState_.end(), d.x.begin());
    std::copy(indState_.begin(), indState_.end(), d.x.begin() + nCaps_);
    for (int s = 0; s < nsrc_; ++s)
        d.x[S + s] = size_t(s) < count ? sources[s] : 0.0;
    d.x[S + nsrc_] = 1.0;
    std::copy(isCur_.begin(), isCur_.end(), d.x.begin() + S + nsrc_ + 1);
    d.haveInputs = !hasAdjustedLiveTransfer();
    if (!d.haveInputs)
        ++d.variants[5];
}

void EngineStep::linDiagVoc() {
    auto& d = linDiag_;
    if (!d.on || !d.haveInputs)
        return;
    for (int r = 0; r < K_; ++r) {
        d.errVoc = std::max(d.errVoc, std::abs(dot(d.vocMap.data() + size_t(r) * d.width, d.x.data(), d.width) - vOc_[r]));
        d.magVoc = std::max(d.magVoc, std::abs(vOc_[r]));
    }
}

void EngineStep::linDiagCommit() {
    auto& d = linDiag_;
    if (!d.on)
        return;
    ++d.samples;
    if (d.haveInputs) {
        const int W = d.width, S = nCaps_ + nInds_;
        std::copy(ii_.begin(), ii_.end(), d.x.begin() + (W - K_));
        for (int c = 0; c < S; ++c) {
            const double now = c < nCaps_ ? capState_[c] : indState_[c - nCaps_];
            d.errState = std::max(d.errState, std::abs(dot(d.stateMap.data() + size_t(c) * W, d.x.data(), W) - now));
            d.magState = std::max(d.magState, std::abs(now));
        }
        for (int n : d.reads) {
            d.errRead = std::max(d.errRead, std::abs(dot(d.nodeMap.data() + size_t(n) * W, d.x.data(), W) - node_[n]));
            d.magRead = std::max(d.magRead, std::abs(node_[n]));
        }
        double maxNode = 0.0;
        for (int n = 0; n < N_; ++n) {
            d.errNode = std::max(d.errNode, std::abs(dot(d.nodeMap.data() + size_t(n) * W, d.x.data(), W) - node_[n]));
            maxNode = std::max(maxNode, std::abs(node_[n]));
        }
        double bound = 0.0;
        for (int j = 0; j < W; ++j)
            bound += d.colMax[j] * std::abs(d.x[j]);
        d.boundPass += bound <= lim_.maxNodeVolts;
        // Incremental bound: exact max at each 128-sample reset, then grow by the input change.
        if (d.incBound >= 0 && d.xPrev.size() == size_t(W) && d.compared % 128 != 0) {
            for (int j = 0; j < W; ++j)
                d.incBound += d.colMax[j] * std::abs(d.x[j] - d.xPrev[j]);
            d.incPass += d.incBound <= lim_.maxNodeVolts;
        } else {
            d.incBound = maxNode;
            ++d.incPass;
        }
        d.xPrev = d.x;
        d.maxBoundRatio = std::max(d.maxBoundRatio, bound / lim_.maxNodeVolts);
        d.maxNode = std::max(d.maxNode, maxNode);
        ++d.compared;
    }
    d.haveInputs = false;
    if (d.samples % 24000 == 0)
        linDiagReport();
}

void EngineStep::linDiagReport() {
    // The caller declares its reads after the first build; fold them in.
    for (int e : linDiag_.external)
        if (e >= 0 && e < N_ && !std::binary_search(linDiag_.reads.begin(), linDiag_.reads.end(), e)) {
            linDiagBuild();
            break;
        }
    const auto& d = linDiag_;
    // Rows the existing Xe/Xr products must still produce if restricted to what is read.
    std::set<int> rows(d.reads.begin(), d.reads.end());
    for (const auto& p : rootPortInfo_) { rows.insert(p.a); rows.insert(p.b); }
    for (const auto& u : capBoth_) { rows.insert(u.epA); rows.insert(u.epB); }
    for (const auto& u : capToGnd_) rows.insert(u.ep);
    for (const auto& u : capFromGnd_) rows.insert(u.ep);
    for (const auto& u : indBoth_) { rows.insert(u.epA); rows.insert(u.epB); }
    for (const auto& u : indToGnd_) rows.insert(u.ep);
    for (const auto& u : indFromGnd_) rows.insert(u.ep);
    rows.erase(-1);
    rows.erase(N_);
    long long xeRows = 0, xrRows = 0, portRows = 0;
    for (int n : rows) {
        xeRows += xeRowOffsets_[n + 1] - xeRowOffsets_[n];
        xrRows += xrRowOffsets_[n + 1] - xrRowOffsets_[n];
    }
    {
        std::set<int> ports;
        for (const auto& p : rootPortInfo_) { ports.insert(p.a); ports.insert(p.b); }
        ports.erase(N_);
        portRows = static_cast<long long>(ports.size());
    }
    std::fprintf(stderr, "LINROWS id=%d rowsNeeded=%zu portRows=%lld xeNnzNeeded=%lld xrNnzNeeded=%lld\n",
                 d.id, rows.size(), portRows, xeRows, xrRows);
    const long long S = nCaps_ + nInds_, R = static_cast<long long>(d.reads.size()), W = d.width;
    const long long vocCols = W - K_;
    const long long xe = static_cast<long long>(xeVals_.size()), xr = static_cast<long long>(xrVals_.size());
    const long long tail = static_cast<long long>(isrcRows_.size()) + 2LL * K_;
    const long long preCompiled = static_cast<long long>(N_) * (S + nsrc_ + 1) + tail;
    const long long preSparse = nLive_ + xe + tail;
    const long long preFactors = nLive_ + static_cast<long long>(networkFactors_.operations()) + tail;
    const long long post = xr + 2LL * N_ + 2 * S;
    const long long denseMaps = K_ * vocCols + S * W + R * W + W;
    const long long sparseMaps = d.nnzVoc + d.nnzState + d.nnzRead + W;
    std::fprintf(stderr,
        "LINDIMS id=%d samples=%lld rebuilds=%lld N=%d K=%d caps=%d inds=%d src=%d isrc=%d live=%d nnzXe=%lld nnzXr=%lld "
        "nnzIsrc=%zu factorOps=%zu factors=%d packed=%d compiledDrive=%d affineNodes=%d "
        "var[drive,factors,packed,sparse,affine,adjusted,rejected]=%lld,%lld,%lld,%lld,%lld,%lld,%lld "
        "reads=%lld ext=%zu commitPorts=%lld ops_pre[compiled,sparse,factors]=%lld,%lld,%lld ops_post=%lld "
        "maps_dense=%lld maps_sparse=%lld nnz[voc,state,read]=%lld,%lld,%lld pruned=%lld,%lld,%lld "
        "err[voc,state,read,allnodes]=%.3g,%.3g,%.3g,%.3g mag[voc,state,read]=%.3g,%.3g,%.3g "
        "bound pass=%lld/%lld maxRatio=%.3g maxNode=%.4g incPass=%lld\n",
        d.id, d.samples, d.rebuilds, N_, K_, nCaps_, nInds_, nsrc_, nIsrc_, nLive_, xe, xr,
        isrcRows_.size(), networkFactors_.operations(), int(networkFactors_.active), int(hasPackedDrivePlan()),
        int(hasLinearDrivePlan()), int(affineNodes_.revision == linearRebuilds()),
        d.variants[0], d.variants[1], d.variants[2], d.variants[3], d.variants[4], d.variants[5], d.variants[6],
        R, d.external.size(), S, preCompiled, preSparse, preFactors, post, denseMaps, sparseMaps,
        d.nnzVoc, d.nnzState, d.nnzRead, d.nnzVocTiny, d.nnzStateTiny, d.nnzReadTiny,
        d.errVoc, d.errState, d.errRead, d.errNode, d.magVoc, d.magState, d.magRead,
        d.boundPass, d.compared, d.maxBoundRatio, d.maxNode, d.incPass);
}

}  // namespace wdf

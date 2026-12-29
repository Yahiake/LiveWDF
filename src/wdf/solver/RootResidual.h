#pragma once

#include <vector>
#include <cmath>
#include <algorithm>
#include <cstddef>

#include "wdf/DenseTopology.h"
#include "spice/Compiled.h"
#include "devices/Diode.h"
#include "devices/Triode.h"
#include "devices/Pentode.h"
#include "devices/Bjt.h"
#include "devices/OpAmp.h"
#include "wdf/solver/RootJacobian.h"
#include "wdf/solver/SmoothLaws.h"

#if defined(_MSC_VER)
#define LIVEWDF_RESTRICT __restrict
#elif defined(__GNUC__) || defined(__clang__)
#define LIVEWDF_RESTRICT __restrict__
#else
#define LIVEWDF_RESTRICT
#endif

namespace wdf::solver {

class RootResidual {
public:
    /// One device's currents and Jacobian into the full K-wide arrays.
    static inline void currentsForDevice(
        const RootDevice& dev,
        const Compiled& comp,
        const double* ctrlResValues,
        const Pentode* pentodes,
        const BjtModel* bjts,
        const OpAmpModel* opAmps,
        const double* opAmpVp,
        const double* opAmpAlpha,
        const double* opAmpMaxDv,
        bool staticMode,
        const unsigned char* triodeDomainPin,
        const double* Z,
        int K,
        const double* vData,
        double* iData,
        double* jData,
        long long& deviceEvals) noexcept
    {
        const int np = dev.numPorts;
        const int o = dev.portBase;
        if (jData) {
            for (int rr = 0; rr < np; ++rr) {
                for (int cc = 0; cc < np; ++cc) {
                    jData[static_cast<size_t>(o + rr) * K + o + cc] = 0.0;
                }
            }
        }

        const auto stampFet = [&](const auto& model) {
            const auto cur = model.evaluate(vData[o + 1], vData[o]);
            ++deviceEvals;
            iData[o] = cur.valid ? cur.id : 0.0;
            iData[o + 1] = 0.0;
            if (jData) {
                jData[o * K + o] = cur.valid ? cur.did_ds : 0.0;
                jData[o * K + o + 1] = cur.valid ? cur.did_gs : 0.0;
                jData[(o + 1) * K + o] = 0.0;
                jData[(o + 1) * K + o + 1] = 0.0;
            }
        };
        switch (dev.kind) {
            case DeviceKind::Triode: {
                const double vpk = vData[o];
                const double vgint = vData[o + 2];
                const unsigned char pin = smoothLaws() & (SmoothPlateZero | PublishedLaws) ? 0 : triodeDomainPin[static_cast<size_t>(o)];
                TriodeModel::Currents cur;
                if (pin == 1) {
                    const double gShort = 1.0 / (TriodeModel::kShort * Z[static_cast<size_t>(o) * K + o]);
                    cur.ip = vpk * gShort;
                    cur.dvpk = gShort;
                } else if (pin != 2) {
                    cur = comp.of<TriodeDevice>()[dev.compIndex].model.evaluateQuadric(vgint, vpk);
                }
                ++deviceEvals;
                double dig = 0.0;
                double ig = comp.of<TriodeDevice>()[dev.compIndex].model.gridCurrent(vgint, dig);
                if (smoothLaws())
                    cur = pin ? cur : SmoothLaws::triode(comp.of<TriodeDevice>()[dev.compIndex].model, vgint, vpk, cur, ig, dig);
                iData[o] = cur.ip;
                iData[o + 1] = 0.0;
                iData[o + 2] = ig;
                if (jData) {
                    jData[o * K + o] = cur.dvpk;
                    jData[o * K + o + 2] = cur.dvgk;
                    jData[(o + 2) * K + o + 2] = dig;
                }
                break;
            }
            case DeviceKind::Diode: {
                const int e = dev.portBase;
                double id = 0.0, dd = 0.0;
                comp.of<DiodeDevice>()[dev.compIndex].model.eval(vData[e], id, dd);
                ++deviceEvals;
                iData[e] = id;
                if (jData)
                    jData[e * K + e] = dd;
                break;
            }
            case DeviceKind::ControlledRes: {
                const int e = dev.portBase;
                const double R = ctrlResValues[dev.compIndex];
                const double G = (R > 1e-12) ? (1.0 / R) : 1e12;
                ++deviceEvals;
                if (comp.otaCurrentLaw[dev.compIndex]) {
                    double slope;
                    iData[e] = OtaControl::current(vData[e], G, slope);
                    if (jData)
                        jData[e * K + e] = slope;
                } else if (const double crossover = comp.dbx200Crossover[dev.compIndex];
                           crossover != 0.0) {
                    const double v = vData[e];
                    const double split = std::copysign(std::hypot(v, crossover), crossover);
                    iData[e] = 0.5 * G * (v + split);
                    if (jData)
                        jData[e * K + e] = 0.5 * G * (1.0 + v / split);
                } else {
                    iData[e] = vData[e] * G;
                    if (jData)
                        jData[e * K + e] = G;
                }
                break;
            }
            case DeviceKind::Pentode: {
                const int base = dev.portBase;
                const double vpk = vData[base];
                const double vgk = vData[base + 1];
                const double vsk = vData[base + 2];
                const auto& pentode = pentodes[dev.compIndex];
                ++deviceEvals;
                const bool smooth = smoothLaws() && pentode.reefman.quadric && pentode.modelKind == PentodeModelKind::Reefman;
                if (!jData && !smooth && pentode.modelKind == PentodeModelKind::Reefman && pentode.useReefman) {
                    pentode.reefman.evalCurrents(vgk, vsk, vpk,
                        iData[base + 1], iData[base + 2], iData[base]);
                    break;
                }
                const PentodeCurrents cur = smooth ? SmoothLaws::pentode(pentode.reefman, vgk, vsk, vpk) : pentode.eval(vgk, vsk, vpk);
                iData[base] = cur.ip;
                iData[base + 1] = cur.ig;
                iData[base + 2] = cur.is;
                if (jData) {
                    jData[base * K + base] = cur.dip_dvpk;
                    jData[base * K + base + 1] = cur.dip_dvgk;
                    jData[base * K + base + 2] = cur.dip_dvsk;
                    jData[(base + 1) * K + base] = 0.0;
                    jData[(base + 1) * K + base + 1] = cur.dig_dvgk;
                    jData[(base + 1) * K + base + 2] = 0.0;
                    jData[(base + 2) * K + base] = cur.dis_dvpk;
                    jData[(base + 2) * K + base + 1] = cur.dis_dvgk;
                    jData[(base + 2) * K + base + 2] = cur.dis_dvsk;
                }
                break;
            }
            case DeviceKind::Jfet:
            case DeviceKind::Mosfet:
                withFet(comp, dev.kind, dev.compIndex, stampFet);
                break;
            case DeviceKind::Bjt: {
                const double vce = vData[o];
                const double vbe = vData[o + 1];
                const auto cur = comp.of<BjtDevice>()[dev.compIndex].valid
                    ? bjts[dev.compIndex].evaluateValidatedTerminals(vce, vbe)
                    : BjtModel::BjtCurrents{};
                ++deviceEvals;
                iData[o] = cur.valid ? cur.iC : 0.0;
                iData[o + 1] = cur.valid ? cur.iB : 0.0;
                iData[o + 2] = cur.valid ? cur.iE : 0.0;
                if (jData) {
                    jData[o * K + o] = cur.valid ? cur.diC_dVce : 0.0;
                    jData[o * K + o + 1] = cur.valid ? cur.diC_dVbe : 0.0;
                    jData[o * K + o + 2] = 0.0;
                    jData[(o + 1) * K + o] = cur.valid ? cur.diB_dVce : 0.0;
                    jData[(o + 1) * K + o + 1] = cur.valid ? cur.diB_dVbe : 0.0;
                    jData[(o + 1) * K + o + 2] = 0.0;
                    jData[(o + 2) * K + o] = cur.valid ? -cur.diC_dVce - cur.diB_dVce : 0.0;
                    jData[(o + 2) * K + o + 1] = cur.valid ? -cur.diC_dVbe - cur.diB_dVbe : 0.0;
                    jData[(o + 2) * K + o + 2] = 0.0;
                }
                break;
            }
            case DeviceKind::OpAmp: {
                const size_t ci = dev.compIndex;
                const OpAmpModel& oa = opAmps[ci];
                const double vDiff = vData[o + 1] - vData[o + 2];
                double dSourceDvDiff = 0.0;
                const double vSource = OpAmpEngineLaw::sourceVoltage(
                    oa, vDiff, opAmpVp[ci], opAmpAlpha[ci], opAmpMaxDv[ci],
                    staticMode, &dSourceDvDiff);
                double gOut = 0.0;
                ++deviceEvals;
                const double outputVoltage = oa.outputVoltageWeight() * vData[o];
                iData[o] = oa.outputCurrent(outputVoltage - vSource, gOut);
                // A clamped class-AB stage has zero slope; like SPICE's gmin, keep the
                // idle conductance in the Jacobian only so Newton can leave the clamp.
                if (oa.hasClassABOutput())
                    gOut = std::max(gOut, 1.0 / oa.outputImpedance);
                const double embedded =
                    oa.hasClassABOutput() && oa.outputResistanceEmbedded ? 1.0 / oa.outputImpedance : 0.0;
                if (embedded > 0.0)
                    iData[o] -= embedded * vData[o];
                iData[o + 1] = 0.0;
                iData[o + 2] = 0.0;
                if (jData) {
                    jData[o * K + o] = oa.outputVoltageWeight() * gOut - embedded;
                    jData[o * K + o + 1] = -dSourceDvDiff * gOut;
                    jData[o * K + o + 2] = dSourceDvDiff * gOut;
                    jData[(o + 1) * K + o] = 0.0;
                    jData[(o + 1) * K + o + 1] = 0.0;
                    jData[(o + 1) * K + o + 2] = 0.0;
                    jData[(o + 2) * K + o] = 0.0;
                    jData[(o + 2) * K + o + 1] = 0.0;
                    jData[(o + 2) * K + o + 2] = 0.0;
                }
                break;
            }
        }
    }

    /// Residual: F = v - vOc + Z*i over the reduced columns `cols`. `zData` is the full K x K Z,
    /// or the K x nRed Zred when `reducedZ`.
    static inline void residualInto(const double* vData, const double* vocData, const double* zData,
        const double* iData, double* fData, const int* cols, int nRed, int K,
        bool reducedZ = false) noexcept
    {
        if (reducedZ)
            withReducedSize(nRed, [&](auto N) { residual<true, N>(vData, vocData, zData, iData, fData, cols, nRed, K); });
        else
            residual<false, 0>(vData, vocData, zData, iData, fData, cols, nRed, K);
    }

    /// Jacobian: A = I + Z*J, through the same device blocks of J as RootJacobian::reducedAssemble.
    static inline void jacobianInto(
        const double* zData,
        const double* jData,
        double* aData,
        const RootDevice* devices,
        size_t devCount,
        int K) noexcept
    {
        for (int r = 0; r < K; ++r) {
            const double* zr = zData + r * K;
            double* ar = aData + r * K;
            for (int c = 0; c < K; ++c)
                ar[c] = (r == c) ? 1.0 : 0.0;
            for (size_t di = 0; di < devCount; ++di) {
                const auto& dev = devices[di];
                for (int k = 0; k < dev.numActiveRows; ++k) {
                    const int p = activePort(dev, k);
                    for (int q = dev.portBase; q < dev.portBase + dev.numPorts; ++q)
                        ar[q] += zr[p] * jData[p * K + q];
                }
            }
        }
    }

    /// Limit diode and grid ports using pnjlim rule
    static inline int limitDiodePorts(
        double* v,
        const double* vOld,
        const JunctionLimiter* junctionLimiters,
        size_t jlCount,
        const GridJunctionLimiter* gridJunctionLimiters,
        size_t gjlCount,
        long long& gridLimitHits) noexcept
    {
        int hits = 0;
        for (size_t i = 0; i < jlCount; ++i) {
            const auto& jl = junctionLimiters[i];
            bool limited = false;
            if (jl.negate) {
                const double oldMirrored = -vOld[jl.port];
                const double newMirrored = -v[jl.port];
                const double clamped = jl.model->limit(oldMirrored, newMirrored, limited);
                v[jl.port] = -clamped;
            } else {
                v[jl.port] = jl.model->limit(vOld[jl.port], v[jl.port], limited);
            }
            if (limited)
                ++hits;
        }
        for (size_t i = 0; i < gjlCount; ++i) {
            const auto& gl = gridJunctionLimiters[i];
            bool limited = false;
            v[gl.port] = gl.limitGrid(vOld[gl.port], v[gl.port], limited);
            if (limited) {
                ++hits;
                ++gridLimitHits;
            }
        }
        return hits;
    }

    /// Limit BJT junctions
    static inline int limitBjtJunctions(
        double* v,
        const double* vOld,
        const RootLayout& rootLayout,
        const BjtModel* bjts) noexcept
    {
        int hits = 0;
        for (const auto& dev : rootLayout.devices) {
            if (dev.kind != RootKind::Bjt)
                continue;
            const BjtModel& m = bjts[static_cast<size_t>(dev.compIndex)];
            const int o = dev.portBase;
            const double vbe = v[o + 1];
            const double bcOld = vOld[o + 1] - vOld[o];
            const double bcNew = vbe - v[o];
            bool limited = false;
            const double bc = m.pnp
                                  ? -m.diodeBc.limit(-bcOld, -bcNew, limited)
                                  : m.diodeBc.limit(bcOld, bcNew, limited);
            if (limited) {
                v[o] = vbe - bc;
                ++hits;
            }
            const double vbeDev = m.pnp ? -v[o + 1] : v[o + 1];
            const double vbeComp = m.compensateJunction(vbeDev, m.nfVt);
            if (vbeComp != vbeDev) {
                v[o + 1] = m.pnp ? -vbeComp : vbeComp;
                ++hits;
            }
            const double vbcDev = m.pnp ? -(v[o + 1] - v[o]) : (v[o + 1] - v[o]);
            const double vbcComp = m.compensateJunction(vbcDev, m.nrVt);
            if (vbcComp != vbcDev) {
                v[o] = v[o + 1] - (m.pnp ? -vbcComp : vbcComp);
                ++hits;
            }
        }
        return hits;
    }

private:
    template <bool ReducedZ, int N>
    static inline void residual(const double* LIVEWDF_RESTRICT vData,
        const double* LIVEWDF_RESTRICT vocData, const double* LIVEWDF_RESTRICT zData,
        const double* LIVEWDF_RESTRICT iData, double* LIVEWDF_RESTRICT fData,
        const int* LIVEWDF_RESTRICT cols, int nRed, int K) noexcept
    {
        const int n = N ? N : nRed;
        for (int r = 0; r < K; ++r) {
            const double* LIVEWDF_RESTRICT zr = zData + r * (ReducedZ ? n : K);
            double s = vData[r] - vocData[r];
            for (int j = 0; j < n; ++j)
                s += zr[ReducedZ ? j : cols[j]] * iData[cols[j]];
            fData[r] = s;
        }
    }
};

} // namespace wdf::solver

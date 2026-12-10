#pragma once

// Compiled view: ports, offsets, and the circuit-to-port compilation.

#include <array>
#include <stdexcept>
#include <string_view>
#include <tuple>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "spice/Circuit.h"
#include "spice/Potentials.h"

namespace wdf {

// --------------------------------------------------------------------------- //
// Compiled view
// --------------------------------------------------------------------------- //

/// A two-terminal port: node indices 0..N-1 with -1 for ground, plus the affine
/// offset of the port voltage (`off[0]` constant, `off[s+1]` for `src[s]`).
struct Port {
    int a = -1;
    int b = -1;
    std::vector<double> off;
};

/// A root device as the solver sees it: its root ports in definition order.
template <class D>
struct CompiledRoot {
    std::array<Port, std::tuple_size_v<decltype(D::rootPorts(std::declval<typename D::Element>()))>> port;
    typename D::Model model;
    std::string name;
    bool valid = true;  // the model's own checks, done here once so the per-sample law can skip them
};

struct Compiled {
    int N = 0;
    int nsrc = 0;
    std::vector<std::string> nodes;              // sorted free-node names
    std::unordered_map<std::string, int> index;  // free-node name -> column
    std::vector<std::pair<Port, double>> res;
    std::vector<std::pair<Port, double>> cap;
    std::vector<std::pair<Port, double>> ind;
    std::vector<std::pair<Port, Isrc>> isrc;
    struct CompiledBucketBrigade {
        Port input, clock;
        BucketBrigadeModel model;
        std::size_t outputCurrentIndex;
    };
    std::vector<CompiledBucketBrigade> bucketBrigades;
    struct CompiledRmsDetector {
        Port input;
        RmsDetectorModel model;
        std::size_t outputCurrentIndex;
    };
    std::vector<CompiledRmsDetector> rmsDetectors;
    RootDevices::Lists<CompiledRoot> roots;
    /// High-impedance sense ports, indexed by the controlled resistance moved.
    std::vector<std::pair<size_t, Port>> photoSensePorts;
    std::vector<std::pair<size_t, Port>> vcaSensePorts;
    std::vector<std::pair<size_t, Port>> otaSensePorts;
    std::vector<bool> otaCurrentLaw;
    std::vector<double> dbx200Crossover;
    struct Dbx200BiasPort { size_t pnp, npn; Port port; };
    std::vector<Dbx200BiasPort> dbx200BiasPorts;
    /// Voltage-controlled voltage sources (SPICE `E` element).
    struct CompiledVCVS {
        Port outPort;
        Port inPort;
        double gain = 1.0;
        double ro = 1e-4;
        std::string name;
    };
    std::vector<CompiledVCVS> vcvs;
    /// Magnetically coupled inductors (SPICE `K` directive) and explicit
    /// transformer matrices. An empty `L` uses the equal-`k` K model; a real
    /// transformer carries its full inductance matrix here.
    struct CompiledMutual {
        std::string name;
        std::vector<int> indIndices;  // indices into `ind`
        double k = 0.0;
        std::vector<std::vector<double>> L;
    };
    std::vector<CompiledMutual> mutual;
    // node name -> (representative name or "" for ground, affine potential)
    std::unordered_map<std::string, std::pair<std::string, std::vector<double>>> info;

    template <class D>
    std::vector<CompiledRoot<D>>& of() { return std::get<std::vector<CompiledRoot<D>>>(roots); }
    template <class D>
    const std::vector<CompiledRoot<D>>& of() const { return std::get<std::vector<CompiledRoot<D>>>(roots); }

    /// Port voltage of `p` at node voltages `v` (ground and the affine source
    /// offsets included).
    double across(const Port& p, const std::vector<double>& v) const {
        return (p.a >= 0 ? v[p.a] : 0.0) - (p.b >= 0 ? v[p.b] : 0.0);
    }
};

/// True when two ports span the same two nodes with opposite polarity. Their
/// port voltages are exact negatives; in a reciprocal network the cross
/// impedance is the negated driving-point impedance, so the pair's two port
/// equations collapse into one scalar equation in the shared terminal voltage.
inline bool isAntiParallel(const Port& a, const Port& b) noexcept {
    return a.a == b.b && a.b == b.a;
}

/// The same statement for two compiled diode branches. The root partitioners
/// use it to choose the anti-parallel pair law instead of a coupled Newton
/// block; the branch models may differ.
inline bool isAntiParallelDiodePair(const Compiled& c, int i0, int i1) noexcept {
    const auto& d = c.of<DiodeDevice>();
    return isAntiParallel(d[static_cast<size_t>(i0)].port[0], d[static_cast<size_t>(i1)].port[0]);
}

/// Offset of an element whose port is held by ideal sources, at source values `sv`.
inline double evalOff(const std::vector<double>& off, const double* sv) {
    double s = off.empty() ? 0.0 : off[0];
    for (size_t k = 1; k < off.size(); ++k)
        s += off[k] * sv[k - 1];
    return s;
}

inline Compiled compile(const Circuit& c, const std::vector<double>& /*sourceValues*/) {
    const int nsrc = static_cast<int>(c.src.size());
    Potentials pot(nsrc);

    for (const auto& s : c.src) {
        std::string r;
        std::vector<double> p;
        pot.find(s.a, r, p);
        pot.find(s.b, r, p);
    }
    for (int s = 0; s < nsrc; ++s)
        pot.unite(c.src[s].a, c.src[s].b, pot.unit(s));

    Compiled out;
    out.nsrc = nsrc;
    for (const auto& n : c.allNodes()) {
        std::string r;
        std::vector<double> p;
        pot.find(n, r, p);
        out.info[n] = {r == kGroundName ? std::string() : r, std::move(p)};
    }

    std::vector<std::string> reps;
    for (const auto& kv : out.info)
        if (!kv.second.first.empty())
            reps.push_back(kv.second.first);
    std::sort(reps.begin(), reps.end());
    reps.erase(std::unique(reps.begin(), reps.end()), reps.end());
    for (int i = 0; i < static_cast<int>(reps.size()); ++i)
        out.index[reps[i]] = i;
    out.nodes = reps;
    out.N = static_cast<int>(reps.size());

    auto slotIndex = [&](const std::string& n) -> int {
        const std::string& rep = out.info.at(n).first;
        return rep.empty() ? -1 : out.index.at(rep);
    };
    auto port = [&](std::string_view as, std::string_view bs) -> Port {
        const std::string a(as), b(bs);
        Port p;
        p.a = slotIndex(a);
        p.b = slotIndex(b);
        const std::vector<double>& oa = out.info.at(a).second;
        const std::vector<double>& ob = out.info.at(b).second;
        p.off.resize(nsrc + 1);
        for (int k = 0; k <= nsrc; ++k)
            p.off[k] = oa[k] - ob[k];
        return p;
    };

    for (const auto& e : c.res)
        out.res.emplace_back(port(e.a, e.b), e.value);
    for (const auto& e : c.cap)
        out.cap.emplace_back(port(e.a, e.b), e.value);
    for (const auto& e : c.ind)
        out.ind.emplace_back(port(e.a, e.b), e.value);
    for (const auto& e : c.isrc)
        out.isrc.emplace_back(port(e.a, e.b), e);
    for (const auto& bbd : c.bucketBrigades)
        out.bucketBrigades.push_back({port(bbd.input, bbd.common),
                                     port(bbd.control, bbd.common),
                                     bbd.model, bbd.outputCurrentIndex});
    for (const auto& detector : c.rmsDetectors)
        out.rmsDetectors.push_back({port(detector.input, detector.common),
                                    detector.model, detector.outputCurrentIndex});
    for (size_t i = 0; i < c.ctrlRes.size(); ++i) {
        const auto& cr = c.ctrlRes[i];
        if (cr.photo)
            out.photoSensePorts.emplace_back(i,
                                             port(cr.photo->sensePos, cr.photo->senseNeg));
        if (cr.vca)
            out.vcaSensePorts.emplace_back(i,
                                            port(cr.vca->control, cr.vca->reference));
        if (cr.ota)
            out.otaSensePorts.emplace_back(i,
                                            port(cr.ota->bias, cr.ota->biasDiode));
        out.otaCurrentLaw.push_back(cr.ota.has_value());
        out.dbx200Crossover.push_back(cr.dbx200Crossover);
    }
    for (const auto& bias : c.dbx200Biases)
        out.dbx200BiasPorts.push_back({bias.pnp, bias.npn, port(bias.ni, bias.pi)});
    for (const auto& v : c.vcvs) {
        if (v.ro <= 0.0)
            throw std::runtime_error("VCVS output resistance Ro must be strictly positive: " + v.name);
        Compiled::CompiledVCVS cv;
        cv.outPort = port(v.outA, v.outB);
        cv.inPort = port(v.inA, v.inB);
        cv.gain = v.gain;
        cv.ro = v.ro;
        cv.name = v.name;
        out.vcvs.push_back(std::move(cv));
    }
    RootDevices::forEach([&]<class D>(D) {
        for (const auto& e : c.of<D>()) {
            auto model = [&] {
                if constexpr (requires { D::model(e); })
                    return D::model(e);
                else
                    return e.model;
            };
            CompiledRoot<D> r{{}, model(), e.name};
            if constexpr (requires { r.model.valid(); })
                r.valid = r.model.valid();
            const auto pins = D::rootPorts(e);
            for (size_t q = 0; q < pins.size(); ++q)
                r.port[q] = port(pins[q][0], pins[q][1]);
            out.of<D>().push_back(std::move(r));
        }
    });

    auto equalCi = [](const std::string& a, const std::string& b) {
        if (a.size() != b.size())
            return false;
        for (size_t i = 0; i < a.size(); ++i)
            if (std::tolower(static_cast<unsigned char>(a[i])) !=
                std::tolower(static_cast<unsigned char>(b[i])))
                return false;
        return true;
    };
    for (const auto& m : c.mutual) {
        Compiled::CompiledMutual cm;
        cm.name = m.name;
        cm.k = m.k;
        cm.L = m.L;
        for (const auto& iname : m.indNames) {
            int found = -1;
            for (size_t i = 0; i < c.ind.size(); ++i) {
                if (equalCi(c.ind[i].name, iname)) {
                    found = static_cast<int>(i);
                    break;
                }
            }
            if (found < 0)
                throw std::runtime_error("coupled inductor '" + iname + "' in '" + m.name + "' not found in circuit");
            cm.indIndices.push_back(found);
        }
        out.mutual.push_back(std::move(cm));
    }

    for (const auto& [alias, node] : c.nodeAliases) {
        out.info.emplace(alias, out.info.at(node));
        out.index.emplace(alias, slotIndex(node));
    }
    return out;
}

} // namespace wdf

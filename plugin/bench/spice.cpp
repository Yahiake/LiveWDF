#include "Bench.h"

namespace {

// --spice: `doc.toCircuit()`, the exact flat circuit the engine solves, written as an ngspice netlist (quadric triode
// law, VCVS plus its output resistance), plus the engine's own DC and transient node values.

std::string spiceSafe(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (const unsigned char c : s)
        out += std::isalnum(c) ? static_cast<char>(c) : '_';
    return out.empty() ? std::string("x") : out;
}

std::string spiceNum(double v) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.17g", v);
    return std::string(buf);
}

std::string spiceUnique(const std::string& base, std::set<std::string>& used) {
    std::string name = base;
    int n = 2;
    while (used.count(name) != 0)
        name = base + "_" + std::to_string(n++);
    used.insert(name);
    return name;
}

struct SpiceProbePlan {
    std::vector<std::string> nets;
    std::vector<int> engineIndex;  // -1 when the engine has no variable for the net
    int inputSrc = -1;
    std::string inputNet;
    std::string outputNet;
    double fullScale = 1.0;
};

SpiceProbePlan makeSpiceProbePlan(const wdf::LiveWDFDocument& doc, const wdf::Circuit& c,
                                  const wdf::Engine& engine) {
    SpiceProbePlan p;
    p.fullScale = doc.outputFullScaleVolts();
    p.outputNet = doc.outputNet();

    const std::string inputId = doc.inputId();
    for (size_t i = 0; i < c.src.size(); ++i) {
        if (!inputId.empty() && c.src[i].name == inputId) {
            p.inputSrc = static_cast<int>(i);
            break;
        }
    }
    if (p.inputSrc < 0) {
        for (size_t i = 0; i < c.src.size(); ++i) {
            if (c.src[i].name == "Vin" || c.src[i].name == "in" || c.src[i].ac != 0.0) {
                p.inputSrc = static_cast<int>(i);
                break;
            }
        }
    }
    if (p.inputSrc < 0 && !c.src.empty())
        p.inputSrc = 0;
    if (p.inputSrc >= 0)
        p.inputNet = c.src[static_cast<size_t>(p.inputSrc)].a;

    const auto add = [&](const std::string& net) {
        if (net.empty() || net == "0")
            return;
        if (std::find(p.nets.begin(), p.nets.end(), net) != p.nets.end())
            return;
        p.nets.push_back(net);
        p.engineIndex.push_back(engine.nodeIndex(net));
    };
    add(p.inputNet);
    add(p.outputNet);
    for (const auto& t : c.tri) {
        add(t.p);
        add(t.k);
        add(t.g);
        add(t.gi);
    }
    for (const auto& v : c.vcvs) {
        add(v.outA);
        add(v.inA);
        add(v.inB);
    }
    return p;
}

int runSpice(const juce::File& file, const std::string& outDir) {
    livewdf::LiveWDFPluginProcessor processor;
    processor.prepareToPlay(kSampleRate, 512);
    if (!processor.loadCircuitFromFile(file)) {
        std::printf("load failed: %s\n", std::string(processor.lastError()).c_str());
        return 1;
    }
    const auto& doc = processor.getCurrentDocument();

    wdf::Circuit c;
    try {
        c = wdf::circuitWithPortImpedances(doc);
    } catch (const std::exception& e) {
        std::printf("toCircuit failed: %s\n", e.what());
        return 1;
    }

    std::unique_ptr<wdf::Engine> engine;
    try {
        engine = std::make_unique<wdf::Engine>(c, kSampleRate);
    } catch (const std::exception& e) {
        std::printf("engine build failed: %s\n", e.what());
        return 1;
    }
    std::vector<double> dc, root;
    bool haveDc = false;
    try {
        engine->solveDc(dc, root);
        haveDc = true;
    } catch (const std::exception& e) {
        std::printf("spice: DC solve failed: %s\n", e.what());
    }

    const SpiceProbePlan plan = makeSpiceProbePlan(doc, c, *engine);

    const juce::File dir(outDir);
    const juce::Result made = dir.createDirectory();
    if (made.failed() && !dir.isDirectory()) {
        std::printf("spice: cannot create output directory %s\n", outDir.c_str());
        return 1;
    }

    const std::string cirPath = outDir + "/livewdf_preamp.cir";
    std::ofstream f(cirPath);
    if (!f) {
        std::printf("spice: cannot write %s\n", cirPath.c_str());
        return 1;
    }

    f << "* LiveWDF netlist extracted from " << file.getFileName().toRawUTF8() << "\n";
    f << ".title " << spiceSafe(file.getFileNameWithoutExtension().toRawUTF8()) << "\n";
    f << "* ngspice's adaptive trapezoidal run stalls on the 0.25 pF / 0.01 ohm node in\n";
    f << "* this document; Gear is used for the exported transient. The engine itself\n";
    f << "* integrates with trapezoidal at 48 kHz.\n";
    f << ".options method=gear maxord=2 reltol=1e-4 abstol=1e-9 vntol=1e-5 chgtol=1e-12 trtol=7\n";
    if (haveDc) {
        for (size_t i = 0; i < plan.nets.size(); ++i) {
            const int idx = plan.engineIndex[i];
            if (idx >= 0 && idx < static_cast<int>(dc.size()) && std::isfinite(dc[static_cast<size_t>(idx)]))
                f << ".nodeset v(" << plan.nets[i] << ")=" << spiceNum(dc[static_cast<size_t>(idx)]) << "\n";
            else if (plan.nets[i] == plan.inputNet)
                f << ".nodeset v(" << plan.nets[i] << ")=0\n";
        }
    }

    std::set<std::string> used;
    for (size_t i = 0; i < c.res.size(); ++i) {
        const auto& r = c.res[i];
        const std::string base = r.name.empty() ? ("R" + std::to_string(i)) : r.name;
        f << spiceUnique("R_" + spiceSafe(base), used) << " " << r.a << " " << r.b << " "
          << spiceNum(r.value) << "\n";
    }
    for (size_t i = 0; i < c.cap.size(); ++i) {
        const auto& e = c.cap[i];
        const std::string base = e.name.empty() ? ("C" + std::to_string(i)) : e.name;
        f << spiceUnique("C_" + spiceSafe(base), used) << " " << e.a << " " << e.b << " "
          << spiceNum(e.value) << "\n";
    }

    std::map<std::string, std::string> indNames;
    for (size_t i = 0; i < c.ind.size(); ++i) {
        const auto& e = c.ind[i];
        const std::string base = e.name.empty() ? ("L" + std::to_string(i)) : e.name;
        const std::string name = spiceUnique("L_" + spiceSafe(base), used);
        indNames[e.name] = name;
        f << name << " " << e.a << " " << e.b << " " << spiceNum(e.value) << "\n";
    }
    for (const auto& m : c.mutual) {
        std::vector<std::string> ls;
        for (const auto& n : m.indNames) {
            const auto it = indNames.find(n);
            if (it != indNames.end())
                ls.push_back(it->second);
        }
        if (ls.size() < 2)
            continue;
        const std::string kn = spiceUnique("K_" + spiceSafe(m.name.empty() ? "k" : m.name), used);
        f << kn;
        for (const auto& n : ls)
            f << " " << n;
        f << " " << spiceNum(m.k) << "\n";
    }

    for (size_t i = 0; i < c.src.size(); ++i) {
        const auto& s = c.src[i];
        const std::string base = s.name.empty() ? ("V" + std::to_string(i)) : s.name;
        const std::string name = spiceUnique("V_" + spiceSafe(base), used);
        if (static_cast<int>(i) == plan.inputSrc) {
            f << name << " " << s.a << " " << s.b << " DC 0 AC 1 SIN(0 0.001 1000)\n";
        } else {
            f << name << " " << s.a << " " << s.b << " DC " << spiceNum(s.dc);
            if (s.ac != 0.0)
                f << " AC " << spiceNum(s.ac);
            f << "\n";
        }
    }
    for (size_t i = 0; i < c.isrc.size(); ++i) {
        const auto& s = c.isrc[i];
        const std::string base = s.name.empty() ? ("I" + std::to_string(i)) : s.name;
        const std::string name = spiceUnique("I_" + spiceSafe(base), used);
        f << name << " " << s.a << " " << s.b << " DC " << spiceNum(s.dc);
        if (s.ac != 0.0)
            f << " AC " << spiceNum(s.ac);
        f << "\n";
    }

    for (size_t i = 0; i < c.vcvs.size(); ++i) {
        const auto& v = c.vcvs[i];
        const std::string base = v.name.empty() ? ("E" + std::to_string(i)) : v.name;
        const std::string en = spiceUnique("E_" + spiceSafe(base), used);
        const std::string rn = spiceUnique("R_" + spiceSafe(base) + "_ro", used);
        std::string mid = "x_" + spiceSafe(base) + "_out";
        while (engine->nodeIndex(mid) >= 0)
            mid += "_";
        f << en << " " << mid << " " << v.outB << " " << v.inA << " " << v.inB << " "
          << spiceNum(v.gain) << "\n";
        f << rn << " " << mid << " " << v.outA << " " << spiceNum(v.ro) << "\n";
    }

    for (size_t i = 0; i < c.tri.size(); ++i) {
        const auto& t = c.tri[i];
        const std::string base = t.name.empty() ? ("B" + std::to_string(i)) : t.name;
        const std::string bn = spiceUnique("B_" + spiceSafe(base), used);
        const auto& p = t.model.p;
        const double cg = p.kPg / (2.0 * p.kP2);
        const double c0 = p.kP / (2.0 * p.kP2);
        const std::string q = "V(" + t.p + "," + t.k + ") + " + spiceNum(cg) + "*V(" + t.gi + "," +
                              t.k + ") + " + spiceNum(c0);
        f << bn << " " << t.p << " " << t.k << " I = {" << spiceNum(p.kP2)
          << " * pow(0.5*(" << q << " + abs(" << q << ")), 2)}\n";
    }

    if (!c.pent.empty())
        std::printf("spice: %zu pentode(s) not exported\n", c.pent.size());
    if (!c.opamp.empty())
        std::printf("spice: %zu opamp(s) not exported\n", c.opamp.size());
    if (!c.diode.empty())
        std::printf("spice: %zu diode(s) not exported\n", c.diode.size());
    if (!c.jfet.empty() || !c.mosfet.empty() || !c.bjt.empty())
        std::printf("spice: transistor devices not exported\n");

    f << "\n.control\nset wr_singlescale\nset wr_vecnames\nop\nwrdata dc.csv";
    for (const auto& n : plan.nets)
        f << " v(" << n << ")";
    if (!plan.outputNet.empty())
        f << "\nac dec 10 100 10000\nwrdata ac.csv mag(v(" << plan.outputNet << ")) ph(v("
          << plan.outputNet << "))";
    f << "\ntran " << spiceNum(1.0 / kSampleRate) << " 0.2 0 " << spiceNum(1.0 / kSampleRate)
      << "\nlinearize\nwrdata tran.csv";
    for (const auto& n : plan.nets)
        f << " v(" << n << ")";
    f << "\n.endc\n.end\n";
    f.close();

    {
        std::ofstream df(outDir + "/engine_dc.csv");
        df << "net,volts\n";
        for (size_t i = 0; i < plan.nets.size(); ++i) {
            double v = std::numeric_limits<double>::quiet_NaN();
            const int idx = plan.engineIndex[i];
            if (haveDc && idx >= 0 && idx < static_cast<int>(dc.size()))
                v = dc[static_cast<size_t>(idx)];
            else if (plan.nets[i] == plan.inputNet)
                v = 0.0;
            if (std::isfinite(v))
                df << plan.nets[i] << "," << spiceNum(v) << "\n";
        }
    }

    std::printf("spice: wrote %s (%zu probe nets, DC %s)\n", cirPath.c_str(), plan.nets.size(),
                haveDc ? "ok" : "failed");
    return 0;
}

const BenchCommand commands[] = {
    {"--spice", true, 4, 4, [](const juce::File& f, int, char** a) { return runSpice(f, a[3]); }},
};

}  // namespace

std::span<const BenchCommand> spiceCommands() { return commands; }

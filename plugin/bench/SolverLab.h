#pragma once

#include "wdf/solver/PentodePairSolve.h"
#include "wdf/solver/RootNewton.h"
#include "wdf/solver/SmoothLaws.h"

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

/// The solver experiments by name: LIVEWDF_SOLVER=onepass,loadline,bound=8 in any order; `stock` alone counts the stock solve.
/// solver-lab-2026-12-29/FLAGS.md says what each one does.
struct SolverLab {
    std::string text, net;
    bool onepass = false, repin = false, damp = false, missStart = false, predict = false, wideFirst = false, softRails = false, stockPre = false, innerKeep = false, fixedLu = false, panels = false, limexp = false;
    unsigned lean = 0;
    int chord = 0, bound = 0, runaway = 10, inner = 0, raw = 0, laws = 0, gate = 1;

    /// The environment's choice; exits with a message on an unknown name or a combination that cannot act.
    static const SolverLab& get() {
        static const SolverLab lab = parse(std::getenv("LIVEWDF_SOLVER"));
        return lab;
    }
    explicit operator bool() const { return !text.empty(); }

private:
    using Raw = wdf::solver::NewtonContext;

    [[noreturn]] static void refuse(const std::string& why) {
        std::fprintf(stderr, "LIVEWDF_SOLVER: %s\n", why.c_str());
        std::exit(2);
    }

    static int number(const std::string& name, const std::string& value) {
        char* end = nullptr;
        const long n = std::strtol(value.c_str(), &end, 10);
        if (value.empty() || *end || n < 1 || n > 60)
            refuse(name + " needs a number from 1 to 60");
        return static_cast<int>(n);
    }

    static SolverLab parse(const char* env) {
        if (std::getenv("LIVEWDF_CAP8"))
            refuse("the LIVEWDF_CAP8 letters are gone, use the names in FLAGS.md");
        SolverLab lab;
        if (!env)
            return lab;
        lab.text = env;
        static const struct { const char* name; int raw, laws; unsigned lean = 0; } bits[] = {
            {"nosteplimit", Raw::NoStepLimit, 0}, {"nogridlimit", Raw::NoJunctionLimit, 0}, {"nolinesearch", Raw::NoLineSearch, 0},
            {"noplates", Raw::NoPlates, 0}, {"noplatepair", Raw::NoPlatePair, 0}, {"platesides", Raw::PlateSides, 0}, {"norestart", Raw::NoRestart, 0}, {"nodomain", Raw::NoDomainResolve, 0},
            {"nonmonotone", Raw::Nonmonotone, 0}, {"loadline", Raw::LoadLine | Raw::NoLineSearch | Raw::NoStepLimit, 0},
            {"gridw", Raw::NetworkGrids, 0}, {"freestart", Raw::KeptStart, 0}, {"mix", Raw::Mix, 0}, {"nomix2", Raw::NoRemix, 0}, {"mix3", Raw::MixThree, 0}, {"descent", Raw::Descent, 0}, {"elim", Raw::Eliminate, 0},
            {"rails", Raw::Rails, 0}, {"sharprails", Raw::SharpRails, 0}, {"railsharp", Raw::Sharpen, 0}, {"curve", Raw::Sharpen, 0},
            {"drive", Raw::DriveSteps, 0}, {"sharp", Raw::DriveSteps | Raw::Sharpen, 0}, {"fulllast", Raw::FullLastStep, 0}, {"lawend", Raw::LawEnd, 0}, {"pairend", Raw::ExactPair, 0},
            {"roundpentodegrid", 0, wdf::solver::SmoothPentodeGrid}, {"roundtriodegrid", 0, wdf::solver::SmoothTriodeGrid},
            {"roundcutoff", 0, wdf::solver::SmoothCutoff}, {"roundplate", 0, wdf::solver::SmoothPlateZero},
            {"publishedlaws", 0, wdf::solver::PublishedLaws}, {"wideknees", 0, 47},
            {"driverows", 0, 0, wdf::DriveRows}, {"rootrows", 0, 0, wdf::RootRows}, {"rangecheck", 0, 0, wdf::RangeCheck}, {"railstop", 0, 0, wdf::RailStop},
            {"zstamp", 0, 0, wdf::ImpedanceStamp}, {"knobpairs", 0, 0, wdf::KnobPairs}, {"holdside", 0, 0, wdf::HoldSide}};
        std::vector<std::string> names;
        for (size_t at = 0; at <= lab.text.size();) {
            const size_t end = std::min(lab.text.find(',', at), lab.text.size());
            const std::string word = lab.text.substr(at, end - at), name = word.substr(0, word.find('='));
            const std::string value = name.size() < word.size() ? word.substr(name.size() + 1) : "";
            at = end + 1;
            if (std::find(names.begin(), names.end(), name) != names.end())
                refuse(name + " is given twice");
            names.push_back(name);
            const bool valued = name == "chord" || name == "bound" || name == "best" || name == "inner" || name == "net" || name == "netgate";
            if (!valued && word != name)
                refuse(name + " takes no value");
            if (const auto bit = std::find_if(std::begin(bits), std::end(bits), [&](const auto& b) { return name == b.name; }); bit != std::end(bits))
                lab.raw |= bit->raw, lab.laws |= bit->laws, lab.lean |= bit->lean;
            else if (name == "chord") lab.chord = number(name, value);
            else if (name == "fixedlu") lab.fixedLu = true;
            else if (name == "panels") lab.panels = true;
            else if (name == "limexp") lab.limexp = true;
            else if (name == "bound") lab.bound = number(name, value);
            else if (name == "best") lab.raw |= Raw::KeepBest, lab.runaway = word == name ? 10 : number(name, value);
            else if (name == "inner") lab.inner = number(name, value);
            else if (name == "onepass") lab.onepass = true;
            else if (name == "repin") lab.repin = true;
            else if (name == "damp") lab.damp = true;
            else if (name == "missstart") lab.missStart = true;
            else if (name == "predict") lab.predict = true;
            else if (name == "innerkeep") lab.innerKeep = true;
            else if (name == "softrails") lab.softRails = true;
            else if (name == "widefirst") lab.wideFirst = true;
            else if (name == "stockpre") lab.stockPre = true;
            else if (name == "net") lab.net = value;
            else if (name == "netgate") {
                const std::string gates[] = {"always", "head", "residual", "never", "both", "guard"};
                lab.gate = static_cast<int>(std::find(gates, gates + 6, value) - gates);
                if (lab.gate == 6)
                    refuse("netgate is always, head, residual, never, both or guard");
            } else if (name != "stock")
                refuse("unknown name '" + name + "'");
        }
        const auto has = [&](const char* name) { return std::find(names.begin(), names.end(), name) != names.end(); };
        const auto needs = [&](std::initializer_list<const char*> which, const char* other) {
            for (const char* name : which)
                if (has(name) && !has(other))
                    refuse(std::string(name) + " needs " + other);
        };
        const auto excludes = [&](std::initializer_list<const char*> which, const char* other, const char* why) {
            for (const char* name : which)
                if (has(name) && has(other))
                    refuse(std::string(name) + " with " + other + ": " + why);
        };
        if (has("stock") && names.size() > 1)
            refuse("stock stands alone");
        needs({"gridw", "freestart", "drive", "sharp", "widefirst", "wideknees", "roundpentodegrid", "roundtriodegrid", "roundcutoff", "roundplate",
               "publishedlaws", "repin", "missstart", "net", "rails", "best", "predict"}, "onepass");
        needs({"damp", "fulllast", "lawend", "pairend", "missstart"}, "bound");
        needs({"mix", "net", "descent", "stockpre", "noplatepair", "platesides", "chord", "fixedlu", "panels", "curve"}, "loadline");
        needs({"elim"}, "freestart");
        needs({"elim"}, "loadline");
        needs({"innerkeep"}, "inner");
        needs({"nomix2", "mix3"}, "mix");
        needs({"netgate"}, "net");
        needs({"sharprails", "railsharp"}, "rails");
        excludes({"softrails"}, "rails", "the held pieces need the clamp's corners");
        excludes({"norestart", "nodomain"}, "onepass", "one pass has no restart or domain re-solve");
        if (has("inner") && has("onepass") && !has("elim"))
            refuse("inner with onepass needs elim: one pass alone has no pair solve");
        excludes({"nosteplimit", "nogridlimit", "nolinesearch", "noplates", "nonmonotone"}, "loadline", "the load line already replaces it");
        excludes({"nonmonotone"}, "nolinesearch", "there is no search to relax");
        excludes({"sharp", "loadline", "gridw", "roundpentodegrid", "roundtriodegrid", "roundcutoff", "roundplate"}, "wideknees", "wide knees replace it");
        excludes({"net"}, "sharp", "the net corrects another step");
        excludes({"net"}, "drive", "the net corrects another step");
        excludes({"descent"}, "drive", "drive has its own steps");
        excludes({"elim"}, "drive", "drive has its own steps");
        excludes({"elim"}, "sharp", "sharp has its own steps");
        excludes({"descent"}, "sharp", "sharp has its own steps");
        excludes({"mix", "descent", "drive", "sharp"}, "curve", "both set the step");
        excludes({"missstart", "predict"}, "freestart", "both set the start");
        excludes({"pairend"}, "lawend", "both set the last step");
        if (has("net") && lab.net.empty())
            refuse("net needs a file");
        return lab;
    }
};

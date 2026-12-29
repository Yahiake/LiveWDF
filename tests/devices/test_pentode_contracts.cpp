#include <catch2.hpp>

#include <cmath>
#include <initializer_list>
#include <vector>

#include "devices/Pentode.h"
#include "spice/MatchedPentodes.h"
#include "wdf/Engine.h"
#include "wdf/solver/PentodePairSolve.h"

// Property guards for the Reefman pentode constitutive evaluator.
// The solver trusts these analytic derivatives; this test checks them against
// central differences at deterministic, physically valid operating points.
// Deterministic points (not random) keep failures reproducible from a SHA.

namespace {
constexpr double kRelTol = 2e-4;

void checkDerivative(const wdf::PentodeCurrents& base,
                     const wdf::ReefmanPentode& m,
                     double vgk, double vsk, double vpk,
                     int which) {
    const double h = 1e-4 * std::max({1.0, std::abs(vgk), std::abs(vsk), std::abs(vpk)});
    double analytic = 0.0;
    double plus = 0.0, minus = 0.0;
    switch (which) {
        case 0:  // d/dvgk
            analytic = base.dip_dvgk;
            plus = m.eval(vgk + h, vsk, vpk).ip;
            minus = m.eval(vgk - h, vsk, vpk).ip;
            break;
        case 1:  // d/dvsk
            analytic = base.dip_dvsk;
            plus = m.eval(vgk, vsk + h, vpk).ip;
            minus = m.eval(vgk, vsk - h, vpk).ip;
            break;
        case 2:  // d/dvpk
            analytic = base.dip_dvpk;
            plus = m.eval(vgk, vsk, vpk + h).ip;
            minus = m.eval(vgk, vsk, vpk - h).ip;
            break;
        case 3:
            analytic = base.dis_dvgk;
            plus = m.eval(vgk + h, vsk, vpk).is;
            minus = m.eval(vgk - h, vsk, vpk).is;
            break;
        case 4:
            analytic = base.dis_dvsk;
            plus = m.eval(vgk, vsk + h, vpk).is;
            minus = m.eval(vgk, vsk - h, vpk).is;
            break;
        case 5:
            analytic = base.dis_dvpk;
            plus = m.eval(vgk, vsk, vpk + h).is;
            minus = m.eval(vgk, vsk, vpk - h).is;
            break;
        default:
            analytic = base.dig_dvgk;
            plus = m.eval(vgk + h, vsk, vpk).ig;
            minus = m.eval(vgk - h, vsk, vpk).ig;
            break;
    }
    const double fd = (plus - minus) / (2.0 * h);
    REQUIRE(std::isfinite(fd));
    REQUIRE(std::abs(fd - analytic) <= kRelTol * (1.0 + std::abs(analytic)));
}
}  // namespace

TEST_CASE("pentode analytic derivatives match central differences", "[pentodecontracts]") {
    const std::vector<wdf::ReefmanPentode> models = {
        wdf::ReefmanPentode::el34(),
        wdf::ReefmanPentode::sixL6GC(),
        wdf::ReefmanPentode::el84(),
    };
    for (int knee = 0; knee < 2; ++knee) {
        for (bool se : {false, true}) {
            for (const auto& preset : models) {
                auto m = preset;
                m.knee = knee == 0 ? wdf::PentodeKneeType::DerkD
                                   : wdf::PentodeKneeType::DerkE;
                m.secondaryEmission = se;
                for (double vgk : {-40.0, -14.0, -0.2, 0.0, 0.15}) {
                    for (double vsk : {50.0, 150.0, 250.0}) {
                        for (double vpk : {5.0, 20.0, 100.0, 300.0, 390.0}) {
                            const auto c = m.eval(vgk, vsk, vpk);
                            REQUIRE(std::isfinite(c.ip));
                            REQUIRE(std::isfinite(c.is));
                            REQUIRE(std::isfinite(c.ig));
                            for (int d = 0; d < 7; ++d)
                                checkDerivative(c, m, vgk, vsk, vpk, d);
                        }
                    }
                }
            }
        }
    }
}

TEST_CASE("matched pentode branches preserve the plate and both sets of probe voltages", "[pentodecontracts]") {
    wdf::Circuit circuit;
    circuit.addSrc("drive", "0", -29.0);
    circuit.addSrc("supply", "0", 450.0);
    circuit.addSrc("rail1", "0", 430.0);
    circuit.addSrc("rail2", "0", 430.0);
    circuit.addRes("supply", "plate", 900.0);
    circuit.addRes("drive", "grid1", 1500.0);
    circuit.addRes("drive", "grid2", 1500.0);
    circuit.addRes("rail1", "screen1", 100.0);
    circuit.addRes("rail2", "screen2", 100.0);
    circuit.addPentode("plate", "screen1", "grid1", "0", wdf::k6L6GC);
    circuit.addPentode("plate", "screen2", "grid2", "0", wdf::k6L6GC);

    SECTION("identical local feeds") {
        auto reduced = circuit;
        REQUIRE(wdf::collapseMatchedPentodes(reduced) == 1);
        REQUIRE(reduced.src.size() == circuit.src.size());
        wdf::Engine original(circuit, 48000.0), paired(reduced, 48000.0);
        std::vector<std::pair<int, int>> probes;
        for (const std::string name : {"plate", "grid1", "grid2", "screen1", "screen2"}) {
            const int a = original.nodeIndex(name), b = paired.nodeIndex(name);
            REQUIRE(a >= 0);
            REQUIRE(b >= 0);
            probes.emplace_back(a, b);
        }
        auto sources = std::vector<double>{-29.0, 450.0, 430.0, 430.0};
        double error = 0.0;
        for (int n = 0; n < 512; ++n) {
            sources[0] = -29.0 + 24.0 * std::sin(0.0625 * n);
            const auto& full = original.step(sources);
            const auto& merged = paired.step(sources);
            for (const auto& [a, b] : probes)
                error = std::max(error, std::abs(full[a] - merged[b]));
        }
        REQUIRE(error < 1e-6);
    }
    SECTION("different rail set points") {
        circuit.src.back().dc -= 1.0;
        REQUIRE(wdf::collapseMatchedPentodes(circuit) == 0);
    }
    SECTION("independently driven screens") {
        const size_t driven[] = {0, 3};
        REQUIRE(wdf::collapseMatchedPentodes(circuit, driven) == 0);
    }
    SECTION("extra screen load") {
        circuit.addCap("screen2", "0", 10e-9);
        REQUIRE(wdf::collapseMatchedPentodes(circuit) == 0);
    }
    SECTION("live switch contact in a feed") {
        circuit.res.back().name = "SW1_A";
        REQUIRE(wdf::collapseMatchedPentodes(circuit) == 0);
    }
    SECTION("different model cards") {
        circuit.pent.back().model.reefman.kp += 0.01;
        REQUIRE(wdf::collapseMatchedPentodes(circuit) == 0);
    }
}

TEST_CASE("coupled DerkD plates recover both voltages across cutoff", "[pentodecontracts]") {
    constexpr double z11 = 3100., z22 = 2800.;
    const auto& left = wdf::k6L6GCPair;
    const auto& right = wdf::kEL34Pair;
    const double trial1[] = {-5., -24., 430.}, trial2[] = {210., -32., 450.};
    wdf::solver::DerkDPlate law1, law2;
    REQUIRE(law1.at(left, trial1, left.eval(trial1[1], trial1[2], trial1[0]).is));
    REQUIRE(law2.at(right, trial2, right.eval(trial2[1], trial2[2], trial2[0]).is));
    for (double mutual : {-1300., 800.}) {
        for (double plate1 : {-80., 0., 15., 400.}) {
            for (double plate2 : {-50., 3., 180., 700.}) {
                CAPTURE(mutual, plate1, plate2);
                const double i1 = left.eval(trial1[1], trial1[2], plate1).ip;
                const double i2 = right.eval(trial2[1], trial2[2], plate2).ip;
                double v1, v2;
                REQUIRE(wdf::solver::solvePentodePlatePair(law1, law2,
                    plate1 + z11 * i1 + mutual * i2, plate2 + mutual * i1 + z22 * i2,
                    z11, z22, mutual, v1, v2));
                REQUIRE(std::abs(v1 - plate1) < 1e-7);
                REQUIRE(std::abs(v2 - plate2) < 1e-7);
            }
        }
    }
}

TEST_CASE("a pentode pair solve answers within six steps however far the drive jumps", "[pentodecontracts][newton]") {
    using Pair = wdf::solver::PentodePairSolve;
    const wdf::ReefmanPentode* tubes[2] = {&wdf::k6L6GCPair.reefman, &wdf::k6L6GCPair.reefman};
    double Zp[6][6]{};
    Zp[0][0] = Zp[3][3] = 594., Zp[0][3] = Zp[3][0] = -551.;
    Zp[1][1] = 61155., Zp[4][4] = 38118.;
    Zp[2][2] = Zp[5][5] = 235., Zp[2][5] = Zp[5][2] = .35;
    Pair::Warm warm;
    long long most = 0, lost = 0;
    for (int n = 0; n < 20000; ++n) {
        const double swing = std::sin(.4 * n) * std::sin(.00548 * n);
        const double q[6] = {470. + 900. * swing, 208. * swing - 35., 455., 470. - 900. * swing, -208. * swing - 35., 455.};
        double v[6], i[6], J[6][6]{};
        std::fill(v, v + 6, NAN);
        long long evals = 0;
        Pair::eliminate(tubes, q, Zp, warm, warm, 1e-4, v, i, J, evals);
        lost += !std::all_of(v, v + 6, [](double x) { return std::abs(x) < 1e4; });
        most = std::max(most, evals);
    }
    CHECK(lost == 0);
    // Two laws a step, and at most five on-tests and bracket ends around them.
    CHECK(most <= 2 * 6 + 5);
}

TEST_CASE("an eliminated pentode pair lands on the joint Newton root", "[pentodecontracts][newton]") {
    using Pair = wdf::solver::PentodePairSolve;
    const auto& tube = wdf::k6L6GCPair;
    const wdf::ReefmanPentode* tubes[2] = {&tube.reefman, &tube.reefman};
    // The Mark IIC+ power half at all-max knobs; drives from its replay, then the corners.
    double Zp[6][6]{};
    Zp[0][0] = Zp[3][3] = 593.9722900787558, Zp[0][3] = Zp[3][0] = -551.1316180787327;
    Zp[1][1] = 61155.07745267237, Zp[4][4] = 38118.0550264446;
    Zp[2][2] = Zp[5][5] = 235.34722180370926, Zp[2][5] = Zp[5][2] = .34722180370924366;
    const struct { double q[6]; Pair::Case c; } drives[] = {
        {{914.893936361872, -233.56002336991523, 453.9625549316406, 36.081424508489405, -3.0790784002544216, 453.9625549316406}, Pair::OneOff},
        {{590.6159067429093, 20.979737710766834, 451.9123840332031, 285.53253075709074, -171.4696233637392, 451.9123840332031}, Pair::OneOff},
        {{692.7862320213768, -21.683621964989243, 447.28863525390625, 239.7486495704201, -117.27901935365377, 447.28863525390625}, Pair::BothOn},
        {{755.8850033304556, -125.31097688364113, 452.49005126953125, 193.29273104454444, 3.377886826124964, 452.49005126953125}, Pair::BothOn},
        {{957.2362580855283, -96.41611418495032, 463.2109375, -22.289606626788142, -34.726920246520166, 463.2109375}, Pair::PlateOff},
        {{942.2366074836104, -138.13977065352046, 463.2552795410156, -13.23219101785115, 9.89457477759509, 463.2552795410156}, Pair::PlateOff},
        {{1300., -200., 480., 1300., -200., 480.}, Pair::Off},
        {{1300., 40., 480., -300., -60., 480.}, Pair::BothOn},
        {{12., 25., 60., 9., 25., 60.}, Pair::BothOn},
    };
    for (const auto& d : drives) {
        CAPTURE(d.q[0], d.q[3]);
        Pair::Warm warm;
        double v[6], i[6], J[6][6]{};
        long long evals = 0;
        Pair::Case solved = Pair::Off;
        for (int calls = 0; calls < 20 && (calls == 0 || warm.open); ++calls)
            solved = Pair::eliminate(tubes, d.q, Zp, warm, warm, 1e-12, v, i, J, evals);
        REQUIRE_FALSE(warm.open);
        REQUIRE(solved == d.c);
        double x[6], f[6];
        std::copy(d.q, d.q + 6, x);
        x[1] = std::min(x[1], 0.), x[4] = std::min(x[4], 0.);
        const auto residual = [&](const double* y, double* r, wdf::PentodeCurrents (&c)[2]) {
            double m = 0.;
            for (int k = 0; k < 2; ++k)
                c[k] = tube.eval(y[3 * k + 1], y[3 * k + 2], y[3 * k]);
            const double cur[6] = {c[0].ip, c[0].ig, c[0].is, c[1].ip, c[1].ig, c[1].is};
            for (int a = 0; a < 6; ++a) {
                r[a] = y[a] - d.q[a];
                for (int b = 0; b < 6; ++b)
                    r[a] += Zp[a][b] * cur[b];
                m = std::max(m, std::abs(r[a]));
            }
            return m;
        };
        wdf::PentodeCurrents c[2];
        double fx = residual(x, f, c);
        for (int it = 0; it < 400 && fx > 1e-11; ++it) {
            double A[6][6]{}, step[6];
            for (int k = 0; k < 2; ++k) {
                const double jk[3][3] = {{c[k].dip_dvpk, c[k].dip_dvgk, c[k].dip_dvsk}, {0., c[k].dig_dvgk, 0.},
                                         {c[k].dis_dvpk, c[k].dis_dvgk, c[k].dis_dvsk}};
                for (int a = 0; a < 6; ++a)
                    for (int r = 0; r < 3; ++r)
                        for (int s = 0; s < 3; ++s)
                            A[a][3 * k + s] += Zp[a][3 * k + r] * jk[r][s];
            }
            for (int a = 0; a < 6; ++a)
                A[a][a] += 1.;
            std::copy(f, f + 6, step);
            REQUIRE(wdf::detail::solveData(&A[0][0], step, 6));
            const double big = *std::max_element(step, step + 6, [](double a, double b) { return std::abs(a) < std::abs(b); });
            double t = std::min(1., 25. / std::abs(big)), y[6], ry[6], fy = 1e300;
            for (int h = 0; h < 30; ++h, t *= .5) {
                for (int a = 0; a < 6; ++a)
                    y[a] = x[a] - t * step[a];
                if ((fy = residual(y, ry, c)) < fx)
                    break;
            }
            std::copy(y, y + 6, x), std::copy(ry, ry + 6, f), fx = fy;
        }
        REQUIRE(fx <= 1e-11);
        for (int a = 0; a < 6; ++a)
            CHECK(std::abs(v[a] - x[a]) <= 1e-9);
    }
}

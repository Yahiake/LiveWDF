#include <catch2.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

#include "devices/Pentode.h"
#include "devices/QuadricTriode.h"
#include "devices/Triode.h"
#include "format/Document.h"

TEST_CASE("12AX7 fit reproduces the datasheet at its bias point")
{
    // Vgk = -2 V, Vpk = 250 V is the operating point the paper's Table 3 fit
    // was checked against, and it is where a 12AX7 datasheet quotes ~1.2 mA.
    // The 12AX7 entry uses that fit; check that it lands in the same place --
    // this is what proves the transcription kept kP/kP2/kPg in the right slots
    // rather than merely preserving the digits.
    const auto* p = wdf::quadricTriodeByName("12AX7");
    REQUIRE(p != nullptr);

    const auto ss = wdf::quadricSmallSignal(*p, 250.0, -2.0);
    REQUIRE(ss.ip == Approx(1.2e-3).margin(2.0e-4));  // ~1.2 mA
    REQUIRE(ss.gm > 0.0);                            // dIp/dVgk > 0
    REQUIRE(ss.gds > 0.0);                           // dIp/dVpk > 0

    // `mu = gm/gds` is *exactly* kPg/(2*kP2) for the quadric law (gm = kPg*q,
    // gds = 2*kP2*q, and q cancels), so the table's coefficients must reproduce
    // each tube's published amplification factor. This is the check that proves
    // kP/kP2/kPg landed in the right slots -- far stronger than comparing raw
    // digits, and it catches any transposed pair.
    struct KnownMu {
        const char* name;
        double published;
    };
    const KnownMu known[] = {
        {"12AX7", 100.0}, {"12AT7", 60.0}, {"12AU7", 17.5}, {"12AY7", 44.0},
    };
    for (const auto& k : known) {
        const auto* t = wdf::quadricTriodeByName(k.name);
        REQUIRE(t != nullptr);

        const auto kss = wdf::quadricSmallSignal(*t, 250.0, -2.0);
        REQUIRE(kss.gds > 0.0);
        const double mu = kss.gm / kss.gds;

        // The identity holds exactly, at any bias point.
        REQUIRE(mu == Approx(t->kPg / (2.0 * t->kP2)));
        // And it lands on the datasheet figure.
        REQUIRE(mu == Approx(k.published).margin(0.20 * k.published));
    }

    // mu is monotone across the family: 12AX7 (100) > 12AT7 (60) > 12AU7 (17.5).
    const double muAX7 = wdf::quadricTriodeByName("12AX7")->kPg / (2.0 * wdf::quadricTriodeByName("12AX7")->kP2);
    const double muAT7 = wdf::quadricTriodeByName("12AT7")->kPg / (2.0 * wdf::quadricTriodeByName("12AT7")->kP2);
    const double muAU7 = wdf::quadricTriodeByName("12AU7")->kPg / (2.0 * wdf::quadricTriodeByName("12AU7")->kP2);
    REQUIRE(muAX7 > muAT7);
    REQUIRE(muAT7 > muAU7);

    // Below cutoff the law is flat and both derivatives vanish.
    const auto off = wdf::quadricSmallSignal(*p, 250.0, -300.0);
    REQUIRE(off.ip == 0.0);
    REQUIRE(off.gm == 0.0);
    REQUIRE(off.gds == 0.0);
}

TEST_CASE("Removed tube card ids load as their one card")
{
    std::ifstream file("schematics/amps/Fender Princeton Reverb AA1164.livewdf");
    std::stringstream text;
    text << file.rdbuf();
    wdf::LiveWDFDocument shipped;
    std::string shippedError;
    REQUIRE(wdf::LiveWDFDocument::fromJson(text.str(), shipped, shippedError));
    const auto countTriodes = [](const wdf::Circuit& c, const char* card) {
        return std::ranges::count_if(c.tri, [&](const wdf::Tri& t) { return t.model.p.kP2 == wdf::quadricTriodeByName(card)->kP2; });
    };
    const auto shipped12AX7 = countTriodes(shipped.toCircuit(), "12AX7");
    const std::pair<const char*, const char*> renamed[] = {
        {"12AX7A", "12AX7"}, {"12AX7ASYL", "12AX7"}, {"7025", "12AX7"}, {"ECC83", "12AX7"}, {"ECC81", "12AT7"},
        {"KOREN-EL34", "EL34"}, {"KOREN-EL34PAIR", "EL34PAIR"}, {"KOREN-6L6GC", "6L6GC"},
        {"KOREN-6L6GCPAIR", "6L6GCPAIR"}, {"KOREN-EL84", "EL84"}, {"KOREN-6V6S", "6V6S"}};
    for (const auto& [old, card] : renamed) {
        INFO(old);
        const bool pentode = wdf::findPentodeByName(card) != nullptr;
        std::string json = text.str();
        const std::string from = pentode ? "\"model\": \"6V6\"" : "\"model\": \"12AX7\"";
        int replaced = 0;
        for (auto at = json.find(from); at != std::string::npos; at = json.find(from, at), ++replaced)
            json.replace(at, from.size(), std::string("\"model\": \"") + old + "\"");
        wdf::LiveWDFDocument doc;
        std::string error;
        REQUIRE(wdf::LiveWDFDocument::fromJson(json, doc, error));
        CHECK(std::ranges::count(doc.components, std::string(card), [](const auto& c) {
            return c.properties.count("model") ? c.properties.at("model") : std::string();
        }) >= replaced);
        const auto circuit = doc.toCircuit();
        if (pentode)
            CHECK(std::ranges::count(circuit.pent, *wdf::findPentodeByName(card), &wdf::Pent::model) == replaced);
        else
            CHECK(countTriodes(circuit, card) == shipped12AX7);
    }
}

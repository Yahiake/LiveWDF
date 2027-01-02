#include <catch2.hpp>

#include <clocale>

#include "format/Json.h"
#include "format/ValueFormat.h"
#include "spice/SpiceNet.h"

TEST_CASE("Numbers are read and written with a point under a comma locale", "[format]") {
    struct RestoreLocale {
        std::string saved = std::setlocale(LC_NUMERIC, nullptr);
        ~RestoreLocale() { std::setlocale(LC_NUMERIC, saved.c_str()); }
    } restore;
    if (!std::setlocale(LC_NUMERIC, "nl_NL.UTF-8") && !std::setlocale(LC_NUMERIC, "de_DE.UTF-8")) {
        WARN("neither nl_NL nor de_DE is installed, nothing checked");
        return;
    }

    wdf::json::Value json;
    std::string error;
    REQUIRE(wdf::json::Value::parse("[0.34, -1.037e-15, 47000]", json, error));
    CHECK(json.arrVal[0].numVal == 0.34);
    CHECK(json.arrVal[1].numVal == -1.037e-15);
    CHECK(json.serialize() == "[\n  0.34,\n  -1.037e-15,\n  47000\n]");

    CHECK(livewdf::editor::parseValue("4.7k") == 4.7 * 1e3);
    CHECK(livewdf::editor::formatValue(4700., "") == "4.7k");
    CHECK(wdf::parseExpr("2.5") == 2.5);
}

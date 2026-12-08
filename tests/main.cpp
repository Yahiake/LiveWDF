// Catch2 v2 single-header runner for LiveWDF tests.
#define CATCH_CONFIG_RUNNER
#include <catch2.hpp>

#include "wdf/EngineStep.h"

int main(int argc, char* argv[]) {
    wdf::EngineStep::switchesFromEnvironment();
    return Catch::Session().run(argc, argv);
}

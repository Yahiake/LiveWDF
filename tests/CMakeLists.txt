cmake_minimum_required(VERSION 3.22)

# ------------------------------------------------------------------------------
# Test and benchmark support
#
# The test tree is grouped by the layer it exercises, mirroring `src/`:
#
#   smoke/        build and harness sanity
#   engine/       WDF engine contracts
#   devices/      device laws and models
#   spice/        netlist parser
#   circuit/      SPQR/tree prototypes
#   compiler/     netlist -> compiled circuit (no engine, no sample rate)
#   runtime/      runtime facade contracts and dense-engine parity
#   format/       document model, diagnostics, loading
#   integration/  cross-layer fixtures and oracles
#   bench/        manual instruments, never CTest gates
#   support/      shared fixtures and helpers
#   oracle/       generated/reference headers
#
# One binary is deliberate: Catch2 gives the filtering, and the engine tests
# must stay JUCE-free. The editor has its own binary under `tests/editor`.
# ------------------------------------------------------------------------------

add_library(livewdf_test_support INTERFACE)
target_include_directories(livewdf_test_support INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(livewdf_test_support INTERFACE livewdf livewdf_options)

add_executable(livewdf_tests
    main.cpp

    smoke/test_smoke.cpp
    smoke/test_runtime_kernels.cpp

    engine/test_engine_smoke.cpp
    engine/test_accounting.cpp
    engine/test_block_solve.cpp
    engine/test_circuit_plan.cpp
    engine/test_core_contracts.cpp
    engine/test_nan_sentinel.cpp
    engine/test_elements_l_i.cpp
    engine/test_newton_solver.cpp
    engine/test_root_groups.cpp
    engine/test_root_quadric.cpp
    engine/test_varres.cpp
    engine/test_vcvs.cpp
    engine/test_opamp_engine.cpp

    devices/test_device_registry.cpp
    devices/test_diode.cpp
    devices/test_diode_pair_port.cpp
    devices/test_jfet.cpp
    devices/test_mosfet.cpp
    devices/test_pentode.cpp
    devices/test_pentode_contracts.cpp
    devices/test_device_jacobian_contracts.cpp
    devices/test_pot_and_diodes.cpp
    devices/test_transformer.cpp
    devices/test_triode_grid.cpp
    devices/test_new_presets.cpp
    devices/test_bjt.cpp
    devices/test_bjt_engine.cpp
    devices/test_bjt_reference.cpp
    devices/test_opamp.cpp
    devices/test_power_supply.cpp
    devices/test_omega.cpp
    dsp/test_bucket_brigade.cpp
    dsp/test_rms_detector.cpp
    dsp/test_halfband_oversampler.cpp

    spice/test_spice_parser.cpp
    spice/test_dense_diagnostics.cpp
    spice/test_root_transfer_diagnostics.cpp

    circuit/test_spqr_tree.cpp
    circuit/test_tree_executor.cpp
    circuit/test_signal_flow.cpp
    circuit/test_pot_contracts.cpp

    compiler/test_compiler.cpp
    compiler/test_stage_partition.cpp
    runtime/test_runtime_parity.cpp
    runtime/test_runtime_allocation.cpp

    format/test_ac_source.cpp
    format/test_connectivity.cpp
    # `test_livewdf_file.cpp`, `test_reload.cpp`: deleted with the format's move to
    # geometry-only. Both fixtures wrote net names beside pins (`pins = {{"pos",
    # "in"}}`) and drew nothing, which is the one thing the format no longer
    # carries -- so the round trips they existed for have no v3 equivalent to
    # rewrite into, and a v2 fixture is refused rather than reconciled.
    format/test_lowpass_shapes.cpp
    format/test_sections.cpp
    format/test_terminals.cpp

    integration/test_circuits_extra.cpp
    integration/test_extended_circuits.cpp
    # `test_fuzz_face.cpp` and `fuzz_face_fixture.{h,cpp}` deleted: the embedded
    # sheet is a v2 document -- it carries `pins` maps and wire `net` names and
    # draws nothing at its own pin points -- and legacy documents are refused, not
    # reconciled. BJT coverage lives in `devices/test_bjt*.cpp`, which builds the
    # circuit directly.
    integration/test_oracle_ngspice.cpp
    integration/test_oracle_parts.cpp
    integration/test_oracle_ngspice_transistors.cpp
    integration/test_oracle_wdf_compiler.cpp

    link/test_gp50_link.cpp)
target_link_libraries(livewdf_tests PRIVATE livewdf_test_support livewdf_gp50_sim)
if(livewdf_avx2_kernels)
    target_compile_definitions(livewdf_tests PRIVATE LIVEWDF_BUILD_AVX2)
endif()
target_include_directories(livewdf_tests SYSTEM PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/catch2")

add_test(NAME livewdf_tests COMMAND livewdf_tests
    WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}")
add_test(NAME livewdf_deadline_abort COMMAND livewdf_tests "[deadline]"
    WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}")

set(gp50_lean "${PROJECT_SOURCE_DIR}/firmware/gp50")
add_executable(livewdf_gp50_lean_tests ${gp50_lean}/test/test_gp50_lean.c ${gp50_lean}/audio/lean_looper.c
    ${gp50_lean}/audio/lean_tuner.c ${gp50_lean}/ui/lean_footswitch.c ${gp50_lean}/ui/lean_models.c
    ${gp50_lean}/opengp5/nds32/lean_pack.c)
if(NOT MSVC)
    target_link_libraries(livewdf_gp50_lean_tests PRIVATE m)
endif()
add_test(NAME livewdf_gp50_lean COMMAND livewdf_gp50_lean_tests
    "${PROJECT_SOURCE_DIR}/tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")

# GP-50 Full kernels: each device's exporter writes its coefficient header, its parity check runs the C kernel against the engine
function(gp50_full_kernel name schematic)
    add_executable(livewdf_gp50_full_export_${name} ${gp50_lean}/full/export_${name}.cpp)
    target_link_libraries(livewdf_gp50_full_export_${name} PRIVATE livewdf)
    set(header "${CMAKE_CURRENT_BINARY_DIR}/gp50_full/${name}_coefficients.h")
    add_custom_command(OUTPUT "${header}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_CURRENT_BINARY_DIR}/gp50_full"
        COMMAND livewdf_gp50_full_export_${name} "${PROJECT_SOURCE_DIR}/schematics/pedals_fx/${schematic}.livewdf" "${header}"
        DEPENDS livewdf_gp50_full_export_${name})
    add_executable(livewdf_gp50_full_parity_${name} ${gp50_lean}/full/parity_${name}.cpp "${header}")
    target_include_directories(livewdf_gp50_full_parity_${name} PRIVATE ${gp50_lean}/full "${CMAKE_CURRENT_BINARY_DIR}/gp50_full")
    target_link_libraries(livewdf_gp50_full_parity_${name} PRIVATE livewdf)
endfunction()
gp50_full_kernel(microamp "MXR Micro Amp")
add_executable(livewdf_gp50_full_export ${gp50_lean}/full/export_full.cpp)
target_include_directories(livewdf_gp50_full_export PRIVATE ${gp50_lean}/full)
target_link_libraries(livewdf_gp50_full_export PRIVATE livewdf)
# The TS808's op-amps have the class-AB output, the RAT's LM308 sits on its rails
foreach(pedal "Ibanez TS_808" "Pro Co RAT LM308")
    string(MAKE_C_IDENTIFIER "${pedal}" test)
    add_test(NAME livewdf_gp50_full_null_${test} COMMAND livewdf_gp50_full_export
        "${PROJECT_SOURCE_DIR}/schematics/pedals_fx/${pedal}.livewdf"
        "${PROJECT_SOURCE_DIR}/tests/fixtures/guitarjam-di/strat-neck-middle-di.wav" --max-null-db -80)
endforeach()

if(NOT CMAKE_CROSSCOMPILING)
    find_package(Python3 3.8 COMPONENTS Interpreter REQUIRED)
    add_executable(livewdf_circuit_render regression/render_circuit.cpp)
    target_link_libraries(livewdf_circuit_render PRIVATE livewdf_test_support)
    set(circuit_regression_args
        --renderer "$<TARGET_FILE:livewdf_circuit_render>"
        --baseline "${CMAKE_CURRENT_SOURCE_DIR}/fixtures/circuit_regressions")
    foreach(suite IN ITEMS smoke controls)
        add_test(NAME livewdf_circuit_${suite}
            COMMAND "${Python3_EXECUTABLE}" -B "${PROJECT_SOURCE_DIR}/tools/check_circuit_regressions.py"
                ${circuit_regression_args} --suite "${suite}"
                --report "${CMAKE_CURRENT_BINARY_DIR}/circuit-${suite}.json")
        set_tests_properties(livewdf_circuit_${suite} PROPERTIES LABELS "circuits;regression" TIMEOUT 600)
    endforeach()
    add_test(NAME livewdf_circuit_ngspice_references
        COMMAND "${Python3_EXECUTABLE}" -B "${PROJECT_SOURCE_DIR}/tools/check_ngspice_references.py"
            ${circuit_regression_args} --report "${CMAKE_CURRENT_BINARY_DIR}/circuit-ngspice.json")
    set_tests_properties(livewdf_circuit_ngspice_references PROPERTIES LABELS "circuits;regression;oracle" TIMEOUT 600)
    add_test(NAME livewdf_circuit_checker_contracts
        COMMAND "${Python3_EXECUTABLE}" -B -m unittest discover
            -s "${CMAKE_CURRENT_SOURCE_DIR}/regression" -p test_circuit_checker.py)
    set_tests_properties(livewdf_circuit_checker_contracts PROPERTIES LABELS "circuits;regression" TIMEOUT 30)
endif()

# ------------------------------------------------------------------------------
# Manual instruments
#
# These are not registered with CTest. They answer performance questions, and a
# benchmark that becomes a pass/fail gate stops being a measurement.
# ------------------------------------------------------------------------------

add_executable(livewdf_bench_circuits bench/bench_circuits.cpp)
target_link_libraries(livewdf_bench_circuits PRIVATE livewdf_test_support)

add_executable(livewdf_bench_circuit_plan bench/bench_circuit_plan.cpp)
target_link_libraries(livewdf_bench_circuit_plan PRIVATE livewdf)

add_executable(livewdf_bench bench/bench_stage.cpp)
target_link_libraries(livewdf_bench PRIVATE livewdf_test_support)

add_executable(livewdf_bench_floor bench/bench_floor.cpp)
target_link_libraries(livewdf_bench_floor PRIVATE livewdf_test_support)

add_executable(livewdf_bench_omega bench/bench_omega.cpp)
target_link_libraries(livewdf_bench_omega PRIVATE livewdf_test_support)

add_executable(livewdf_bench_tree bench/bench_tree.cpp)
target_link_libraries(livewdf_bench_tree PRIVATE livewdf_test_support)

add_executable(livewdf_bench_scaling bench/bench_scaling.cpp)
target_link_libraries(livewdf_bench_scaling PRIVATE livewdf_test_support)

add_executable(livewdf_bench_runtime bench/bench_runtime.cpp)
target_link_libraries(livewdf_bench_runtime PRIVATE livewdf_test_support)

add_executable(livewdf_bench_parts bench/bench_parts.cpp)
target_link_libraries(livewdf_bench_parts PRIVATE livewdf_test_support)

add_executable(livewdf_bench_semiconductors bench/bench_semiconductors.cpp)
target_link_libraries(livewdf_bench_semiconductors PRIVATE livewdf_test_support)

# Compile the generated C++ and compare its stateful output through clipping.
if(NOT CMAKE_CROSSCOMPILING)
    add_executable(livewdf_generate_fixtures codegen/generate_fixtures.cpp)
    target_link_libraries(livewdf_generate_fixtures PRIVATE livewdf livewdf_options)
    set(generated_steps generated_rlc.h generated_diode.h generated_external.h generated_amp.h)
    add_custom_command(OUTPUT ${generated_steps}
        COMMAND livewdf_generate_fixtures ${generated_steps}
        DEPENDS livewdf_generate_fixtures VERBATIM)
    add_executable(livewdf_test_generated codegen/test_generated.cpp ${generated_steps})
    target_include_directories(livewdf_test_generated PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
    target_link_libraries(livewdf_test_generated PRIVATE livewdf livewdf_options)
    add_test(NAME livewdf_test_generated COMMAND livewdf_test_generated)
endif()

# Exercise both delay orientations through the same public exporter as a user.
if(NOT CMAKE_CROSSCOMPILING)
    set(delayed_fixture "${PROJECT_SOURCE_DIR}/schematics/pedals_fx/Boss BD-2 Blues Driver.livewdf")
    foreach(form IN ITEMS delayed delayed-reverse)
        add_custom_command(OUTPUT "generated_${form}.h"
            COMMAND ${CMAKE_COMMAND}
                "-DCODEGEN=$<TARGET_FILE:livewdf_codegen>" "-DCIRCUIT=${delayed_fixture}"
                "-DFORM=--${form}" "-DHEADER=${CMAKE_CURRENT_BINARY_DIR}/generated_${form}.h"
                -P "${CMAKE_CURRENT_SOURCE_DIR}/codegen/emit_delayed_fixture.cmake"
            DEPENDS livewdf_codegen "${delayed_fixture}" codegen/emit_delayed_fixture.cmake
            VERBATIM)
    endforeach()
    add_executable(livewdf_test_delayed_codegen codegen/test_delayed.cpp
        generated_delayed.h generated_delayed-reverse.h)
    target_include_directories(livewdf_test_delayed_codegen PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
    target_link_libraries(livewdf_test_delayed_codegen PRIVATE livewdf_test_support)
    add_test(NAME livewdf_test_delayed_codegen COMMAND livewdf_test_delayed_codegen "${delayed_fixture}")
endif()

add_executable(livewdf_rig_budget_test embedded/test_rig_budget.c)
target_include_directories(livewdf_rig_budget_test PRIVATE "${PROJECT_SOURCE_DIR}/embedded")
set_target_properties(livewdf_rig_budget_test PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)
add_test(NAME livewdf_rig_budget COMMAND livewdf_rig_budget_test)

add_executable(livewdf_rig_link_test embedded/test_rig_link.c)
target_include_directories(livewdf_rig_link_test PRIVATE "${PROJECT_SOURCE_DIR}/embedded")
target_link_libraries(livewdf_rig_link_test PRIVATE $<$<NOT:$<C_COMPILER_ID:MSVC>>:m>)
set_target_properties(livewdf_rig_link_test PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)
add_test(NAME livewdf_rig_link COMMAND livewdf_rig_link_test)

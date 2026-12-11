# GP-50 support on the host, only with LIVEWDF_BUILD_GP50: the link core and simulated pedal, the plugin's Link device
# sheet, and host tests of the firmware's C and C++ parts. The image itself is build.py's, with the fork's toolchain.
add_subdirectory(link)

foreach(plugin LiveWDF_Plugin LiveWDF_Rig LiveWDF_Synth)
    if(TARGET ${plugin})
        target_sources(${plugin} PRIVATE link/LinkDevice.cpp link/LinkDevice.h)
        target_include_directories(${plugin} PRIVATE embedded)
        target_link_libraries(${plugin} PRIVATE livewdf_link)
        target_compile_definitions(${plugin} PRIVATE LIVEWDF_GP50=1)
    endif()
endforeach()

if(NOT LIVEWDF_BUILD_TESTS)
    return()
endif()

set(plugin_source "${PROJECT_SOURCE_DIR}/plugin/source")
set(profiles "${PROJECT_SOURCE_DIR}/schematics/power-profiles")

add_executable(livewdf_lite_player_test test/test_lite_player.cpp ${plugin_source}/SuperSimplePowerAmp.cpp embedded/lite_player.cpp)
target_include_directories(livewdf_lite_player_test PRIVATE ${plugin_source} ${PROJECT_SOURCE_DIR}/src embedded)
target_compile_definitions(livewdf_lite_player_test PRIVATE LITE_PROFILE="${profiles}/fender-bassman-5f6-a-preamp.json")
target_link_libraries(livewdf_lite_player_test PRIVATE livewdf_options)
add_test(NAME livewdf_lite_player COMMAND livewdf_lite_player_test)

add_executable(livewdf_lite_player_c_test test/test_lite_player_c.cpp ${plugin_source}/SuperSimplePowerAmp.cpp embedded/lite_player.c)
target_include_directories(livewdf_lite_player_c_test PRIVATE ${plugin_source} ${PROJECT_SOURCE_DIR}/src embedded)
target_compile_definitions(livewdf_lite_player_c_test PRIVATE LITE_PROFILES="${profiles}")
target_link_libraries(livewdf_lite_player_c_test PRIVATE livewdf_options)
add_test(NAME livewdf_lite_player_c COMMAND livewdf_lite_player_c_test)

add_executable(livewdf_gp50_lean_tests test/test_gp50_lean.c audio/lean_looper.c audio/lean_tuner.c ui/lean_footswitch.c
    ui/lean_models.c opengp5/nds32/lean_pack.c)
if(NOT MSVC)
    target_link_libraries(livewdf_gp50_lean_tests PRIVATE m)
endif()
add_test(NAME livewdf_gp50_lean COMMAND livewdf_gp50_lean_tests
    "${PROJECT_SOURCE_DIR}/tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")

foreach(test rig_budget rig_link)
    add_executable(livewdf_${test}_test test/test_${test}.c)
    target_include_directories(livewdf_${test}_test PRIVATE embedded)
    target_link_libraries(livewdf_${test}_test PRIVATE $<$<NOT:$<C_COMPILER_ID:MSVC>>:m>)
    set_target_properties(livewdf_${test}_test PROPERTIES C_STANDARD 99 C_STANDARD_REQUIRED ON)
    add_test(NAME livewdf_${test} COMMAND livewdf_${test}_test)
endforeach()

if(TARGET livewdf_tests)
    target_sources(livewdf_tests PRIVATE test/test_gp50_link.cpp)
    target_link_libraries(livewdf_tests PRIVATE livewdf_gp50_sim)
endif()

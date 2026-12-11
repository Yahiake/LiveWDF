# The GP-50 link core: the Rig apps, the firmware and the simulator share it, so it stays free of JUCE and the engine.
add_library(livewdf_link STATIC gp50_link.c gp50_client.cpp)
target_include_directories(livewdf_link PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
find_package(Threads REQUIRED)
target_link_libraries(livewdf_link PUBLIC Threads::Threads PRIVATE livewdf_options)
set_target_properties(livewdf_link PROPERTIES C_STANDARD 99 POSITION_INDEPENDENT_CODE ON)

# The simulated pedal: its device side links into the tests, its socket and pty server is a host tool.
add_library(livewdf_gp50_sim STATIC ../tools/gp50_sim/gp50_sim.c)
target_include_directories(livewdf_gp50_sim PUBLIC ../tools/gp50_sim ../embedded)
target_link_libraries(livewdf_gp50_sim PUBLIC livewdf_link PRIVATE livewdf_options)
set_target_properties(livewdf_gp50_sim PROPERTIES C_STANDARD 99)
if(UNIX)
    add_executable(gp50_link_sim ../tools/gp50_sim/main.c)
    target_link_libraries(gp50_link_sim PRIVATE livewdf_gp50_sim)
endif()

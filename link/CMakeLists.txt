# The GP-50 link core: the Rig apps, the firmware and the simulator share it, so it stays free of JUCE and the engine.
add_library(livewdf_link STATIC gp50_link.c gp50_client.cpp)
target_include_directories(livewdf_link PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
find_package(Threads REQUIRED)
target_link_libraries(livewdf_link PUBLIC Threads::Threads PRIVATE livewdf_options)
set_target_properties(livewdf_link PROPERTIES C_STANDARD 99 POSITION_INDEPENDENT_CODE ON)

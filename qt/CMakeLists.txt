# Also configures on its own (cmake -S qt), without the rest of LiveWDF.
cmake_minimum_required(VERSION 3.22)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(LiveWDFQt LANGUAGES C CXX)
    option(LIVEWDF_BUILD_TESTS "Build LiveWDF tests" ON)
    enable_testing()
endif()

set(LIVEWDF_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")
add_subdirectory("${LIVEWDF_ROOT}/io" io)

add_subdirectory("${LIVEWDF_ROOT}/kit" kit)

find_package(Qt6 REQUIRED COMPONENTS Widgets Svg)
add_executable(livewdf_qt main.cpp ShellWindow.cpp)
target_compile_options(livewdf_qt PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(livewdf_qt PRIVATE livewdf_io deskkit Qt6::Widgets)

if(NOT TARGET livewdf_view_qt)
    add_subdirectory("${LIVEWDF_ROOT}/view" view)
endif()
set(CMAKE_AUTOMOC ON)
qt_add_library(livewdf_rig_window STATIC
    RigWindow.cpp RigWindow.h ChainStrip.cpp ChainStrip.h DevicePicker.cpp DevicePicker.h PresetBrowser.cpp PresetBrowser.h
    RigLibrary.cpp RigLibrary.h RigModel.cpp RigModel.h "${LIVEWDF_ROOT}/view/qt/FileDevice.cpp")
target_compile_options(livewdf_rig_window PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(livewdf_rig_window PUBLIC LIVEWDF_ROOT="${LIVEWDF_ROOT}")
target_include_directories(livewdf_rig_window PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" PRIVATE "${LIVEWDF_ROOT}/src" "${LIVEWDF_ROOT}/plugin/source")
target_link_libraries(livewdf_rig_window PUBLIC livewdf_view_qt deskkit)
qt_add_executable(livewdf_rig rig-main.cpp ShellWindow.cpp)
target_link_libraries(livewdf_rig PRIVATE livewdf_rig_window livewdf_io)

if(LIVEWDF_BUILD_TESTS)
    add_executable(livewdf_io_tests "${LIVEWDF_ROOT}/tests/main.cpp" "${LIVEWDF_ROOT}/tests/io/test_null_device.cpp")
    target_include_directories(livewdf_io_tests SYSTEM PRIVATE "${LIVEWDF_ROOT}/third_party/catch2")
    target_link_libraries(livewdf_io_tests PRIVATE livewdf_io)
    add_test(NAME livewdf_io_tests COMMAND livewdf_io_tests)

    find_package(Qt6 REQUIRED COMPONENTS Test)
    qt_add_executable(livewdf_rig_window_tests "${LIVEWDF_ROOT}/tests/qt/test_rig_window.cpp")
    target_link_libraries(livewdf_rig_window_tests PRIVATE livewdf_rig_window Qt6::Test)
    add_test(NAME livewdf_rig_window_tests COMMAND livewdf_rig_window_tests)
endif()

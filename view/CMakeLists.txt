# The device views: a toolkit-free core and its Qt painter. Also configures on its own (cmake -S view), without the rest of LiveWDF.
cmake_minimum_required(VERSION 3.22)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(LiveWDFView LANGUAGES CXX)
    option(LIVEWDF_BUILD_TESTS "Build LiveWDF tests" ON)
    enable_testing()
endif()
set(LIVEWDF_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")

add_library(livewdf_view STATIC core/Draw.cpp core/Gestures.cpp core/Layout.cpp core/Look.cpp core/Meter.cpp core/Painter.cpp)
target_compile_features(livewdf_view PUBLIC cxx_std_20)
target_compile_options(livewdf_view PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(livewdf_view PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" PRIVATE "${LIVEWDF_ROOT}/src")

find_package(Qt6 REQUIRED COMPONENTS Gui Widgets)
set(CMAKE_AUTOMOC ON)
qt_add_library(livewdf_view_qt STATIC qt/DeviceWidget.cpp qt/DeviceWidget.h qt/Fronts.cpp qt/QtPainter.cpp)
target_compile_options(livewdf_view_qt PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(livewdf_view_qt PUBLIC livewdf_view Qt6::Gui Qt6::Widgets)
qt_add_resources(livewdf_view_qt livewdf_view_fonts PREFIX /livewdf/view BASE "${LIVEWDF_ROOT}/editor/assets/fonts"
    FILES "${LIVEWDF_ROOT}/editor/assets/fonts/Inter-Regular.ttf" "${LIVEWDF_ROOT}/editor/assets/fonts/Inter-Bold.ttf")

# render draws a look to a file, demo opens it in a window.
foreach(tool render demo)
    qt_add_executable(livewdf_view_${tool} qt/${tool}.cpp qt/FileDevice.cpp)
    target_compile_options(livewdf_view_${tool} PRIVATE -Wall -Wextra -Wpedantic)
    target_include_directories(livewdf_view_${tool} PRIVATE "${LIVEWDF_ROOT}/src")
    target_link_libraries(livewdf_view_${tool} PRIVATE livewdf_view_qt)
endforeach()

if(LIVEWDF_BUILD_TESTS)
    add_executable(livewdf_view_tests "${LIVEWDF_ROOT}/tests/main.cpp" "${LIVEWDF_ROOT}/tests/view/test_layout.cpp" "${LIVEWDF_ROOT}/tests/view/test_gestures.cpp")
    target_include_directories(livewdf_view_tests SYSTEM PRIVATE "${LIVEWDF_ROOT}/third_party/catch2")
    target_compile_definitions(livewdf_view_tests PRIVATE LIVEWDF_LOOKS="${LIVEWDF_ROOT}/schematics/device-looks.json")
    target_link_libraries(livewdf_view_tests PRIVATE livewdf_view)
    add_test(NAME livewdf_view_tests COMMAND livewdf_view_tests)

    find_package(Qt6 REQUIRED COMPONENTS Test)
    qt_add_executable(livewdf_view_widget_tests "${LIVEWDF_ROOT}/tests/view/test_widget.cpp")
    target_link_libraries(livewdf_view_widget_tests PRIVATE livewdf_view_qt Qt6::Test)
    add_test(NAME livewdf_view_widget_tests COMMAND livewdf_view_widget_tests)
endif()

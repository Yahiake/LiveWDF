cmake_minimum_required(VERSION 3.21)
project(deskkit LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
find_package(Qt6 6.5 REQUIRED COMPONENTS Widgets Svg)

# Where the sources, resources and the ui folder (theme, fonts, icons) are; a copy of the set points these at its own.
set(DESKKIT_APP "${CMAKE_CURRENT_SOURCE_DIR}" CACHE PATH "")
set(DESKKIT_UI "${CMAKE_CURRENT_SOURCE_DIR}/ui" CACHE PATH "")
cmake_path(NORMAL_PATH DESKKIT_APP)
cmake_path(NORMAL_PATH DESKKIT_UI)
set(src ${DESKKIT_APP}/src)

qt_add_library(deskkit STATIC
    ${src}/theme.cpp ${src}/theme.h
    ${src}/style.cpp ${src}/style.h ${src}/painters.cpp
    ${src}/iconbutton.cpp ${src}/iconbutton.h
    ${src}/inlineeditor.cpp ${src}/inlineeditor.h
    ${src}/theme/skin.cpp ${src}/theme/skin.h
    ${src}/theme/solids.cpp ${src}/theme/solids.h
    ${src}/theme/sheetmetal.cpp ${src}/theme/sheetmetal.h
    ${src}/theme/modulewindow.cpp ${src}/theme/modulewindow.h
    ${src}/devices/faceplate.cpp ${src}/devices/faceplate.h
    ${src}/devices/parameter.cpp ${src}/devices/parameter.h
    ${src}/devices/parameterknob.cpp ${src}/devices/parameterknob.h ${src}/devices/wheelgesture.h
)
qt_add_resources(deskkit tables PREFIX / BASE ${DESKKIT_APP}/resources FILES
    ${DESKKIT_APP}/resources/theme-fallback.json
    ${DESKKIT_APP}/resources/skins/flat.json ${DESKKIT_APP}/resources/skins/real.json
)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${DESKKIT_UI}/theme/tokens.json tokens.cmake)
execute_process(COMMAND ${CMAKE_COMMAND} -DUI=${DESKKIT_UI} -DOUT=${CMAKE_CURRENT_BINARY_DIR}/include/deskkit/tokens.h
    -P ${CMAKE_CURRENT_SOURCE_DIR}/tokens.cmake COMMAND_ERROR_IS_FATAL ANY)
target_include_directories(deskkit PUBLIC ${src} ${src}/devices ${CMAKE_CURRENT_BINARY_DIR}/include)
target_compile_definitions(deskkit PUBLIC QT_NO_KEYWORDS PRIVATE LIVEWDF_UI_DIR="${DESKKIT_UI}")
target_compile_options(deskkit PRIVATE -Wall -Wextra -Wno-missing-field-initializers)
target_link_libraries(deskkit PUBLIC Qt6::Widgets Qt6::Svg)

qt_add_executable(deskkit-device-window example/main.cpp)
target_link_libraries(deskkit-device-window PRIVATE deskkit)

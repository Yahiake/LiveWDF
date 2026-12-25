cmake_minimum_required(VERSION 3.22)
set(LIVEWDF_VERSION 0.1.0 CACHE STRING "Version stamped into the binaries")
# A beta passes a pre-release version (1.0.5-beta.20261207); bundle and installer fields only take its numbers.
string(REGEX MATCH "^[0-9.]+" LIVEWDF_VERSION_NUMBER "${LIVEWDF_VERSION}")
project(LiveWDF VERSION ${LIVEWDF_VERSION_NUMBER} LANGUAGES C CXX)

# --- Language / toolchain -----------------------------------------------------
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
# A plugin can't count on the VC++ runtime being installed, so it is linked in.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

option(LIVEWDF_BUILD_TESTS "Build LiveWDF tests" ON)
option(LIVEWDF_BUILD_GP50 "Build GP-50 support and tests" OFF)

# Shared warning options for LiveWDF targets (third_party is included as SYSTEM).
add_library(livewdf_options INTERFACE)
if(MSVC)
    target_compile_options(livewdf_options INTERFACE /W4 /permissive- /utf-8 /D_USE_MATH_DEFINES /D_CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(livewdf_options INTERFACE -Wall -Wextra -Wpedantic)
endif()

# --- Core library -------------------------------------------------------------
# Layout (see docs/ARCHITECTURE.md):
#   src/spice/    SPICE front end: parser -> netlist IR
#   src/circuit/  SPQR contraction, R-type scattering, tree compilation
#   src/devices/  nonlinear device models (triode, pentode, diode)
#   src/wdf/      engine: dense step, root solve, compile, buffers
#   src/format/   native .livewdf document/JSON format
#
# The core is deliberately JUCE-free. Anything that includes a JUCE header
# lives under `plugin/` or `editor/`, whose targets own the JUCE include paths.
file(GLOB_RECURSE LIVEWDF_SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp")

add_library(livewdf STATIC ${LIVEWDF_SOURCES})
target_include_directories(livewdf PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_link_libraries(livewdf PRIVATE livewdf_options)

file(GLOB_RECURSE LIVEWDF_ENGINE_SOURCES CONFIGURE_DEPENDS src/wdf/* src/devices/* src/spice/*)
set(engine_hash "${CMAKE_CURRENT_BINARY_DIR}/generated/EngineHash.h")
add_custom_command(OUTPUT "${engine_hash}"
    COMMAND "${CMAKE_COMMAND}" "-DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/src" "-DENGINE_HASH_HEADER=${engine_hash}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/EngineHash.cmake"
    DEPENDS ${LIVEWDF_ENGINE_SOURCES} cmake/EngineHash.cmake
    VERBATIM)
target_sources(livewdf PRIVATE "${engine_hash}")
set_source_files_properties(src/format/ProbeCache.cpp PROPERTIES INCLUDE_DIRECTORIES "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_compile_definitions(livewdf PRIVATE LIVEWDF_VERSION_STRING="${LIVEWDF_VERSION}")
set_target_properties(livewdf PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Only the dispatched kernels may contain AVX2/FMA instructions. Keep this
# translation unit out of LTO so its instructions cannot enter baseline code.
# Visual Studio's -A sets the compiler target independently of the host.
set(LIVEWDF_ARCH "${CMAKE_CXX_COMPILER_ARCHITECTURE_ID}")
if(NOT LIVEWDF_ARCH)
    set(LIVEWDF_ARCH "${CMAKE_SYSTEM_PROCESSOR}")
endif()
string(TOLOWER "${LIVEWDF_ARCH}" LIVEWDF_ARCH)
set(avx2_source src/wdf/RuntimeKernelsAvx2.cpp)
if(APPLE AND CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    # The compiler may be building the x86_64 slice of a universal binary.
    set(livewdf_avx2_kernels ON)
    set_source_files_properties(${avx2_source} PROPERTIES
        COMPILE_OPTIONS "-Xarch_x86_64;-mavx2;-Xarch_x86_64;-mfma;-fno-lto")
elseif(LIVEWDF_ARCH MATCHES "^(x86_64|x64|x86|amd64|i[3-6]86)$")
    if(MSVC)
        set(livewdf_avx2_kernels ON)
        set_source_files_properties(${avx2_source} PROPERTIES COMPILE_OPTIONS "/arch:AVX2;/GL-")
    elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        set(livewdf_avx2_kernels ON)
        set_source_files_properties(${avx2_source} PROPERTIES COMPILE_OPTIONS "-mavx2;-mfma;-fno-lto")
    endif()
endif()
if(livewdf_avx2_kernels)
    target_compile_definitions(livewdf PRIVATE LIVEWDF_BUILD_AVX2)
endif()

# --- Symbol artwork -----------------------------------------------------------
# The parts' shapes live as SVG files and are embedded into the binary, exactly as
# Celine does it -- so redrawing a resistor is editing a file, not a C++ edit,
# which is the whole point of porting the loader. Defined here, above both the
# tests and the editor, because both link it: the editor draws with it, the editor
# tests walk its type list to catch a missing file.
#
# JUCE has to be added first: `juce_add_binary_data` is a JUCE CMake function, so
# it is not defined until the JUCE subdirectory has been processed.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/modules/JUCE/CMakeLists.txt")
    add_subdirectory(modules/JUCE EXCLUDE_FROM_ALL)
endif()

# The glob is CONFIGURE_DEPENDS: dropping a new file in comes back on the next
# build without re-running CMake by hand. It is recursive because the
# transistor symbols live in `elements/transistors/`; a non-recursive glob
# silently skipped them, which is exactly the "BJT is missing" symptom.
file(GLOB_RECURSE LIVEWDF_ELEMENT_ASSETS CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/editor/assets/elements/*.svg"
    "${CMAKE_CURRENT_SOURCE_DIR}/editor/assets/devices/*.png"
    "${CMAKE_CURRENT_SOURCE_DIR}/schematics/device-looks.json")

if(LIVEWDF_ELEMENT_ASSETS AND COMMAND juce_add_binary_data)
    juce_add_binary_data(LiveWDF_EditorArtwork
        SOURCES ${LIVEWDF_ELEMENT_ASSETS}
        NAMESPACE ArtworkData
    )
endif()

# The editor's typeface. Jura, bundled rather than asked for by name: the
# editor cannot assume anything about the machine it runs on, and
# `juce::Font("Jura", ...)` on a machine without it silently falls back to the
# platform sans -- which looks like a layout bug rather than a missing font,
# because every label is suddenly a different width.
#
# Jura is under the SIL Open Font License 1.1, whose text is bundled alongside it
# in `editor/assets/fonts/`.
file(GLOB LIVEWDF_FONT_ASSETS CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/editor/assets/fonts/*.ttf")

if(LIVEWDF_FONT_ASSETS AND COMMAND juce_add_binary_data)
    # `HEADER_NAME` because every binary-data target generates a header called
    # `BinaryData.h`, and two of them on one include path means the compiler
    # picks whichever it likes -- silently, and the symptom is a namespace that
    # is not there.
    juce_add_binary_data(LiveWDF_EditorFonts
        SOURCES ${LIVEWDF_FONT_ASSETS}
        NAMESPACE FontData
        HEADER_NAME FontData.h
    )
endif()

# The factory circuits shipped with the editor and plugin. They live as real
# files in `schematics/` so they can be edited and reviewed in the repository,
# but an installed binary cannot see the checkout. Pack the folder into one
# archive, embed that archive, and let the shared factory helper unpack it into
# the user's Documents folder on first run (or when the factory contents
# change). A zip keeps the `amps/` and `pedals_fx/` paths; individual binary
# resources would flatten them and need a second manifest.
file(GLOB_RECURSE LIVEWDF_FACTORY_SCHEMATICS CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/schematics/*.livewdf"
    "${CMAKE_CURRENT_SOURCE_DIR}/schematics/device-looks.json"
    "${CMAKE_CURRENT_SOURCE_DIR}/schematics/power-profiles/*.json"
    "${CMAKE_CURRENT_SOURCE_DIR}/schematics/power-profiles-next/*"
    "${CMAKE_CURRENT_SOURCE_DIR}/schematics/rigs/*.rig"
    "${CMAKE_CURRENT_SOURCE_DIR}/schematics/synths/*.rig")
list(SORT LIVEWDF_FACTORY_SCHEMATICS)

if(LIVEWDF_FACTORY_SCHEMATICS AND COMMAND juce_add_binary_data)
    set(factory_visibility "${CMAKE_CURRENT_SOURCE_DIR}/schematics/.factory-hidden")
    list(APPEND LIVEWDF_FACTORY_SCHEMATICS "${factory_visibility}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${LIVEWDF_FACTORY_SCHEMATICS})

    # Hash the source paths and bytes, not the generated zip: the archive's
    # timestamps may change when it is rebuilt, while the circuits a user sees
    # have not. The hash is the version marker the runtime compares.
    set(LIVEWDF_FACTORY_SCHEMATICS_HASH "")
    foreach(schematic IN LISTS LIVEWDF_FACTORY_SCHEMATICS)
        file(SHA256 "${schematic}" schematic_hash)
        file(RELATIVE_PATH schematic_relative
            "${CMAKE_CURRENT_SOURCE_DIR}/schematics" "${schematic}")
        string(APPEND LIVEWDF_FACTORY_SCHEMATICS_HASH
            "${schematic_relative}:${schematic_hash}\n")
    endforeach()
    string(SHA256 LIVEWDF_FACTORY_SCHEMATICS_VERSION
        "${LIVEWDF_FACTORY_SCHEMATICS_HASH}")

    set(LIVEWDF_FACTORY_SCHEMATICS_ZIP
        "${CMAKE_CURRENT_BINARY_DIR}/LiveWDF_FactorySchematics.zip")
    set(factory_files -- .)
    if(ANDROID OR IOS)
        # NAM captures play on desktop only.
        file(GLOB_RECURSE factory_all RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/schematics" "${CMAKE_CURRENT_SOURCE_DIR}/schematics/*")
        list(REMOVE_ITEM factory_all "pedals_fx/NAM Capture (DSP).livewdf")
        list(JOIN factory_all "\n" factory_all)
        file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/LiveWDF_FactoryFiles.txt" "${factory_all}\n")
        set(factory_files "--files-from=${CMAKE_CURRENT_BINARY_DIR}/LiveWDF_FactoryFiles.txt")
    endif()
    add_custom_command(
        OUTPUT "${LIVEWDF_FACTORY_SCHEMATICS_ZIP}"
        COMMAND "${CMAKE_COMMAND}" -E tar cf
            "${LIVEWDF_FACTORY_SCHEMATICS_ZIP}" --format=zip ${factory_files}
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/schematics"
        DEPENDS ${LIVEWDF_FACTORY_SCHEMATICS}
        COMMENT "Packing factory schematics"
        VERBATIM
    )
    add_custom_target(LiveWDF_FactorySchematicsZip
        DEPENDS "${LIVEWDF_FACTORY_SCHEMATICS_ZIP}")

    juce_add_binary_data(LiveWDF_FactorySchematics
        SOURCES "${LIVEWDF_FACTORY_SCHEMATICS_ZIP}"
        NAMESPACE FactoryData
        HEADER_NAME FactoryData.h
    )
    add_dependencies(LiveWDF_FactorySchematics LiveWDF_FactorySchematicsZip)
endif()

# --- Tests --------------------------------------------------------------------
add_executable(livewdf_codegen tools/codegen/main.cpp)
target_link_libraries(livewdf_codegen PRIVATE livewdf livewdf_options)

if(LIVEWDF_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# --- Shared Schematic GUI / Standalone Editor ---------------------------------
# The drawing surface for .livewdf circuits owns the schematic GUI: the model,
# the canvas and the look. The plugin embeds that canvas read-only, so a file
# renders identically in both windows.
#
# `LiveWDF_EditorCore` is shared, so the editor subdirectory is added whenever
# either target is enabled. The editor app itself is guarded by
# `LIVEWDF_BUILD_EDITOR` inside editor/CMakeLists.txt.
option(LIVEWDF_BUILD_EDITOR "Build LiveWDF Standalone Editor" ON)
option(LIVEWDF_BUILD_PLUGIN "Build LiveWDF Audio Plugin" ON)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/modules/JUCE/CMakeLists.txt"
   AND (LIVEWDF_BUILD_EDITOR OR LIVEWDF_BUILD_PLUGIN))
    add_subdirectory(editor)

    # The editor tests link `LiveWDF_EditorCore`, so they are added after the
    # editor target that defines it. They still hang off the tests option.
    if(LIVEWDF_BUILD_TESTS)
        add_subdirectory(tests/editor)
    endif()
endif()

# --- Audio Plugin (VST3 / Standalone) -----------------------------------------
# The plugin plays a circuit; its schematic view is the editor's canvas from
# `LiveWDF_EditorCore`, linked read-only.
if(LIVEWDF_BUILD_PLUGIN AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/modules/JUCE/CMakeLists.txt")
    add_subdirectory(plugin)
endif()

# --- Visual verification harness ----------------------------------------------
# Renders Celine's editor and ours to PNG, so the appearance of the drawing can
# be checked by looking at it rather than by trusting a green build. Off by
# default: it is a development tool, not part of the product, and it compiles
# Celine's sources when they are present. See docs/FINDINGS_CELINE_EDITOR.md.
option(LIVEWDF_BUILD_RENDER "Build the PNG render harness" OFF)
if(LIVEWDF_BUILD_RENDER AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/modules/JUCE/CMakeLists.txt")
    add_subdirectory(tools/render)
endif()

if(LIVEWDF_BUILD_GP50)
    add_subdirectory(firmware/gp50)
endif()

cmake_minimum_required(VERSION 3.22)

option(LIVEWDF_VST3_MANIFEST "Write the VST3 moduleinfo.json, which loads the built plugin and so needs a native build" ON)

# ==============================================================================
# LiveWDF Audio Plugin Target (VST3 & Standalone)
# ==============================================================================

if(ANDROID)
    # Gradle supplies the Android app bundle. The library exposes JUCE's app
    # entry point and shares the processor and editor with the desktop plugin.
    juce_add_gui_app(LiveWDF_Plugin PRODUCT_NAME "LiveWDF" BUNDLE_ID "com.yahia.livewdf")
    set_target_properties(LiveWDF_Plugin PROPERTIES OUTPUT_NAME juce_jni)
    set(android_standalone ../android/native/AndroidStandalone.cpp)
    target_sources(LiveWDF_Plugin PRIVATE "${android_standalone}")
    set_property(SOURCE "${android_standalone}" PROPERTY COMPILE_DEFINITIONS
        JUCE_CORE_INCLUDE_JNI_HELPERS=1 LIVEWDF_VERSION_STRING="${PROJECT_VERSION}")

    option(LIVEWDF_ENABLE_ANDROID_USB "Build the direct Android USB audio backend" ON)
    set(LIVEWDF_ANDROID_USB_SOURCE_DIR "" CACHE PATH "Local checkout of the direct Android USB audio driver")
    if(LIVEWDF_ENABLE_ANDROID_USB)
        if(LIVEWDF_ANDROID_USB_SOURCE_DIR)
            add_subdirectory("${LIVEWDF_ANDROID_USB_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/android-usb")
        else()
            include(FetchContent)
            FetchContent_Declare(android_usb_audio_source
                GIT_REPOSITORY https://github.com/jopdorp/android-usb-audio.git
                GIT_TAG c1d2cab539382ebcc060b7a17331758ee381756f)
            FetchContent_MakeAvailable(android_usb_audio_source)
        endif()
        target_link_libraries(LiveWDF_Plugin PRIVATE android_usb_audio)
        set_property(SOURCE "${android_standalone}" APPEND PROPERTY COMPILE_DEFINITIONS LIVEWDF_ANDROID_USB=1)
    endif()
    set(livewdf_plugins LiveWDF_Plugin)
    target_compile_definitions(LiveWDF_Plugin PRIVATE LIVEWDF_RIG=1)
else()
    # The same code ships twice: LiveWDF plays one circuit, LiveWDF Rig plays the whole chain.
    set(plugin_options
        COMPANY_NAME "Yahia Kemari"
        PLUGIN_MANUFACTURER_CODE "LWDF"
        FORMATS VST3 Standalone
        IS_SYNTH FALSE
        NEEDS_MIDI_INPUT FALSE
        NEEDS_MIDI_OUTPUT FALSE
        IS_MIDI_EFFECT FALSE
        EDITOR_WANTS_KEYBOARD_FOCUS TRUE
        COPY_PLUGIN_AFTER_BUILD FALSE
        VST3_AUTO_MANIFEST ${LIVEWDF_VST3_MANIFEST})
    juce_add_plugin(LiveWDF_Plugin ${plugin_options}
        BUNDLE_ID "com.yahia.livewdf" PLUGIN_CODE "LWDF" PRODUCT_NAME "LiveWDF")
    juce_add_plugin(LiveWDF_Rig ${plugin_options}
        BUNDLE_ID "com.yahia.livewdf.rig" PLUGIN_CODE "LWDR" PRODUCT_NAME "LiveWDF Rig")
    target_compile_definitions(LiveWDF_Rig PRIVATE LIVEWDF_RIG=1)
    # LiveWDF Synth plays instruments from MIDI, as Surge XT and Surge XT Effects ship two entries from one codebase.
    juce_add_plugin(LiveWDF_Synth ${plugin_options} IS_SYNTH TRUE NEEDS_MIDI_INPUT TRUE
        BUNDLE_ID "com.yahia.livewdf.synth" PLUGIN_CODE "LWDS" PRODUCT_NAME "LiveWDF Synth")
    target_compile_definitions(LiveWDF_Synth PRIVATE LIVEWDF_SYNTH=1)
    set(livewdf_plugins LiveWDF_Plugin LiveWDF_Rig LiveWDF_Synth)
endif()

file(GLOB factory_impulse_files CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/assets/ir/cabinet/*.wav"
    "${CMAKE_CURRENT_SOURCE_DIR}/assets/ir/reverb/*.flac"
    "${CMAKE_CURRENT_SOURCE_DIR}/assets/ir/reverb/*.md"
    "${CMAKE_CURRENT_SOURCE_DIR}/assets/training/*.flac"
    "${CMAKE_CURRENT_SOURCE_DIR}/assets/training/*.txt")
juce_add_binary_data(LiveWDF_FactoryImpulseData
    HEADER_NAME FactoryImpulseData.h
    NAMESPACE FactoryImpulseData
    SOURCES ${factory_impulse_files})

# NAM captures in a slot, desktop only for now: the official core, TONE3000's A2 engine and the NAM plugin's resampler.
if(NOT ANDROID AND NOT IOS)
    set(nam_core "${CMAKE_SOURCE_DIR}/modules/NeuralAmpModelerCore")
    set(nam_a2 "${CMAKE_SOURCE_DIR}/modules/nam-a2-engine")
    file(GLOB_RECURSE nam_sources CONFIGURE_DEPENDS "${nam_core}/NAM/*.cpp")
    add_library(livewdf_nam STATIC source/NamPlayer.cpp ${nam_sources} "${nam_a2}/adapters/nam-core/a2_engine_dsp.cpp"
        "${nam_a2}/engines/simd/a2lite/nam_a2lite.c" "${nam_a2}/engines/simd/a2full/nam_a2full.c")
    target_include_directories(livewdf_nam PUBLIC source)
    target_include_directories(livewdf_nam SYSTEM PUBLIC "${nam_core}" "${nam_core}/Dependencies/nlohmann"
        "${CMAKE_SOURCE_DIR}/modules/eigen" PRIVATE "${CMAKE_SOURCE_DIR}/modules/AudioDSPTools" "${nam_a2}/adapters/nam-core"
        "${nam_a2}/engines/simd/a2lite" "${nam_a2}/engines/simd/a2full")
    target_compile_definitions(livewdf_nam PUBLIC NAM_SAMPLE_FLOAT NAM_ENABLE_A2_FAST EIGEN_MPL2_ONLY
        PRIVATE $<$<PLATFORM_ID:Windows>:NOMINMAX> $<$<PLATFORM_ID:Windows>:WIN32_LEAN_AND_MEAN>)
    # The resampler's WDL refuses to build where char is unsigned, as on ARM Linux.
    target_compile_options(livewdf_nam PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-fsigned-char>)
    # Core's parser registry is an inline function's static, which ELF shares between every library that exports it:
    # the second plugin loaded in a host registered its parsers again and threw while it loaded.
    set_target_properties(livewdf_nam PROPERTIES POSITION_INDEPENDENT_CODE ON C_VISIBILITY_PRESET hidden CXX_VISIBILITY_PRESET hidden
        VISIBILITY_INLINES_HIDDEN ON)
endif()

foreach(plugin IN LISTS livewdf_plugins)
    target_sources(${plugin} PRIVATE
        source/PluginProcessor.cpp
        source/PluginProcessorProcess.cpp
        source/PluginProcessor.h
        source/ChainView.cpp
        source/ChainView.h
        source/Calibration.cpp
        source/Calibration.h
        source/BbdLite.cpp
        source/BbdLite.h
        source/DynamicsLight.cpp
        source/DynamicsLight.h
        source/ModulationLite.cpp
        source/ModulationLite.h
        source/SuperSimplePowerAmp.cpp
        source/SuperSimplePowerAmp.h
        source/TremoloLite.cpp
        source/TremoloLite.h
        source/VoiceLite.cpp
        source/VoicePool.cpp
        source/LiteAdapt.cpp
        source/LiteAdapt.h
        source/LiteFit.cpp
        source/LiteFit.h
        source/LiteFitCore.cpp
        source/LiteFitCore.h
        source/LiteFitDelay.cpp
        source/LitePool.cpp
        source/LiteFitDynamics.cpp
        source/LiteFitModulation.cpp
        source/LiteFitVoice.cpp
        source/LitePool.h
        source/SectionModel.h
        source/FittedRate.h
        source/EqLight.cpp
        source/EqNetwork.cpp
        source/EqLight.h
        source/FollowedCurve.h
        source/KnobWatch.h
        source/HostDisplay.cpp
        source/HostDisplay.h
        source/OutputEffects.cpp
        source/OutputEffects.h
        source/CabShape.cpp
        source/CabShape.h
        source/SplitReverb.cpp
        source/SplitReverb.h
        source/RealtimeHint.cpp
        source/RealtimeHint.h
        source/RigPresets.cpp
        source/RigPresets.h
        source/CircuitView.cpp
        source/CircuitView.h
        source/StandaloneInput.cpp
        source/StandaloneInput.h
        source/PluginEditor.cpp
        source/PluginEditor.h
        gui/VintageKnob.cpp
        gui/VintageKnob.h
        gui/DualOscilloscope.cpp
        gui/DualOscilloscope.h
        gui/Tuner.cpp
        gui/Tuner.h
    )
    if(NOT MSVC)
        # fused multiply-adds follow the compiler's inlining: an unrelated edit moved the fit's last bits, and its Lite to another shape
        set_source_files_properties(source/LiteFitLanes.cpp PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")
        target_sources(${plugin} PRIVATE source/LiteFitLanes.cpp)
        target_compile_definitions(${plugin} PRIVATE LIVEWDF_LITE_LANES $<$<BOOL:${livewdf_avx2_kernels}>:LIVEWDF_BUILD_AVX2>)
    endif()

    target_compile_definitions(${plugin} PRIVATE
        JUCE_WEB_BROWSER=0
        JUCE_USE_CURL=0
        JUCE_VST3_CAN_REPLACE_VST2=0
        $<$<PLATFORM_ID:Linux>:JUCE_JACK=1>
    )

    target_include_directories(${plugin} PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}"
        "${CMAKE_CURRENT_SOURCE_DIR}/source"
        "${CMAKE_CURRENT_SOURCE_DIR}/gui"
        "${CMAKE_CURRENT_SOURCE_DIR}/../src"
    )

    # The schematic is not a plugin-specific drawing: it is the editor's canvas,
    # linked in read-only. That is what keeps a file looking the same in both
    # windows, and it removes the second renderer that used to drift.
    target_link_libraries(${plugin} PRIVATE
        LiveWDF_EditorCore
        LiveWDF_FactoryImpulseData
        livewdf
        livewdf_options
        juce::juce_audio_processors
        juce::juce_audio_utils
        juce::juce_cryptography
        juce::juce_dsp
        juce::juce_gui_basics
        juce::juce_gui_extra
    )
    if(TARGET livewdf_nam)
        target_link_libraries(${plugin} PRIVATE livewdf_nam)
        target_compile_definitions(${plugin} PRIVATE LIVEWDF_NAM=1)
    endif()
endforeach()

if(ANDROID)
    return()
endif()

if(LIVEWDF_BUILD_TESTS)
    add_executable(livewdf_block_worker_test tests/test_block_worker.cpp source/RealtimeHint.cpp)
    target_compile_definitions(livewdf_block_worker_test PRIVATE JUCE_USE_CURL=0)
    target_link_libraries(livewdf_block_worker_test PRIVATE livewdf_options juce::juce_audio_basics)
    add_test(NAME livewdf_block_worker COMMAND livewdf_block_worker_test)

    if(WIN32)
        foreach(target LiveWDF_Rig_Standalone LiveWDF_Rig_VST3)
            add_test(NAME livewdf_windows_imports_${target} COMMAND ${CMAKE_COMMAND} "-DBINARY=$<TARGET_FILE:${target}>"
                -P "${CMAKE_SOURCE_DIR}/tests/windows_imports.cmake")
        endforeach()
    endif()

    if(TARGET livewdf_nam)
        add_executable(livewdf_nam_player_test tests/test_nam_player.cpp)
        target_link_libraries(livewdf_nam_player_test PRIVATE livewdf_nam)
        # A capture nested past any stack is refused before anything recurses, so the test runs in a small one.
        if(UNIX)
            add_test(NAME livewdf_nam_player COMMAND sh -c "ulimit -s 512 && exec \"$0\"" $<TARGET_FILE:livewdf_nam_player_test>)
        else()
            add_test(NAME livewdf_nam_player COMMAND livewdf_nam_player_test)
        endif()
    endif()

    add_executable(livewdf_lite_plan_test tests/test_lite_plan.cpp)
    add_test(NAME livewdf_lite_plan COMMAND livewdf_lite_plan_test)

    add_executable(livewdf_lite_files_test tests/test_lite_files.cpp)
    target_compile_definitions(livewdf_lite_files_test PRIVATE JUCE_USE_CURL=0 SCHEMATICS="${CMAKE_CURRENT_SOURCE_DIR}/../schematics")
    target_link_libraries(livewdf_lite_files_test PRIVATE livewdf_options juce::juce_core)
    add_test(NAME livewdf_lite_files COMMAND livewdf_lite_files_test)

    add_executable(livewdf_voice_lite_test tests/test_voice_lite.cpp source/VoiceLite.cpp)
    target_include_directories(livewdf_voice_lite_test PRIVATE ${CMAKE_SOURCE_DIR}/src)
    target_link_libraries(livewdf_voice_lite_test PRIVATE livewdf_options)
    add_test(NAME livewdf_voice_lite COMMAND livewdf_voice_lite_test
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/power-profiles/tr-808-bass-drum-lite.json"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/power-profiles/roland-tb-303-lite.json"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/power-profiles/korg-ms-20-lite.json"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/power-profiles/roland-sh-101-lite.json"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/power-profiles/mono-voice-lite.json"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/power-profiles/roland-juno-60-lite.json")

    add_executable(livewdf_split_reverb_test tests/test_split_reverb.cpp source/SplitReverb.cpp)
    target_compile_definitions(livewdf_split_reverb_test PRIVATE JUCE_USE_CURL=0)
    target_link_libraries(livewdf_split_reverb_test PRIVATE livewdf_options juce::juce_dsp)
    add_test(NAME livewdf_split_reverb COMMAND livewdf_split_reverb_test)

    add_executable(livewdf_cab_shape_test tests/test_cab_shape.cpp source/CabShape.cpp)
    target_compile_definitions(livewdf_cab_shape_test PRIVATE JUCE_USE_CURL=0
        CAB_IR="${CMAKE_CURRENT_SOURCE_DIR}/assets/ir/cabinet/air-twin-oxford-sm57.wav")
    target_link_libraries(livewdf_cab_shape_test PRIVATE livewdf_options juce::juce_dsp juce::juce_audio_formats)
    add_test(NAME livewdf_cab_shape COMMAND livewdf_cab_shape_test)

    add_executable(livewdf_lite_fit_test tests/test_lite_fit.cpp source/LiteFit.cpp source/LiteFitCore.cpp)
    target_compile_definitions(livewdf_lite_fit_test PRIVATE JUCE_USE_CURL=0)
    target_include_directories(livewdf_lite_fit_test PRIVATE ${CMAKE_SOURCE_DIR}/src)
    target_link_libraries(livewdf_lite_fit_test PRIVATE livewdf_options juce::juce_dsp)
    add_test(NAME livewdf_lite_fit COMMAND livewdf_lite_fit_test)

    # A manual check, not a test: most iconic rigs do not fit the low-end budget it prints against.
    add_executable(livewdf_rig_presets_check tests/check_rig_presets.cpp)
    target_include_directories(livewdf_rig_presets_check PRIVATE source)
    target_compile_definitions(livewdf_rig_presets_check PRIVATE JUCE_USE_CURL=0)
    target_link_libraries(livewdf_rig_presets_check PRIVATE livewdf_options juce::juce_core)
endif()

# Manual instrument and ctest host, not part of the default build: times the
# real processor's processBlock() over a WAV, renders and fits Lites, and runs
# the plugin checks. Build target `LiveWDF_PluginBench`, run it from the repository root.
juce_add_console_app(LiveWDF_PluginBench PRODUCT_NAME "LiveWDF Plugin Bench")
target_sources(LiveWDF_PluginBench PRIVATE bench/main.cpp bench/Bench.cpp bench/timing.cpp bench/fit.cpp bench/engine.cpp bench/checks.cpp bench/ui.cpp)
target_include_directories(LiveWDF_PluginBench PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/source"
    "${CMAKE_CURRENT_SOURCE_DIR}/gui"
    "${CMAKE_CURRENT_SOURCE_DIR}/../editor"
    "${CMAKE_CURRENT_SOURCE_DIR}/../editor/gui"
    "${CMAKE_CURRENT_SOURCE_DIR}/../editor/source"
    "${CMAKE_CURRENT_SOURCE_DIR}/../src"
)
target_compile_definitions(LiveWDF_PluginBench PRIVATE
    LIVEWDF_RIG=1
    $<$<TARGET_EXISTS:livewdf_nam>:LIVEWDF_NAM=1>
    JUCE_WEB_BROWSER=0
    JUCE_USE_CURL=0
)
target_link_libraries(LiveWDF_PluginBench PRIVATE
    LiveWDF_Rig
    livewdf_options
    juce::juce_audio_processors
    juce::juce_audio_utils
    juce::juce_dsp
    juce::juce_gui_basics
    juce::juce_gui_extra
)

if(LIVEWDF_BUILD_TESTS)
    # The rig is a compile-time choice, so what must hold in the single-device plugin runs in a bench built as that one.
    juce_add_console_app(livewdf_device_bench PRODUCT_NAME "livewdf_device_bench")
    target_sources(livewdf_device_bench PRIVATE bench/main.cpp bench/Bench.cpp bench/timing.cpp bench/fit.cpp bench/engine.cpp bench/checks.cpp bench/ui.cpp)
    target_include_directories(livewdf_device_bench PRIVATE $<TARGET_PROPERTY:LiveWDF_PluginBench,INCLUDE_DIRECTORIES>)
    target_compile_definitions(livewdf_device_bench PRIVATE $<$<TARGET_EXISTS:livewdf_nam>:LIVEWDF_NAM=1> JUCE_WEB_BROWSER=0 JUCE_USE_CURL=0)
    target_link_libraries(livewdf_device_bench PRIVATE LiveWDF_Plugin livewdf_options
        juce::juce_audio_processors juce::juce_audio_utils juce::juce_dsp juce::juce_gui_basics juce::juce_gui_extra)
    add_dependencies(LiveWDF_PluginBench livewdf_device_bench)

    add_test(NAME livewdf_output_effects_state COMMAND LiveWDF_PluginBench --check-output-effects-state)
    add_test(NAME livewdf_output_effect_controls COMMAND LiveWDF_PluginBench --check-output-effect-controls)
    add_test(NAME livewdf_reverb_first_use COMMAND LiveWDF_PluginBench --check-reverb-first-use)
    set_tests_properties(livewdf_reverb_first_use PROPERTIES ENVIRONMENT "LIVEWDF_NO_HELPERS=1")
    add_test(NAME livewdf_factory_output_irs COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Orange Rockerverb 50w.livewdf"
        --check-factory-output-irs)
    if(TARGET livewdf_nam)
        add_test(NAME livewdf_nam_rig COMMAND LiveWDF_PluginBench
            "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/NAM Capture (DSP).livewdf" --check-nam-rig)
    endif()
    add_test(NAME livewdf_quick_rig_knobs COMMAND LiveWDF_PluginBench "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/rigs/Santana.rig" --check-quick-rig-knobs)
    add_test(NAME livewdf_two_drives COMMAND LiveWDF_PluginBench --check-two-drives "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx")
    add_test(NAME livewdf_empty_start COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf" --check-empty-start)
    add_test(NAME livewdf_echo_after_prepare COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Tape Echo (DSP).livewdf" --check-echo-after-prepare)
    add_test(NAME livewdf_move_across_amp COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Roland JC-120.livewdf" --check-move-across-amp)
    add_test(NAME livewdf_power_amp COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Fender Tweed Champ 5F1.livewdf"
        --check-power-amp)
    add_test(NAME livewdf_amp_cuts COMMAND LiveWDF_PluginBench --check-amp-cuts "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps"
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_power_amp_profile COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf"
        --check-power-amp)
    add_test(NAME livewdf_preamp_profile_switch COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Roland JC-120.livewdf" --check-power-amp)
    add_test(NAME livewdf_lite_replan COMMAND LiveWDF_PluginBench "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf"
        --check-lite-replan "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf")
    add_test(NAME livewdf_auto_full COMMAND LiveWDF_PluginBench "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf"
        --check-auto-full "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss CE-2 Chorus.livewdf")
    add_test(NAME livewdf_lite_chain_cut COMMAND LiveWDF_PluginBench "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf"
        --check-lite-chain-cut "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss NS-2 Noise Suppressor.livewdf"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/Teletronix-LA-2A.livewdf" "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/MXR Phase 90 Script.livewdf")
    add_test(NAME livewdf_lite_chain_cut_chorus COMMAND LiveWDF_PluginBench "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf"
        --check-lite-chain-cut "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss NS-2 Noise Suppressor.livewdf"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/Teletronix-LA-2A.livewdf" "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/EHX Small Clone MN3007.livewdf")
    set_tests_properties(livewdf_lite_chain_cut livewdf_lite_chain_cut_chorus PROPERTIES ENVIRONMENT "LIVEWDF_BLOCK_DEADLINE=off;LIVEWDF_PLAN_SCREEN=first")
    add_test(NAME livewdf_device_lite COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/MXR Micro Amp.livewdf" --check-device-lite)
    add_test(NAME livewdf_lite_rate COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss BD-2 Blues Driver.livewdf" --check-lite-rate)
    add_test(NAME livewdf_device_fallback COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss BD-2 Blues Driver.livewdf" --check-device-fallback
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_device_fallback_accurate COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss BD-2 Blues Driver.livewdf" --check-device-fallback
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav" --accurate)
    add_test(NAME livewdf_card_oversampling COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/preamps/API 312 Preamp VP312 Rev A.livewdf" --check-card-oversampling
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_lite_latency COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf" --check-lite-latency
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_bbd_standin_fallback COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/MXR Carbon Copy Analog Delay.livewdf" --check-device-fallback
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_bbd_standin_stereo_fallback COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/MXR Carbon Copy Analog Delay.livewdf" --check-device-fallback
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav" --stereo)
    add_test(NAME livewdf_modulation_standin_fallback COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/MXR Phase 90 Script.livewdf" --check-device-fallback
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_preamp_before_power_lite_fallback COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Mesa Boogie Mark IIC+.livewdf" --check-device-fallback
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav" --power-lite)
    add_test(NAME livewdf_power_after_preamp_lite_fallback COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Mesa Boogie Mark IIC+.livewdf" --check-device-fallback
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav" --preamp-lite)
    add_test(NAME livewdf_standby_switch COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Mesa Boogie Mark IIC+.livewdf" --check-device-fallback
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_unsplit_amp_fallback COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Fender Deluxe Reverb AB763.livewdf" --check-device-fallback
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_held_lite_stage COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf" --check-held-lite-stage
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf" "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    set_tests_properties(livewdf_held_lite_stage PROPERTIES SKIP_RETURN_CODE 77)
    add_test(NAME livewdf_held_full_stage COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf" --check-held-full-stage
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf" "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    set_tests_properties(livewdf_held_full_stage PROPERTIES SKIP_RETURN_CODE 77)
    add_test(NAME livewdf_no_helpers COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf" --check-no-helpers
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf" "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    set_tests_properties(livewdf_no_helpers PROPERTIES ENVIRONMENT LIVEWDF_NO_HELPERS=1)
    add_test(NAME livewdf_pool_keeps_audio_cpu COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf" --check-pool-keeps-audio-cpu)
    set_tests_properties(livewdf_pool_keeps_audio_cpu PROPERTIES SKIP_RETURN_CODE 77)
    add_test(NAME livewdf_split_amp_to_lite COMMAND LiveWDF_PluginBench "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Mesa Boogie Mark IIC+.livewdf"
        --check-split-amp-to-lite "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf")
    set_tests_properties(livewdf_split_amp_to_lite PROPERTIES SKIP_RETURN_CODE 77)
    add_test(NAME livewdf_auto_try_in_time COMMAND LiveWDF_PluginBench "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Mesa Boogie Mark IIC+.livewdf"
        --check-auto-try-in-time "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_preview_after_inactive_knob COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/ENGL E530.livewdf" --live-preview --no-power-profile --set pot_1 0
        --wav "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_lite_no_adapt COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf" --check-lite-no-adapt
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav" "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf")
    add_test(NAME livewdf_factory_rigs_load COMMAND LiveWDF_PluginBench
        --check-rigs-load-on-phone-stack "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/rigs")
    add_test(NAME livewdf_eq_lite_clip COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/Maag EQ4-500 Parallel Circuit Model.livewdf" --check-eq-lite-clip)
    add_test(NAME livewdf_eq_lite_restored COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss PQ-4 Parametric EQ.livewdf" --check-eq-lite-restored)
    add_test(NAME livewdf_linked_lite_alone COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/SSL-4000-G-Bus-Compressor.livewdf" --check-linked-lite-alone)
    add_test(NAME livewdf_older_factory_path COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf" --check-older-factory-path)
    add_test(NAME livewdf_eq_lite_follows COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/SSL 4000 E 82E242 Black EQ.livewdf" --check-eq-lite-follows)
    foreach(eq IN ITEMS "SSL 4000 E 82E242 Black EQ" "Maag EQ4-500 Parallel Circuit Model" "API 560 Graphic EQ Gyrator Model"
            "Neve 1081 Gold Label Equalizer" "Pultec EQP-1A Program Equalizer" "Helios Type 69 Musicland EQ")
        add_test(NAME "livewdf_eq_sweep_${eq}" COMMAND LiveWDF_PluginBench
            "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/${eq}.livewdf" --check-eq-sweep)
    endforeach()
    add_test(NAME livewdf_eq_network COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/SSL 4000 E 82E242 Black EQ.livewdf" --check-eq-network)
    add_test(NAME livewdf_export_knob_stop COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/SSL 4000 E 82E242 Black EQ.livewdf" --check-export-knob-stop)
    add_test(NAME livewdf_eq_lite_many_sections COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/Neve 1081 Gold Label Equalizer.livewdf" --check-eq-lite-many-sections)
    add_test(NAME livewdf_eq_curve COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/Maag EQ4-500 Parallel Circuit Model.livewdf" --check-eq-curve "Air Gain" .8 "160 Hz Gain" .3)
    add_test(NAME livewdf_eq_lite_failed_move COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/Trident A-Range 1038 Four-Band EQ ED3001.livewdf" --check-eq-lite-failed-move)
    add_test(NAME livewdf_modulation_lite COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/EHX Small Stone Issue J.livewdf" --check-modulation-lite)
    add_test(NAME livewdf_lite_switch_moves COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/EHX Small Stone Issue J.livewdf" --check-lite-switch-moves)
    add_test(NAME livewdf_full_ready COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf" --check-full-ready)
    add_test(NAME livewdf_plays_with_editor COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf" --check-plays-with-editor)
    add_test(NAME livewdf_offline_plays_full COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf" --check-offline-full
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf" "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/EHX Small Stone Issue J.livewdf")
    add_test(NAME livewdf_offline_plays_full_device COMMAND livewdf_device_bench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf" --check-offline-full
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf" "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/Mono Voice.livewdf")
    add_test(NAME livewdf_removal COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/Neve 1081 Gold Label Equalizer.livewdf" --check-removal)
    add_test(NAME livewdf_parameter_order COMMAND LiveWDF_PluginBench "${CMAKE_CURRENT_SOURCE_DIR}/bench/parameter-order.txt" --check-parameter-order)
    add_test(NAME livewdf_switch_parameters COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/preamps/Neve 1073 Line Preamp EH10023.livewdf" --check-switch-parameters)
    add_test(NAME livewdf_slot_switch_move_full COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/preamps/MCI JH-400B Mic Preamp 43E241.livewdf" --check-slot-switch-move "Mic pad" 1 0)
    add_test(NAME livewdf_slot_switch_move_lite COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/SSL-4000-G-Bus-Compressor.livewdf" --check-slot-switch-move "Compressor In / Out" 1 2)
    add_test(NAME livewdf_slot_switch_move_eq COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/API 550A Proportional-Q Circuit Model.livewdf" --check-slot-switch-move "Low Gain" 5 2)
    add_test(NAME livewdf_amp_place_switch_move COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/SSL-4000-G-Bus-Compressor.livewdf" --check-slot-switch-move "Compressor In / Out" 1 2 amp)
    add_test(NAME livewdf_throw_cover COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/preamps/Neve 1073 Line Preamp EH10023.livewdf" --check-throw-cover)
    add_test(NAME livewdf_late_cause COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/preamps/Neve 1073 Line Preamp EH10023.livewdf" --check-late-cause)
    foreach(synth "Roland Juno-60" "Roland Juno-106")
        add_test(NAME "livewdf_voice_switches ${synth}" COMMAND LiveWDF_PluginBench
            "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/${synth}.livewdf" --check-voice-switches)
    endforeach()
    add_test(NAME livewdf_slot_quality COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/SSL 4000 E 82E242 Black EQ.livewdf" --check-slot-quality)
    add_test(NAME livewdf_lite_fitted_switch COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Mesa Boogie Triple Rectifier.livewdf" --check-lite-fitted-switch)
    add_test(NAME livewdf_unit_lite_kept COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/MXR Distortion+.livewdf" --check-unit-lite-kept)
    add_test(NAME livewdf_lite_every_throw COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/preamps/SSL 4000 E 82E291 Mic Line Amplifier.livewdf" --check-lite-every-throw
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Fuzz Face.livewdf"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/MXR M108S Ten Band EQ (Rev E Reference).livewdf"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/enhancement/Aphex Aural Exciter Type B.livewdf"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/preamps/MCI JH-400B Mic Preamp 43E241.livewdf"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/preamps/Neve 1073 Mic Preamp EH10023.livewdf")
    add_test(NAME livewdf_modulation_lite_no_switch COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/MXR Phase 90 Script.livewdf" --check-modulation-lite)
    add_test(NAME livewdf_bbd_lite_handover COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/MXR Carbon Copy Analog Delay.livewdf" --check-bbd-handover)
    add_test(NAME livewdf_knob_curve_length COMMAND LiveWDF_PluginBench --check-knob-curve-length)
    add_test(NAME livewdf_lite_rectifier COMMAND LiveWDF_PluginBench --check-lite-rectifier)
    add_test(NAME livewdf_merged_version_session COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Jordan Boss Tone.livewdf" --check-merged-session
        "pedals_fx/Jordan Boss Tone - Version 2.livewdf" Version 1)
    add_test(NAME livewdf_renamed_plexi_session COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall 1959 Super Lead.livewdf" --check-merged-session
        "amps/Marshall 1959 Super Lead - Jumped.livewdf" Channel 2 "NORMAL ONLY")
    add_test(NAME livewdf_amp_only_session COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Fender Deluxe Reverb AB763.livewdf"
        --check-amp-only-session "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf")
    add_test(NAME livewdf_line_level COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/Harrison 32-Series 3232 Channel EQ.livewdf"
        --check-line-level "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/preamps/API 2520 Lossless Combining Amplifier.livewdf")
    add_test(NAME livewdf_solid_state_power_amp COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/ENGL E530.livewdf"
        --check-power-amp)
    add_test(NAME livewdf_gain_reduction COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/SSL-4000-G-Bus-Compressor.livewdf"
        --check-gain-reduction)
    add_test(NAME livewdf_steps COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/SSL-4000-G-Bus-Compressor.livewdf" --check-steps)
    add_test(NAME livewdf_gate_reduction COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss NS-2 Noise Suppressor.livewdf" --check-reduction-meter -6 -50 lite)
    add_test(NAME livewdf_gate_reduction_full COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/Drawmer-DS201.livewdf" --check-reduction-meter -6 -60 full "Decay=0")
    add_test(NAME livewdf_recalled_reference COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/dbx-160-VU.livewdf"
        --check-recalled-reference "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss NS-2 Noise Suppressor.livewdf")
    add_test(NAME livewdf_modulation_to_lite COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/EHX Small Stone Issue J.livewdf" --check-modulation-to-lite)
    set_tests_properties(livewdf_modulation_to_lite PROPERTIES ENVIRONMENT "LIVEWDF_BLOCK_DEADLINE=off;LIVEWDF_PLAN_SCREEN=first")
    add_test(NAME livewdf_late_compressor COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/SSL-4000-G-Bus-Compressor.livewdf" --check-late-device)
    add_test(NAME livewdf_late_drive COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Marshall Bluesbreaker Mk I.livewdf" --check-late-device)
    add_test(NAME livewdf_late_compressor_passes COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss CS-3 Compression Sustainer (August 1986).livewdf" --check-late-device passes)
    add_test(NAME livewdf_dynamics_lite_gain_reduction COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/dbx-160-VU.livewdf" --check-dynamics-lite -6)
    add_test(NAME livewdf_compressor_curve COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/dbx-160-VU.livewdf" --check-compressor-curve .5)
    add_test(NAME livewdf_dynamics_lite_ratio_switch COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/UREI-1176LN-Rev-D.livewdf" --check-dynamics-lite -12 "Ratio=4,Input=0.6")
    add_test(NAME livewdf_next_lite COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/Gates-Sta-Level-M5167.livewdf" --check-dynamics-lite -6)
    add_test(NAME livewdf_dynamics_lite_programme COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/Teletronix-LA-2A.livewdf" --check-dynamics-lite-programme
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_dynamics_lite_pump COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/MXR Dyna Comp CA3080.livewdf" --check-dynamics-lite-programme
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_stereo_default COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/preamps/SSL 4000 82E26 Mix Amplifier.livewdf"
        --check-stereo-default)
    add_test(NAME livewdf_stereo_link COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/SSL-4000-G-Bus-Compressor.livewdf"
        --check-stereo-link)
    add_test(NAME livewdf_stereo_link_neve COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/Neve-33609J.livewdf"
        --check-stereo-link)
    add_test(NAME livewdf_held_midi COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/Mono Voice.livewdf" --check-held-midi)
    add_test(NAME livewdf_voice_steal COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/Roland Juno-60.livewdf" --check-voice-steal)
    add_test(NAME livewdf_unison COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/Sequential Prophet-5.livewdf" --check-unison)
    foreach(synth "Roland Juno-60" "Roland Juno-106" "Sequential Prophet-5" "Minimoog Model D" "Oberheim SEM" "Roland TB-303" "Korg MS-20" "Roland SH-101")
        add_test(NAME "livewdf_voice_tune ${synth}" COMMAND LiveWDF_PluginBench
            "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/${synth}.livewdf" --check-voice-tune)
    endforeach()
    foreach(synth "Roland Juno-60" "Sequential Prophet-5" "Mono Voice" "Poly Voice" "Minimoog Model D")
        add_test(NAME "livewdf_added_knobs ${synth}" COMMAND LiveWDF_PluginBench
            "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/${synth}.livewdf" --check-added-knobs)
    endforeach()
    add_test(NAME livewdf_first_note COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/Sequential Prophet-5.livewdf" --check-first-note)
    add_test(NAME livewdf_lfo_delay COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/Roland Juno-106.livewdf" --check-lfo-delay)
    foreach(synth TR-808 "Mono Voice" "Roland Juno-106" "Roland Juno-60")
        add_test(NAME "livewdf_voice_rest ${synth}" COMMAND LiveWDF_PluginBench
            "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/${synth}.livewdf" --check-voice-rest)
    endforeach()
    foreach(kit TR-808 TR-909)
        add_test(NAME "livewdf_kit_lite ${kit}" COMMAND LiveWDF_PluginBench
            "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/${kit}.livewdf" --check-kit-lite)
    endforeach()
    foreach(synth "Mono Voice" "Poly Voice")
        add_test(NAME "livewdf_bend_velocity ${synth}" COMMAND LiveWDF_PluginBench
            "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/${synth}.livewdf" --check-bend-velocity)
    endforeach()
    add_test(NAME livewdf_ext_input COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/Oberheim SEM.livewdf" --check-ext-input)
    add_test(NAME livewdf_patch_cable COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/Korg MS-20.livewdf" --check-patch-cable)
    add_test(NAME livewdf_voice_lite_switch COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/Mono Voice.livewdf" --check-voice-lite-switch)
    add_test(NAME livewdf_polyphony COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/Mono Voice.livewdf" --check-polyphony)
    add_test(NAME livewdf_keyed_gate COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/ISP Decimator II G String (Noise Terminator Reference).livewdf"
        --check-keyed-gate)
    add_test(NAME livewdf_keyed_ds201 COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/dynamics/Drawmer-DS201.livewdf"
        --check-keyed-gate)
    add_test(NAME livewdf_keyed_ns2_return COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss NS-2 Noise Suppressor.livewdf"
        --check-keyed-gate)
    add_test(NAME livewdf_power_amp_in COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf" --check-power-amp-in
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/DOD 250 Overdrive Preamp Gray.livewdf")
    add_test(NAME livewdf_loop_cables COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf" --check-loop-cables
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav"
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss CE-2 Chorus.livewdf")
    add_test(NAME livewdf_preview_pad COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/Neve 1081 Gold Label Equalizer.livewdf"
        --check-preview-pad)
    add_test(NAME livewdf_external_impedance_defaults COMMAND LiveWDF_PluginBench
        --check-external-impedance-defaults)
    add_test(NAME livewdf_single_leg_pot COMMAND LiveWDF_PluginBench --check-single-leg-pot)
    add_test(NAME livewdf_live_preview_capture COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Boss HM-2 Heavy Metal.livewdf"
        --check-live-preview-capture)
    add_test(NAME livewdf_gated_switch_swap COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf"
        --check-live-preview-capture)
    add_test(NAME livewdf_live_preview_pot_motion COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/eq/Neve 1081 Gold Label Equalizer.livewdf"
        --check-live-preview-pot-motion)
    add_test(NAME livewdf_bench_preview_wav COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/MXR Micro Amp.livewdf"
        --live-preview --wav "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    add_test(NAME livewdf_bench_wav_switch_set COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/multi_throw_switch.livewdf" --accurate --set switch_0 2
        --wav "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav")
    # An unpaced all-Lite render with the bound and its deadlines on cuts nothing and matches the bound-off render.
    foreach(bound off on)
        set(expect)
        if(bound STREQUAL "on")
            set(expect --expect "${CMAKE_CURRENT_BINARY_DIR}/unpaced-uncut-off.csv.f32")
        endif()
        add_test(NAME livewdf_unpaced_uncut_${bound} COMMAND LiveWDF_PluginBench "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Marshall JCM800 2203.livewdf"
            --slot 1 "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/pedals_fx/Ibanez TS_808.livewdf" --live-preview --slot-costs
            --wav "${CMAKE_CURRENT_SOURCE_DIR}/../tests/fixtures/guitarjam-di/strat-neck-middle-di.wav" --series "${CMAKE_CURRENT_BINARY_DIR}/unpaced-uncut-${bound}.csv" ${expect})
        set_tests_properties(livewdf_unpaced_uncut_${bound} PROPERTIES ENVIRONMENT LIVEWDF_BLOCK_BOUND=${bound} FAIL_REGULAR_EXPRESSION "cut [1-9]")
    endforeach()
    set_tests_properties(livewdf_unpaced_uncut_off PROPERTIES FIXTURES_SETUP unpaced_uncut)
    set_tests_properties(livewdf_unpaced_uncut_on PROPERTIES FIXTURES_REQUIRED unpaced_uncut)
    add_test(NAME livewdf_write_state_no_deadline COMMAND LiveWDF_PluginBench --write-state "${CMAKE_CURRENT_BINARY_DIR}/write-state"
        eq Lite "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/studio/enhancement/BBE 482i Sonic Maximizer Channel B.livewdf"
        amp Auto "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/synths/Roland Juno-60.livewdf")
    set_tests_properties(livewdf_write_state_no_deadline PROPERTIES ENVIRONMENT "LIVEWDF_NO_HELPERS=1;LIVEWDF_BLOCK_DEADLINE=0.05")
    add_test(NAME livewdf_audit COMMAND LiveWDF_PluginBench
        "${CMAKE_CURRENT_SOURCE_DIR}/../schematics/amps/Fender Tweed Champ 5F1.livewdf" --audit)
    # Each test installs the factory schematics in its own documents folder, never the user's, and none races another.
    get_property(pluginTests DIRECTORY PROPERTY TESTS)
    foreach(test IN LISTS pluginTests)
        set_property(TEST ${test} APPEND PROPERTY ENVIRONMENT "HOME=${CMAKE_CURRENT_BINARY_DIR}/test-home/${test}")
    endforeach()
endif()

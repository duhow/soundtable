# Tests simples para soundtable-core-lib

add_executable(soundtable-core-tests
    scene_tests.cpp
)

if (MSVC)
    target_compile_options(soundtable-core-tests PRIVATE /W4 /permissive-)
else()
    target_compile_options(soundtable-core-tests PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
endif()

target_link_libraries(soundtable-core-tests
    PRIVATE
        soundtable-core-lib
)

add_test(NAME soundtable-core-tests COMMAND soundtable-core-tests)

add_executable(soundtable-spatial-connection-tests spatial_connection_tests.cpp)
target_link_libraries(soundtable-spatial-connection-tests PRIVATE soundtable-core-lib)
add_test(NAME soundtable-spatial-connection-tests COMMAND soundtable-spatial-connection-tests)

add_executable(soundtable-table-project-tests
    table_project_tests.cpp
    ../core/src/TableProject.cpp
)
target_link_libraries(soundtable-table-project-tests PRIVATE
    soundtable-core-lib juce::juce_graphics
)
target_compile_definitions(soundtable-table-project-tests PRIVATE JUCE_USE_CURL=0)
add_test(NAME soundtable-table-project-tests COMMAND soundtable-table-project-tests)

add_executable(soundtable-loop-file-browser-tests
    loop_file_browser_tests.cpp
    ../core/src/MainComponent_LoopFileBrowser.cpp
    ../core/src/MainComponent_TextScroll.cpp
)
target_link_libraries(soundtable-loop-file-browser-tests PRIVATE
    soundtable-core-lib juce::juce_gui_basics
)
target_compile_definitions(soundtable-loop-file-browser-tests PRIVATE JUCE_USE_CURL=0)
add_test(NAME soundtable-loop-file-browser-tests COMMAND soundtable-loop-file-browser-tests)

# Tracker tests: validate that TrackerEngine can detect amoeba fiducials
# (amoeba markers) and assign correct IDs based on the marker graphics.

find_package(OpenCV REQUIRED core imgproc imgcodecs)

add_executable(soundtable-tracker-tests
    tracker_tests.cpp
    ../tracker/src/TrackerEngine.cpp
    ../tracker/src/TrackerState.cpp
    ${REACTIVISION_SOURCES}
)

if (MSVC)
    target_compile_options(soundtable-tracker-tests PRIVATE /W4 /permissive-)
else()
    target_compile_options(soundtable-tracker-tests PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
endif()

target_include_directories(soundtable-tracker-tests
    PRIVATE
        ${OpenCV_INCLUDE_DIRS}
    ${CMAKE_SOURCE_DIR}/tracker/src
    ${CMAKE_SOURCE_DIR}/reacTIVision/ext/libfidtrack
)

target_link_libraries(soundtable-tracker-tests
    PRIVATE
        ${OpenCV_LIBS}
)

target_compile_definitions(soundtable-tracker-tests
    PRIVATE
        SOUNDTABLE_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
)

add_test(NAME soundtable-tracker-tests COMMAND soundtable-tracker-tests)

# Regression probes for the shared procedural paint helpers.
add_executable(soundtable-procedural-icon-tests
    procedural_icon_tests.cpp
    ../core/src/MainComponentHelpers.cpp
    ../core/src/ResourceManager.cpp
)
target_link_libraries(soundtable-procedural-icon-tests
    PRIVATE
        soundtable-core-lib juce::juce_graphics
)
target_compile_definitions(soundtable-procedural-icon-tests
    PRIVATE
        JUCE_USE_CURL=0
)
add_test(NAME soundtable-procedural-icon-tests COMMAND soundtable-procedural-icon-tests)

# Sub-oscillator layering for Oscillator tangibles: model clamping,
# slider mapping and table save/load round-trip.
add_executable(soundtable-suboscillator-tests
    suboscillator_tests.cpp
    ../core/src/TableProject.cpp
    ../core/src/MainComponent_ModulePanelSubOscillators.cpp
)
target_link_libraries(soundtable-suboscillator-tests
    PRIVATE
        soundtable-core-lib juce::juce_graphics
)
target_compile_definitions(soundtable-suboscillator-tests
    PRIVATE
        JUCE_USE_CURL=0
)
add_test(NAME soundtable-suboscillator-tests COMMAND soundtable-suboscillator-tests)

# Bite/Sweep settings on the Oscillator cog tab: model clamping,
# slider mapping, hit-testing and table save/load round-trip.
add_executable(soundtable-osc-settings-tests
    osc_settings_tests.cpp
    ../core/src/TableProject.cpp
    ../core/src/MainComponent_ModulePanelOscSettings.cpp
)
target_link_libraries(soundtable-osc-settings-tests
    PRIVATE
        soundtable-core-lib juce::juce_graphics
)
target_compile_definitions(soundtable-osc-settings-tests
    PRIVATE
        JUCE_USE_CURL=0
)
add_test(NAME soundtable-osc-settings-tests COMMAND soundtable-osc-settings-tests)

# Piano-roll view: ten-row/three-block layout, 13 uniform bars per
# piano block, MIDI hit mapping and scale membership.
add_executable(soundtable-piano-roll-tests
    piano_roll_tests.cpp
    ../core/src/MainComponent_PianoRoll.cpp
)
target_link_libraries(soundtable-piano-roll-tests
    PRIVATE
        soundtable-core-lib juce::juce_graphics
)
target_compile_definitions(soundtable-piano-roll-tests
    PRIVATE
        JUCE_USE_CURL=0
)
add_test(NAME soundtable-piano-roll-tests COMMAND soundtable-piano-roll-tests)

# Sequencer bar panels: model clamping and selection semantics,
# mode-dependent tabs, sixteen-bar geometry and drag mapping.
add_executable(soundtable-sequencer-tests
    sequencer_tests.cpp
    ../core/src/MainComponent_ModulePanelSequencer.cpp
)
target_link_libraries(soundtable-sequencer-tests
    PRIVATE
        soundtable-core-lib juce::juce_graphics
)
target_compile_definitions(soundtable-sequencer-tests
    PRIVATE
        JUCE_USE_CURL=0
)
add_test(NAME soundtable-sequencer-tests COMMAND soundtable-sequencer-tests)

# Regression probe for the Envelope panel sustain-bar helpers: the
# sustain level must be editable on fresh modules with empty envelope
# points.
add_executable(soundtable-envelope-tests
    envelope_tests.cpp
)
target_link_libraries(soundtable-envelope-tests
    PRIVATE
        soundtable-core-lib juce::juce_graphics
)
target_compile_definitions(soundtable-envelope-tests PRIVATE JUCE_USE_CURL=0)
add_test(NAME soundtable-envelope-tests COMMAND soundtable-envelope-tests)

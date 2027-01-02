cmake_minimum_required(VERSION 3.20)

# Core JUCE application

if(NOT EXISTS "${JUCE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "JUCE not found ${JUCE_DIR}. Download submodules: git submodule update --init --recursive")
endif()

add_subdirectory(${JUCE_DIR} JUCE-build)

# System dependencies (Linux-specific)
if(UNIX AND NOT APPLE)
    # JUCE module dependencies as documented in docs/Linux Dependencies.md
    # juce_audio_devices, juce_audio_processors, juce_core, juce_graphics,
    # juce_gui_basics, juce_gui_extra

    # libcurl4-openssl-dev (juce_core / JUCE_USE_CURL)
    find_package(CURL REQUIRED)

    # Remaining libraries via pkg-config
    find_package(PkgConfig REQUIRED)

    set(SOUNDTABLE_JUCE_PKG_DEPS
        alsa            # libasound2-dev
        jack            # libjack-jackd2-dev
        freetype2       # libfreetype-dev / libfreetype6-dev
        fontconfig      # libfontconfig1-dev
        x11             # libx11-dev
        xcomposite      # libxcomposite-dev
        xcursor         # libxcursor-dev
        xext            # libxext-dev
        xinerama        # libxinerama-dev
        xrandr          # libxrandr-dev
        xrender         # libxrender-dev
    )

    foreach(dep IN LISTS SOUNDTABLE_JUCE_PKG_DEPS)
        pkg_check_modules(${dep}_PKG REQUIRED ${dep})
    endforeach()

    # FluidSynth for SoundFont2 support in Sampleplay modules.
    pkg_check_modules(FLUIDSYNTH REQUIRED fluidsynth)

    # libzip for RTZ (ZIP archive) support in ReactableRtzLoader.
    pkg_check_modules(LIBZIP REQUIRED libzip)
elseif(WIN32)
    find_package(libzip CONFIG REQUIRED)
    set(SOUNDTABLE_FLUIDSYNTH_SDK "" CACHE PATH "Directory containing the FluidSynth Windows SDK")
    find_path(SOUNDTABLE_FLUIDSYNTH_INCLUDE_DIR fluidsynth.h
        HINTS "${SOUNDTABLE_FLUIDSYNTH_SDK}/include" REQUIRED)
    find_library(SOUNDTABLE_FLUIDSYNTH_LIBRARY
        NAMES libfluidsynth-3 fluidsynth-3 libfluidsynth fluidsynth
        HINTS "${SOUNDTABLE_FLUIDSYNTH_SDK}/lib" REQUIRED)
endif()

# Librería de dominio (modelo de escena, módulos, etc.)

file(GLOB_RECURSE SOUNDTABLE_CORE_LIB_SOURCES CONFIGURE_DEPENDS
    src/core/*.cpp
    src/core/*.h
)

add_library(soundtable-core-lib STATIC
    ${SOUNDTABLE_CORE_LIB_SOURCES}
)

target_include_directories(soundtable-core-lib
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CMAKE_BINARY_DIR}/generated
    $<$<AND:$<BOOL:${FLUIDSYNTH_FOUND}>,$<PLATFORM_ID:Linux>>:${FLUIDSYNTH_INCLUDE_DIRS}>
    $<$<BOOL:${LIBZIP_FOUND}>:${LIBZIP_INCLUDE_DIRS}>
)

if (MSVC)
    target_compile_options(soundtable-core-lib PRIVATE /W4 /permissive-)
else()
    target_compile_options(soundtable-core-lib PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
endif()

if(UNIX AND NOT APPLE)
    target_link_libraries(soundtable-core-lib
        PUBLIC
            ${FLUIDSYNTH_LIBRARIES}
            $<$<BOOL:${LIBZIP_FOUND}>:${LIBZIP_LIBRARIES}>
    )
elseif(WIN32)
    target_include_directories(soundtable-core-lib PUBLIC "${SOUNDTABLE_FLUIDSYNTH_INCLUDE_DIR}")
    target_link_libraries(soundtable-core-lib PUBLIC "${SOUNDTABLE_FLUIDSYNTH_LIBRARY}" libzip::zip)
endif()

target_compile_definitions(soundtable-core-lib
    PUBLIC
        $<$<OR:$<BOOL:${LIBZIP_FOUND}>,$<PLATFORM_ID:Windows>>:SOUNDTABLE_HAVE_LIBZIP=1>
)


# Aplicación JUCE principal

set(PROJECT_NAME soundtable-core)

juce_add_gui_app(${PROJECT_NAME}
    COMPANY_NAME "soundtable"
    PRODUCT_NAME "Soundtable"
    ICON_BIG "${CMAKE_SOURCE_DIR}/resources/reactable-logo.png"
    ICON_SMALL "${CMAKE_SOURCE_DIR}/resources/reactable-logo.png"
)

# The app never uses juce::WebBrowserComponent. JUCE defaults
# JUCE_WEB_BROWSER to 1 in juce_gui_extra.h, which pulls gtk/webkit2gtk
# headers into the module compilation; disabling it keeps webkit2gtk and
# gtk3 out of the build (and NEEDS_WEB_BROWSER is not set either, since
# JUCE's browser dependency target links NOLINK anyway).
target_compile_definitions(${PROJECT_NAME} PRIVATE JUCE_WEB_BROWSER=0)

juce_generate_juce_header(${PROJECT_NAME})

target_include_directories(${PROJECT_NAME}
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CMAKE_BINARY_DIR}/generated
        $<$<BOOL:${LIBZIP_FOUND}>:${LIBZIP_INCLUDE_DIRS}>
)

target_sources(${PROJECT_NAME}
    PRIVATE
        src/Main.cpp
        src/MainComponent.cpp
        src/MainComponent.h
        src/MainComponent_Paint.cpp
        src/MainComponent_Input.cpp
        src/MainComponent_Audio.cpp
        src/MainComponent_AudioRouting.cpp
        src/MainComponent_Atlas.cpp
        src/MainComponent_LoopFileBrowser.cpp
        src/MainComponent_LoopFileBrowser.h
        src/MainComponent_ModulePanelEnvelope.cpp
        src/MainComponent_ModulePanelEnvelope.h
        src/MainComponent_ModulePanelOscSettings.cpp
        src/MainComponent_ModulePanelOscSettings.h
        src/MainComponent_ModulePanelSubOscillators.cpp
        src/MainComponent_ModulePanelSubOscillators.h
        src/MainComponent_PianoRoll.cpp
        src/MainComponent_PianoRoll.h
        src/MainComponent_ModulePanelSequencer.cpp
        src/MainComponent_ModulePanelSequencer.h
        src/MainComponent_TextScroll.cpp
        src/MainComponent_TextScroll.h
        src/MainComponent_XYControl.cpp
        src/MainComponent_XYControl.h
        src/MainComponentHelpers.cpp
        src/MainComponentHelpers.h
        src/CameraPreferences.cpp
        src/TableMenu.cpp
        src/TableProject.cpp
        src/InteractionSystem.cpp
        src/InteractionSystem.h
        src/ResourceManager.cpp
        src/ResourceManager.h
        src/SoundtableLookAndFeel.cpp
        src/AudioEngine.cpp
        src/AudioEngine_Routing.cpp
        src/AudioEngine.h
        src/TrackingOscReceiver.cpp
        src/TrackingOscReceiver.h
)

juce_add_binary_data(soundtable-core-assets
    SOURCES
        "${CMAKE_SOURCE_DIR}/resources/reactable-logo.png"
)

if (MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE /W4 /permissive-)
else()
    # Para la app JUCE principal evitamos -Wconversion, ya que provoca
    # muchos avisos ruidosos en el código de terceros (JUCE/Harfbuzz).
    # Seguimos usando un nivel alto de warnings en la librería de dominio
    # soundtable-core-lib.
    target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()

target_link_libraries(${PROJECT_NAME}
    PRIVATE
        soundtable-core-lib
        soundtable-core-assets
        juce::juce_gui_extra
        juce::juce_audio_utils
        juce::juce_audio_formats
        juce::juce_dsp
        juce::juce_osc
    $<$<AND:$<BOOL:${CURL_FOUND}>,$<PLATFORM_ID:Linux>>:CURL::libcurl>
    $<$<BOOL:${LIBZIP_FOUND}>:${LIBZIP_LIBRARIES}>
        juce::juce_recommended_config_flags
        juce::juce_recommended_lto_flags
        juce::juce_recommended_warning_flags
)

# GCC >= 11.4 links plain -flto (added by juce_recommended_lto_flags)
# serially: one core runs all LTRANS jobs. -flto=auto parallelizes the LTO
# link across cores. Link-only flag: object files and ccache hits are
# unaffected.
if(NOT MSVC)
    target_link_options(${PROJECT_NAME} PRIVATE -flto=auto)
endif()

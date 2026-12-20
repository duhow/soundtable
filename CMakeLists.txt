# Earthly copies this file to a dedicated directory for use as a toolchain.
# Detect that copy by location: nested compiler probes can load the file
# through CMakeSystem.cmake without setting CMAKE_TOOLCHAIN_FILE.
if(CMAKE_CURRENT_LIST_DIR STREQUAL "/opt/windows-toolchain")
    set(CMAKE_SYSTEM_NAME Windows)
    set(CMAKE_SYSTEM_PROCESSOR AMD64)

    set(llvm_bin /usr/lib/llvm-18/bin)
    set(windows_sdk /opt/windows-sdk)
    set(CMAKE_C_COMPILER "${llvm_bin}/clang-cl")
    set(CMAKE_CXX_COMPILER "${llvm_bin}/clang-cl")
    set(CMAKE_C_COMPILER_TARGET x86_64-pc-windows-msvc)
    set(CMAKE_CXX_COMPILER_TARGET x86_64-pc-windows-msvc)
    set(CMAKE_LINKER "${llvm_bin}/lld-link")
    set(CMAKE_AR "${llvm_bin}/llvm-lib")
    set(CMAKE_MT "${llvm_bin}/llvm-mt")
    set(CMAKE_RC_COMPILER "${llvm_bin}/llvm-rc")

    set(compile_flags "")
    set(resource_flags "")
    foreach(include_dir IN ITEMS crt/include sdk/include/ucrt sdk/include/shared
            sdk/include/um sdk/include/winrt sdk/include/cppwinrt)
        string(APPEND compile_flags " /imsvc${windows_sdk}/${include_dir}")
        string(APPEND resource_flags " /I${windows_sdk}/${include_dir}")
    endforeach()
    set(CMAKE_C_FLAGS_INIT "${compile_flags}")
    set(CMAKE_CXX_FLAGS_INIT "${compile_flags}")
    set(CMAKE_RC_FLAGS_INIT "${resource_flags}")

    set(link_flags "")
    foreach(lib_dir IN ITEMS crt/lib/x86_64 sdk/lib/um/x86_64 sdk/lib/ucrt/x86_64)
        string(APPEND link_flags " /libpath:${windows_sdk}/${lib_dir}")
    endforeach()
    foreach(link_type IN ITEMS EXE SHARED MODULE)
        set(CMAKE_${link_type}_LINKER_FLAGS_INIT "${link_flags}")
    endforeach()

    # The SDK stage installs only release CRT libraries. CMake's compiler
    # probes need to link with the same runtime as the app and dependencies.
    set(CMAKE_TRY_COMPILE_CONFIGURATION Release)
    set(CMAKE_MSVC_RUNTIME_LIBRARY MultiThreaded)

    set(CMAKE_FIND_ROOT_PATH /opt/windows-deps "${windows_sdk}")
    set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
    set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
    set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
    set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
    return()
endif()

cmake_minimum_required(VERSION 3.20)

# Resolve the project version before project():
#  1. SOUNDTABLE_VERSION_STRING override, e.g. the version computed from git
#     tags by the Earthfile version-info stage (single source of truth).
#  2. git describe --tags when configuring from a git checkout.
#  3. Static fallback for builds without git metadata (tarballs, subtrees).
set(SOUNDTABLE_DEFAULT_VERSION "0.1.0")
set(SOUNDTABLE_VERSION_STRING "" CACHE STRING "Soundtable version string")

if (SOUNDTABLE_VERSION_STRING STREQUAL "")
    find_package(Git QUIET)
    if (GIT_FOUND AND IS_DIRECTORY "${CMAKE_SOURCE_DIR}/.git")
        execute_process(
            COMMAND ${GIT_EXECUTABLE} describe --tags --always --match "v*"
            WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
            OUTPUT_VARIABLE _soundtable_git_version
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET)
        if (_soundtable_git_version MATCHES "^v?[0-9]+\\.[0-9]+\\.[0-9]+")
            string(REGEX REPLACE "^v" "" _soundtable_git_version "${_soundtable_git_version}")
            set(SOUNDTABLE_VERSION_STRING "${_soundtable_git_version}")
        endif()
    endif()
endif()

if (SOUNDTABLE_VERSION_STRING STREQUAL "")
    set(SOUNDTABLE_VERSION_STRING "${SOUNDTABLE_DEFAULT_VERSION}")
endif()

# project(VERSION) needs a dotted numeric version: keep only the base part
# (0.1.2 out of 0.1.2-4-gabc1234); the full string stays for display.
string(REGEX MATCH "^[0-9]+(\\.[0-9]+)*" SOUNDTABLE_VERSION_BASE "${SOUNDTABLE_VERSION_STRING}")
if (SOUNDTABLE_VERSION_BASE STREQUAL "")
    set(SOUNDTABLE_VERSION_BASE "${SOUNDTABLE_DEFAULT_VERSION}")
endif()

project(soundtable VERSION ${SOUNDTABLE_VERSION_BASE} LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Project-wide options
option(SOUNDTABLE_ENABLE_TRACKER "Build the tracker service" ON)
option(SOUNDTABLE_BUILD_TESTS "Build C++ tests" ON)

# External reacTIVision/libfidtrack sources that generate many
# conversion/sign-conversion/float-conversion warnings. Treat them as
# third-party code and relax those warnings only for these files,
# while keeping a high warning level on our own code.
set(REACTIVISION_SOURCES
    ${CMAKE_SOURCE_DIR}/reacTIVision/ext/libfidtrack/segment.c
    ${CMAKE_SOURCE_DIR}/reacTIVision/ext/libfidtrack/fidtrackX.c
    ${CMAKE_SOURCE_DIR}/reacTIVision/ext/libfidtrack/topologysearch.c
    ${CMAKE_SOURCE_DIR}/reacTIVision/ext/libfidtrack/treeidmap.cpp
)

if (NOT MSVC)
    set_source_files_properties(${REACTIVISION_SOURCES}
        PROPERTIES
            COMPILE_OPTIONS "-Wno-conversion;-Wno-sign-conversion;-Wno-float-conversion;-Wno-unused-parameter"
    )
endif()

# Optional CPU-specific optimization flags (non-MSVC toolchains).
option(SOUNDTABLE_ENABLE_CPU_OPTIMIZATIONS "Enable CPU-specific optimization flags (e.g. -march/-mtune)" ON)

if (SOUNDTABLE_ENABLE_CPU_OPTIMIZATIONS AND NOT MSVC)
    include(CheckCXXCompilerFlag)

    set(SOUNDTABLE_CPU_OPT_FLAGS "")

    check_cxx_compiler_flag("-march=native" SOUNDTABLE_HAS_MARCH_NATIVE)
    if (SOUNDTABLE_HAS_MARCH_NATIVE)
        list(APPEND SOUNDTABLE_CPU_OPT_FLAGS "-march=native")
    endif()

    check_cxx_compiler_flag("-mtune=native" SOUNDTABLE_HAS_MTUNE_NATIVE)
    if (SOUNDTABLE_HAS_MTUNE_NATIVE)
        list(APPEND SOUNDTABLE_CPU_OPT_FLAGS "-mtune=native")
    endif()

    foreach(flag IN LISTS SOUNDTABLE_CPU_OPT_FLAGS)
        add_compile_options(
            "$<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:${flag}>"
        )
    endforeach()
endif()

# Global floating-point and frame-pointer flags for GCC/Clang.
if (NOT MSVC)
    # Use -ffast-math in Release/RelWithDebInfo to allow more
    # aggressive floating-point optimizations in performance builds.
    add_compile_options(
        "$<$<OR:$<CONFIG:Release>,$<CONFIG:RelWithDebInfo>>:-ffast-math>"
    )

    # Keep frame pointers in Debug builds for better profiling and
    # easier stack traces.
    add_compile_options(
        "$<$<CONFIG:Debug>:-fno-omit-frame-pointer>"
    )
endif()

include(CTest)

# Export the resolved version to a generated header so that core, tracker and
# tooling (e.g. AppImage metadata) can share a single source of truth.
file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/generated")

file(WRITE "${CMAKE_BINARY_DIR}/generated/soundtable_version.h" "// Generated from top-level CMakeLists.txt version resolution.\n"
                                          "// Do not edit manually.\n\n"
                                          "#pragma once\n\n"
                                          "#define SOUNDTABLE_VERSION_MAJOR ${PROJECT_VERSION_MAJOR}\n"
                                          "#define SOUNDTABLE_VERSION_MINOR ${PROJECT_VERSION_MINOR}\n"
                                          "#define SOUNDTABLE_VERSION_PATCH ${PROJECT_VERSION_PATCH}\n\n"
                                          "#define SOUNDTABLE_VERSION_STRING \"${SOUNDTABLE_VERSION_STRING}\"\n")


# Path to JUCE as a submodule (expected at JUCE/)
set(JUCE_DIR "${CMAKE_SOURCE_DIR}/JUCE" CACHE PATH "Path to JUCE source directory")

if (NOT EXISTS "${JUCE_DIR}/CMakeLists.txt")
    message(WARNING "JUCE not found in ${JUCE_DIR}. Add JUCE as a submodule: git submodule add https://github.com/juce-framework/JUCE.git JUCE")
endif()

if (NOT EXISTS "${CMAKE_SOURCE_DIR}/reacTIVision/ext/libfidtrack/fidtrackX.c")
    message(WARNING "reacTIVision not found in ${CMAKE_SOURCE_DIR}/reacTIVision. Run: git clone https://github.com/mkalten/reacTIVision")
endif()

add_subdirectory(core)

if(SOUNDTABLE_ENABLE_TRACKER)
    add_subdirectory(tracker)
endif()

if(SOUNDTABLE_BUILD_TESTS)
    add_subdirectory(tests)
endif()

cmake_minimum_required(VERSION 3.25)

project(omni_motor_monitor
    VERSION 0.1.0
    DESCRIPTION "Sitara state machine, CAN protocol and micro divergence monitor"
    LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(OMNI_BUILD_TESTS "Build unit and SIL tests (host only)" ON)
option(OMNI_SANITIZE "Build with AddressSanitizer + UndefinedBehaviorSanitizer" OFF)
option(OMNI_COVERAGE "Build with llvm source-based coverage (Clang only)" OFF)

# ---------------------------------------------------------------------------
# Gate 1: strict warnings. Every first-party target links omni_warnings.
# ---------------------------------------------------------------------------
add_library(omni_warnings INTERFACE)
target_compile_options(omni_warnings INTERFACE
    -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow
    -Wdouble-promotion -Wcast-align -Wnull-dereference -Wold-style-cast
    -Werror)

# Firmware-style libraries: no exceptions, no RTTI.
add_library(omni_firmware_flags INTERFACE)
target_compile_options(omni_firmware_flags INTERFACE -fno-exceptions -fno-rtti)
target_link_libraries(omni_firmware_flags INTERFACE omni_warnings)

if(OMNI_SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
    add_link_options(-fsanitize=address,undefined)
endif()

if(OMNI_COVERAGE)
    if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        message(FATAL_ERROR "OMNI_COVERAGE requires Clang (llvm-cov source-based coverage)")
    endif()
    add_compile_options(-fprofile-instr-generate -fcoverage-mapping)
    add_link_options(-fprofile-instr-generate)
endif()

# ---------------------------------------------------------------------------
# Libraries
# ---------------------------------------------------------------------------
add_subdirectory(common)
add_subdirectory(micro/core)
add_subdirectory(sitara/core)
if(OMNI_BUILD_TESTS)
    add_subdirectory(sim) # host-only fakes
endif()

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
if(OMNI_BUILD_TESTS)
    enable_testing()
    include(FetchContent)
    # GoogleTest pinned by release tarball + SHA-256.
    FetchContent_Declare(googletest
        URL https://github.com/google/googletest/releases/download/v1.15.2/googletest-1.15.2.tar.gz
        URL_HASH SHA256=7b42b4d6ed48810c5362c265a17faebe90dc2373c885e5216439d37927f02926
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        SYSTEM)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(googletest)
    add_subdirectory(tests)
endif()

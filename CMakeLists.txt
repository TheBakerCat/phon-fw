cmake_minimum_required(VERSION 3.18)

# Phon S40 / Portable Open Firmware (JL708N br50 & JL701N br28)
#
# 3-Layer Modular Architecture (preserving existing #include "s40/..." paths):
#   1. Platform : platform/hal (pure C11 contract), platform/common_util,
#                 and selected backend platform/{sim,br50,br28}
#   2. Board    : boards/<S40_BOARD>/ (pinout, ADKEY ladder, LiPo curve, limits)
#                 + compatible bsp/ proxy layer
#   3. Core     : s40_core aggregate (drivers, dsp, services, proto, app)

project(phon_fw VERSION 3.0.0 LANGUAGES C ASM)

option(S40_TARGET_BR50       "Build for JL7083F6 br50 / pi32v2 silicon"    OFF)
option(S40_TARGET_BR28       "Build for JL701N br28 / pi32v2 silicon"      OFF)
option(S40_ENABLE_SANITIZERS "Enable ASan + UBSan in host verification mode" ON)
option(S40_AUDIO_TRACE       "Build BR50 audio and RTOS profiling probes" OFF)
set(S40_BOARD "phon_s40" CACHE STRING "Target board descriptor under boards/")

if(S40_TARGET_BR50 AND S40_TARGET_BR28)
    message(FATAL_ERROR "S40_TARGET_BR50 and S40_TARGET_BR28 are mutually exclusive")
endif()

if(CMAKE_SYSTEM_PROCESSOR STREQUAL "pi32v2" AND NOT S40_TARGET_BR28)
    set(S40_TARGET_BR50 ON)
endif()

if(S40_TARGET_BR50 OR S40_TARGET_BR28)
    set(S40_TARGET_PI32V2 ON)
    add_compile_options(-flto)
else()
    set(S40_TARGET_PI32V2 OFF)
endif()

if(S40_AUDIO_TRACE AND NOT S40_TARGET_BR50)
    message(FATAL_ERROR "S40_AUDIO_TRACE requires a BR50 build")
endif()

if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/boards/${S40_BOARD}/CMakeLists.txt")
    message(FATAL_ERROR "Unknown S40_BOARD='${S40_BOARD}' (expected boards/${S40_BOARD}/CMakeLists.txt)")
endif()

include(cmake/s40_package.cmake)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Shared Wire Protocol Submodule (deps/phon-proto)
if(S40_TARGET_PI32V2)
    # Bare-metal C11/ASM target: expose header-only phon::proto directly without
    # triggering a C++ compiler probe inside deps/phon-proto/CMakeLists.txt.
    add_library(phon_proto INTERFACE)
    add_library(phon::proto ALIAS phon_proto)
    target_include_directories(phon_proto INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/deps/phon-proto/include")
    target_compile_features(phon_proto INTERFACE c_std_11)
else()
    set(PHON_PROTO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(PHON_PROTO_INSTALL OFF CACHE BOOL "" FORCE)
    add_subdirectory(deps/phon-proto)
endif()

# ---------------------------------------------------------------------------
# Layer 1 — Platform (pure C11 HAL contract + common_util + silicon/sim backend)
# ---------------------------------------------------------------------------
add_subdirectory(platform/hal)
add_subdirectory(platform/common_util)
if(S40_TARGET_BR50)
    add_subdirectory(platform/br50)
    set(S40_PLATFORM_BACKEND s40_platform_br50)
elseif(S40_TARGET_BR28)
    add_subdirectory(platform/br28)
    set(S40_PLATFORM_BACKEND s40_platform_br28)
else()
    add_subdirectory(platform/sim)
    set(S40_PLATFORM_BACKEND s40_platform_sim)
endif()

# ---------------------------------------------------------------------------
# Layer 2 — Board (board descriptor + backward-compatible bsp proxy)
# ---------------------------------------------------------------------------
set(S40_BOARD_TARGET "s40_board_${S40_BOARD}")
add_subdirectory("boards/${S40_BOARD}")
add_subdirectory(bsp)

# ---------------------------------------------------------------------------
# Layer 3 — Core (platform-independent drivers, dsp, services, proto, app)
# ---------------------------------------------------------------------------
add_subdirectory(drivers)
add_subdirectory(dsp)
add_subdirectory(services)
add_subdirectory(proto)
add_subdirectory(app)

add_library(s40_core INTERFACE)
target_link_libraries(s40_core INTERFACE
    s40_app
    s40_proto
    s40_services
    s40_dsp
    s40_drivers
    s40_common_util
)

# Enforce -Wall -Wextra -Werror (+ ASan/UBSan in Mode A) across all packages
s40_harden_packages(
    s40_common_util
    ${S40_PLATFORM_BACKEND}
    "s40_board_${S40_BOARD}"
    s40_bsp
    s40_drivers
    s40_dsp
    s40_services
    s40_proto
    s40_app
)

# Target pipeline: Host CTest (Mode A), JL708N br50 (Mode B), or JL701N br28 skeleton
if(S40_TARGET_BR50)
    include(cmake/br50_firmware.cmake)
elseif(S40_TARGET_BR28)
    include(cmake/br28_firmware.cmake)
else()
    enable_testing()
    s40_add_host_c_test(test_kv_store_stress "${CMAKE_CURRENT_SOURCE_DIR}/platform/common_util/tests/test_kv_store.c")
    add_subdirectory(tests)
endif()

cmake_minimum_required(VERSION 3.18)

# Phon S40 / Portable Open Firmware (JL708N br50 & JL701N br28)
#
# 3-Layer Modular Architecture (preserving existing #include "phon/..." paths):
#   1. Platform : platform/hal (pure C11 contract), platform/common_util,
#                 and selected backend platform/{sim,br50,br28}
#   2. Board    : boards/<PHON_BOARD>/ (pinout, ADKEY ladder, LiPo curve, limits)
#                 + compatible bsp/ proxy layer
#   3. Core     : phon_core aggregate (drivers, dsp, services, proto, app)

project(phon_fw VERSION 3.0.0 LANGUAGES C ASM)

option(PHON_TARGET_BR50       "Build for JL7083F6 br50 / pi32v2 silicon"    OFF)
option(PHON_TARGET_BR28       "Build for JL701N br28 / pi32v2 silicon"      OFF)
option(PHON_ENABLE_SANITIZERS "Enable ASan + UBSan in host verification mode" ON)
option(PHON_AUDIO_TRACE       "Build BR50 audio and RTOS profiling probes" OFF)
set(PHON_BOARD "phon_s40" CACHE STRING "Target board descriptor under boards/")
set(PHON_APP   "headset"  CACHE STRING "Firmware application profile: headset | doom")
option(PHON_ENABLE_BT           "Enable Bluetooth Classic / BLE / LE Audio stack" ON)
option(PHON_ENABLE_AUDIO_CODECS "Enable BT audio codecs & jlstream audio graph"   ON)
option(PHON_ENABLE_ANC          "Enable hardware ANC & Smart ANC subsystems"      ON)

if(PHON_APP STREQUAL "doom")
    set(PHON_APP_DOOM 1)
    set(PHON_ENABLE_BT OFF CACHE BOOL "" FORCE)
    set(PHON_ENABLE_AUDIO_CODECS OFF CACHE BOOL "" FORCE)
    set(PHON_ENABLE_ANC OFF CACHE BOOL "" FORCE)
elseif(PHON_APP STREQUAL "headset")
    set(PHON_APP_DOOM 0)
else()
    message(FATAL_ERROR "Unknown PHON_APP='${PHON_APP}' (expected 'headset' or 'doom')")
endif()

add_compile_definitions(
    PHON_APP_DOOM=${PHON_APP_DOOM}
    PHON_ENABLE_BT=$<IF:$<BOOL:${PHON_ENABLE_BT}>,1,0>
    PHON_ENABLE_AUDIO_CODECS=$<IF:$<BOOL:${PHON_ENABLE_AUDIO_CODECS}>,1,0>
    PHON_ENABLE_ANC=$<IF:$<BOOL:${PHON_ENABLE_ANC}>,1,0>
)

if(PHON_TARGET_BR50 AND PHON_TARGET_BR28)
    message(FATAL_ERROR "PHON_TARGET_BR50 and PHON_TARGET_BR28 are mutually exclusive")
endif()

if(CMAKE_SYSTEM_PROCESSOR STREQUAL "pi32v2" AND NOT PHON_TARGET_BR28)
    set(PHON_TARGET_BR50 ON)
endif()

if(PHON_TARGET_BR50 OR PHON_TARGET_BR28)
    set(PHON_TARGET_PI32V2 ON)
    add_compile_definitions(PHON_TARGET_PI32V2=1)
    if(PHON_TARGET_BR50)
        add_compile_definitions(PHON_TARGET_BR50=1)
    elseif(PHON_TARGET_BR28)
        add_compile_definitions(PHON_TARGET_BR28=1)
    endif()
    add_compile_options(-flto)
else()
    set(PHON_TARGET_PI32V2 OFF)
endif()

if(PHON_AUDIO_TRACE AND NOT PHON_TARGET_BR50)
    message(FATAL_ERROR "PHON_AUDIO_TRACE requires a BR50 build")
endif()

if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/boards/${PHON_BOARD}/CMakeLists.txt")
    message(FATAL_ERROR "Unknown PHON_BOARD='${PHON_BOARD}' (expected boards/${PHON_BOARD}/CMakeLists.txt)")
endif()
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/boards/${PHON_BOARD}/board.cmake")
    include("${CMAKE_CURRENT_SOURCE_DIR}/boards/${PHON_BOARD}/board.cmake")
endif()

include(cmake/phon_package.cmake)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# ---------------------------------------------------------------------------
# Firmware Git Version & Build Metadata (shared across host, br50, br28)
# ---------------------------------------------------------------------------
set(PHON_BUILD_VER_MAJOR 0)
set(PHON_BUILD_VER_MINOR 1)
set(PHON_BUILD_VER_PATCH 0)
set(PHON_BUILD_IS_RELEASE 0)
set(PHON_BUILD_IS_DIRTY 0)
set(PHON_BUILD_STR "dev")

set(_PHON_VER_OVERRIDE "")
if(DEFINED PHON_FW_VERSION AND NOT "${PHON_FW_VERSION}" STREQUAL "")
    set(_PHON_VER_OVERRIDE "${PHON_FW_VERSION}")
elseif(DEFINED ENV{PHON_FW_VERSION} AND NOT "$ENV{PHON_FW_VERSION}" STREQUAL "")
    set(_PHON_VER_OVERRIDE "$ENV{PHON_FW_VERSION}")
endif()

if(NOT "${_PHON_VER_OVERRIDE}" STREQUAL "" AND
   _PHON_VER_OVERRIDE MATCHES "^v?([0-9]+)\\.([0-9]+)\\.([0-9]+)")
    set(PHON_BUILD_VER_MAJOR "${CMAKE_MATCH_1}")
    set(PHON_BUILD_VER_MINOR "${CMAKE_MATCH_2}")
    set(PHON_BUILD_VER_PATCH "${CMAKE_MATCH_3}")
    set(PHON_BUILD_IS_RELEASE 1)
    set(PHON_BUILD_IS_DIRTY 0)
    set(PHON_BUILD_STR "${PHON_BUILD_VER_MAJOR}.${PHON_BUILD_VER_MINOR}.${PHON_BUILD_VER_PATCH}")
else()
    find_package(Git QUIET)
    set(_PHON_GIT_EXACT "")
    set(_PHON_GIT_EXACT_RC 1)
    set(_PHON_GIT_PORCELAIN "")
    set(_PHON_GIT_PORCELAIN_RC 1)
    if(DEFINED ENV{PHON_GIT_EXACT_TAG} AND NOT "$ENV{PHON_GIT_EXACT_TAG}" STREQUAL "")
        set(_PHON_GIT_EXACT "$ENV{PHON_GIT_EXACT_TAG}")
        set(_PHON_GIT_EXACT_RC 0)
    elseif(GIT_FOUND)
        execute_process(
            COMMAND "${GIT_EXECUTABLE}" -c safe.directory=* describe --tags --exact-match
            WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
            OUTPUT_VARIABLE _PHON_GIT_EXACT
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
            RESULT_VARIABLE _PHON_GIT_EXACT_RC
        )
    endif()
    if(DEFINED ENV{PHON_GIT_DIRTY} AND NOT "$ENV{PHON_GIT_DIRTY}" STREQUAL "")
        if("$ENV{PHON_GIT_DIRTY}" STREQUAL "1")
            set(PHON_BUILD_IS_DIRTY 1)
        endif()
    elseif(GIT_FOUND)
        execute_process(
            COMMAND "${GIT_EXECUTABLE}" -c safe.directory=* status --porcelain
            WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
            OUTPUT_VARIABLE _PHON_GIT_PORCELAIN
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
            RESULT_VARIABLE _PHON_GIT_PORCELAIN_RC
        )
        if(_PHON_GIT_PORCELAIN_RC EQUAL 0 AND NOT "${_PHON_GIT_PORCELAIN}" STREQUAL "")
            set(PHON_BUILD_IS_DIRTY 1)
        endif()
    endif()

    if(_PHON_GIT_EXACT_RC EQUAL 0 AND PHON_BUILD_IS_DIRTY EQUAL 0 AND
       _PHON_GIT_EXACT MATCHES "^v?([0-9]+)\\.([0-9]+)\\.([0-9]+)")
        set(PHON_BUILD_VER_MAJOR "${CMAKE_MATCH_1}")
        set(PHON_BUILD_VER_MINOR "${CMAKE_MATCH_2}")
        set(PHON_BUILD_VER_PATCH "${CMAKE_MATCH_3}")
        set(PHON_BUILD_IS_RELEASE 1)
        set(PHON_BUILD_STR "${PHON_BUILD_VER_MAJOR}.${PHON_BUILD_VER_MINOR}.${PHON_BUILD_VER_PATCH}")
    else()
        set(_PHON_GIT_NEAREST "")
        set(_PHON_GIT_NEAREST_RC 1)
        set(_PHON_GIT_SHA "")
        set(_PHON_GIT_SHA_RC 1)
        if(DEFINED ENV{PHON_GIT_NEAREST_TAG} AND NOT "$ENV{PHON_GIT_NEAREST_TAG}" STREQUAL "")
            set(_PHON_GIT_NEAREST "$ENV{PHON_GIT_NEAREST_TAG}")
            set(_PHON_GIT_NEAREST_RC 0)
        elseif(GIT_FOUND)
            execute_process(
                COMMAND "${GIT_EXECUTABLE}" -c safe.directory=* describe --tags --abbrev=0
                WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
                OUTPUT_VARIABLE _PHON_GIT_NEAREST
                OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET
                RESULT_VARIABLE _PHON_GIT_NEAREST_RC
            )
        endif()
        if(DEFINED ENV{PHON_GIT_SHA} AND NOT "$ENV{PHON_GIT_SHA}" STREQUAL "")
            set(_PHON_GIT_SHA "$ENV{PHON_GIT_SHA}")
            set(_PHON_GIT_SHA_RC 0)
        elseif(GIT_FOUND)
            execute_process(
                COMMAND "${GIT_EXECUTABLE}" -c safe.directory=* rev-parse --short=7 HEAD
                WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
                OUTPUT_VARIABLE _PHON_GIT_SHA
                OUTPUT_STRIP_TRAILING_WHITESPACE
                ERROR_QUIET
                RESULT_VARIABLE _PHON_GIT_SHA_RC
            )
        endif()
        if(_PHON_GIT_NEAREST_RC EQUAL 0 AND
           _PHON_GIT_NEAREST MATCHES "^v?([0-9]+)\\.([0-9]+)\\.([0-9]+)")
            set(PHON_BUILD_VER_MAJOR "${CMAKE_MATCH_1}")
            set(PHON_BUILD_VER_MINOR "${CMAKE_MATCH_2}")
            set(PHON_BUILD_VER_PATCH "${CMAKE_MATCH_3}")
        endif()
        set(PHON_BUILD_IS_RELEASE 0)
        if(_PHON_GIT_SHA_RC EQUAL 0 AND NOT "${_PHON_GIT_SHA}" STREQUAL "")
            set(_PHON_SHA_STR "${_PHON_GIT_SHA}")
        else()
            set(_PHON_SHA_STR "dev")
        endif()
        if(PHON_BUILD_IS_DIRTY EQUAL 1)
            set(PHON_BUILD_STR "${_PHON_SHA_STR}-dirty")
        else()
            set(PHON_BUILD_STR "${_PHON_SHA_STR}")
        endif()
    endif()
endif()

add_compile_definitions(
    PHON_BUILD_VER_MAJOR=${PHON_BUILD_VER_MAJOR}
    PHON_BUILD_VER_MINOR=${PHON_BUILD_VER_MINOR}
    PHON_BUILD_VER_PATCH=${PHON_BUILD_VER_PATCH}
    PHON_BUILD_IS_RELEASE=${PHON_BUILD_IS_RELEASE}
    PHON_BUILD_IS_DIRTY=${PHON_BUILD_IS_DIRTY}
    "PHON_BUILD_STR=\"${PHON_BUILD_STR}\""
)

# Shared Wire Protocol Submodule (deps/phon-proto)
if(PHON_TARGET_PI32V2)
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
if(PHON_TARGET_BR50)
    add_subdirectory(platform/br50)
    set(PHON_PLATFORM_BACKEND phon_platform_br50)
elseif(PHON_TARGET_BR28)
    add_subdirectory(platform/br28)
    set(PHON_PLATFORM_BACKEND phon_platform_br28)
else()
    add_subdirectory(platform/sim)
    set(PHON_PLATFORM_BACKEND phon_platform_sim)
endif()

# ---------------------------------------------------------------------------
# Layer 2 — Board (board descriptor + backward-compatible bsp proxy)
# ---------------------------------------------------------------------------
set(PHON_BOARD_TARGET "phon_board_${PHON_BOARD}")
add_subdirectory("boards/${PHON_BOARD}")
add_subdirectory(bsp)

# ---------------------------------------------------------------------------
# Layer 3 — Core (platform-independent drivers, optional dsp/services/proto, app)
# ---------------------------------------------------------------------------
add_subdirectory(drivers)
if(PHON_APP_DOOM)
    add_library(phon_services_boot STATIC
        services/src/tentative_boot.c
        services/src/crash_store.c
    )
    target_include_directories(phon_services_boot PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/services/include"
    )
    target_link_libraries(phon_services_boot PUBLIC
        phon_hal
        phon_bsp
        phon_board
        phon_common_util
    )
    target_compile_features(phon_services_boot PUBLIC c_std_11)

    add_subdirectory(apps/doom)

    add_library(phon_core INTERFACE)
    target_link_libraries(phon_core INTERFACE
        phon_doom_app
        phon_services_boot
        phon_drivers
        phon_common_util
    )

    phon_harden_packages(
        phon_common_util
        ${PHON_PLATFORM_BACKEND}
        "phon_board_${PHON_BOARD}"
        phon_bsp
        phon_drivers
        phon_services_boot
        phon_doom_app
    )
else()
    add_subdirectory(dsp)
    add_subdirectory(services)
    add_subdirectory(proto)
    add_subdirectory(app)

    add_library(phon_core INTERFACE)
    target_link_libraries(phon_core INTERFACE
        phon_app
        phon_fw_proto
        phon_services
        phon_dsp
        phon_drivers
        phon_common_util
    )

    # Enforce -Wall -Wextra -Werror (+ ASan/UBSan in Mode A) across all packages
    phon_harden_packages(
        phon_common_util
        ${PHON_PLATFORM_BACKEND}
        "phon_board_${PHON_BOARD}"
        phon_bsp
        phon_drivers
        phon_dsp
        phon_services
        phon_fw_proto
        phon_app
    )
endif()

# Target pipeline: Host CTest (Mode A), JL708N br50 (Mode B), or JL701N br28 skeleton
if(PHON_TARGET_BR50)
    include(cmake/br50_firmware.cmake)
elseif(PHON_TARGET_BR28)
    include(cmake/br28_firmware.cmake)
elseif(NOT PHON_APP_DOOM)
    enable_testing()
    phon_add_host_c_test(test_kv_store_stress "${CMAKE_CURRENT_SOURCE_DIR}/platform/common_util/tests/test_kv_store.c")
    add_subdirectory(tests)
else()
    enable_testing()
    add_executable(test_doom_app apps/doom/tests/test_doom_app.c)
    target_link_libraries(test_doom_app PRIVATE
        phon_core
        phon_platform_sim
        phon_bsp
        "phon_board_${PHON_BOARD}"
        m
    )
    target_include_directories(test_doom_app PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/apps/doom/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/apps/doom/engine/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/sim/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/services/include"
    )
    phon_harden_packages(test_doom_app)
    add_test(NAME test_doom_app COMMAND test_doom_app)

    add_executable(phon_doom_sim apps/doom/tests/phon_doom_sim.c)
    target_link_libraries(phon_doom_sim PRIVATE
        phon_core
        phon_platform_sim
        phon_bsp
        "phon_board_${PHON_BOARD}"
        m
    )
    target_include_directories(phon_doom_sim PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/apps/doom/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/apps/doom/engine/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/sim/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/services/include"
    )
    phon_harden_packages(phon_doom_sim)
endif()

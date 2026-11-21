cmake_minimum_required(VERSION 3.18)

# Haylou S40 (JieLi JL7083F6 / br50) Modular Open Firmware
#
# 7-Layer acyclic package architecture:
#   platform/hal  (Layer 0: pure C11 HAL INTERFACE contract)
#   platform/sim  (Mode A: deterministic host simulator backend)
#   platform/br50 (Mode B: JL7083F6 silicon + P11 q32s backend)
#   bsp           (Layer 1: board support, pins, ADKEY, safe LED probe)
#   drivers       (Layer 2: ICM-42607-P IMU + INT1 auto-probe)
#   dsp           (Layer 3: pure-math PEQ, SOS, 16-cue synth, 3D gestures)
#   services      (Layer 4: dual-bank OTA, ANC, audio router, BT, sleep, CLI)
#   proto         (Layer 5: self-contained GATT v1 wire spec & dispatcher)
#   app           (Layer 6: headset application state machine)

project(s40_firmware VERSION 2.0.0 LANGUAGES C ASM)

option(S40_TARGET_BR50       "Build for JL7083F6 br50 / pi32v2 silicon"    OFF)
option(S40_ENABLE_SANITIZERS "Enable ASan + UBSan in host verification mode" ON)
option(S40_AUDIO_TRACE       "Build BR50 audio and RTOS profiling probes" OFF)

if(CMAKE_SYSTEM_PROCESSOR STREQUAL "pi32v2")
    set(S40_TARGET_BR50 ON)
endif()

if(S40_TARGET_BR50)
    add_compile_options(-flto)
elseif(S40_AUDIO_TRACE)
    message(FATAL_ERROR "S40_AUDIO_TRACE requires a BR50 build")
endif()

include(cmake/s40_package.cmake)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Layer 0 — Pure C11 HAL contract + selected platform backend
add_subdirectory(platform/hal)
if(S40_TARGET_BR50)
    add_subdirectory(platform/br50)
    set(S40_PLATFORM_BACKEND s40_platform_br50)
else()
    add_subdirectory(platform/sim)
    set(S40_PLATFORM_BACKEND s40_platform_sim)
endif()

# Layers 1..6 — Strict upward-only dependency order
add_subdirectory(bsp)
add_subdirectory(drivers)
add_subdirectory(dsp)
add_subdirectory(services)
add_subdirectory(proto)
add_subdirectory(app)

# Enforce -Wall -Wextra -Werror (+ ASan/UBSan in Mode A) across all packages
s40_harden_packages(
    ${S40_PLATFORM_BACKEND}
    s40_bsp
    s40_drivers
    s40_dsp
    s40_services
    s40_proto
    s40_app
)

# Mode A (Host CTest suite) vs Mode B (JL7083F6 ELF + .ufw + .s40ota pipeline)
if(NOT S40_TARGET_BR50)
    enable_testing()
    add_subdirectory(tests)
else()
    include(cmake/br50_firmware.cmake)
endif()

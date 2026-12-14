# CMake Cross-Toolchain File for JieLi JL7083F6 (JL708N / br50)
# Target ISA: Dual-core 32-bit q32DSP (pi32v2 r3 + single-precision FPU +fprev1)
#
# Zero-PII & Out-of-Tree: Resolves PI32V2_TOOLCHAIN_DIR from CMake cache,
# environment variable, /opt/jieli/pi32v2 (container), or ../.agent-tmp/toolchain.

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR pi32v2)

# Bare-metal LTO bitcode compiler: skip host executable link in try_compile()
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

if(NOT DEFINED PI32V2_TOOLCHAIN_DIR OR "${PI32V2_TOOLCHAIN_DIR}" STREQUAL "")
    if(DEFINED ENV{PHON_TOOLCHAIN_DIR} AND NOT "$ENV{PHON_TOOLCHAIN_DIR}" STREQUAL "")
        set(PI32V2_TOOLCHAIN_DIR "$ENV{PHON_TOOLCHAIN_DIR}")
    elseif(DEFINED ENV{PI32V2_TOOLCHAIN_DIR} AND NOT "$ENV{PI32V2_TOOLCHAIN_DIR}" STREQUAL "")
        set(PI32V2_TOOLCHAIN_DIR "$ENV{PI32V2_TOOLCHAIN_DIR}")
    elseif(EXISTS "/opt/jieli/pi32v2/bin/clang")
        set(PI32V2_TOOLCHAIN_DIR "/opt/jieli/pi32v2")
    else()
        get_filename_component(_PHON_WS_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
        if(EXISTS "${_PHON_WS_ROOT}/_archive/toolchain/jieli/pi32v2/bin/clang")
            set(PI32V2_TOOLCHAIN_DIR "${_PHON_WS_ROOT}/_archive/toolchain/jieli/pi32v2")
        elseif(EXISTS "${_PHON_WS_ROOT}/.agent-tmp/toolchain/jieli/pi32v2/bin/clang")
            set(PI32V2_TOOLCHAIN_DIR "${_PHON_WS_ROOT}/.agent-tmp/toolchain/jieli/pi32v2")
        endif()
    endif()
endif()

if(NOT EXISTS "${PI32V2_TOOLCHAIN_DIR}/bin/clang")
    message(FATAL_ERROR
        "JieLi pi32v2 toolchain not found (PI32V2_TOOLCHAIN_DIR='${PI32V2_TOOLCHAIN_DIR}'). "
        "Run ./tools/setup_toolchain.sh first.")
endif()

set(PI32V2_TOOLCHAIN_DIR "${PI32V2_TOOLCHAIN_DIR}" CACHE PATH "JieLi pi32v2 root" FORCE)
set(PI32V2_LTO_WRAPPER   "${PI32V2_TOOLCHAIN_DIR}/bin/lto-wrapper" CACHE FILEPATH "" FORCE)
set(PI32V2_OBJCOPY       "${PI32V2_TOOLCHAIN_DIR}/bin/objcopy"     CACHE FILEPATH "" FORCE)
set(PI32V2_OBJDUMP       "${PI32V2_TOOLCHAIN_DIR}/bin/objdump"     CACHE FILEPATH "" FORCE)
set(PI32V2_OBJSIZEDUMP   "${PI32V2_TOOLCHAIN_DIR}/bin/objsizedump" CACHE FILEPATH "" FORCE)
set(PI32V2_SYS_LIB_DIR   "${PI32V2_TOOLCHAIN_DIR}/lib/r3-large"    CACHE PATH "" FORCE)
set(PI32V2_SYS_INC_DIR   "${PI32V2_TOOLCHAIN_DIR}/include"         CACHE PATH "" FORCE)

set(CMAKE_C_COMPILER   "${PI32V2_TOOLCHAIN_DIR}/bin/clang")
set(CMAKE_CXX_COMPILER "${PI32V2_TOOLCHAIN_DIR}/bin/clang++")
set(CMAKE_ASM_COMPILER "${PI32V2_TOOLCHAIN_DIR}/bin/clang")
set(CMAKE_AR           "${PI32V2_TOOLCHAIN_DIR}/bin/lto-ar")
set(CMAKE_RANLIB       ":")

set(CMAKE_C_COMPILER_TARGET   pi32v2)
set(CMAKE_CXX_COMPILER_TARGET pi32v2)
set(CMAKE_ASM_COMPILER_TARGET pi32v2)

set(_PI32V2_COMMON_FLAGS
    "-target pi32v2 -mcpu=r3 -integrated-as -Oz -g -fno-common -fallow-pointer-null -fprefer-gnu-section -Wno-shift-negative-value -Wno-invalid-noreturn -Wframe-larger-than=512 -mllvm -pi32v2-large-program=true -fms-extensions -fdiscrete-bitfield-abi -isystem ${PI32V2_SYS_INC_DIR}"
)

set(CMAKE_C_FLAGS_INIT   "${_PI32V2_COMMON_FLAGS}")
set(CMAKE_CXX_FLAGS_INIT "${_PI32V2_COMMON_FLAGS}")
set(CMAKE_ASM_FLAGS_INIT "${_PI32V2_COMMON_FLAGS}")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

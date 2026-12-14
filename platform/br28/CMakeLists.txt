# platform/br28/CMakeLists.txt — JieLi JL701N (br28 / pi32v2 r3 +fprev1) Backend
#
# Compiled ONLY when PHON_TARGET_BR28=ON. References the JL701N SDK strictly
# read-only when present; requires zero edits to the vendor tree.

if((NOT DEFINED JIELI_BR28_SDK_ROOT OR "${JIELI_BR28_SDK_ROOT}" STREQUAL "") AND DEFINED JIELI_BR28_SDK_DIR AND NOT "${JIELI_BR28_SDK_DIR}" STREQUAL "")
    set(JIELI_BR28_SDK_ROOT "${JIELI_BR28_SDK_DIR}")
endif()
if(NOT DEFINED JIELI_BR28_SDK_ROOT OR "${JIELI_BR28_SDK_ROOT}" STREQUAL "")
    if(DEFINED ENV{JIELI_BR28_SDK_DIR} AND NOT "$ENV{JIELI_BR28_SDK_DIR}" STREQUAL "")
        set(JIELI_BR28_SDK_ROOT "$ENV{JIELI_BR28_SDK_DIR}")
    elseif(DEFINED ENV{JIELI_BR28_SDK_ROOT} AND NOT "$ENV{JIELI_BR28_SDK_ROOT}" STREQUAL "")
        set(JIELI_BR28_SDK_ROOT "$ENV{JIELI_BR28_SDK_ROOT}")
    elseif(EXISTS "/sdk-br28/cpu/br28/sdk_ld.c")
        set(JIELI_BR28_SDK_ROOT "/sdk-br28")
    else()
        get_filename_component(_PHON_WS_UP "${CMAKE_SOURCE_DIR}/../../.." ABSOLUTE)
        if(EXISTS "${_PHON_WS_UP}/git-repos/jieli-gitlab/JL-Studio/jl701n_le_audio_2.0.0/SDK/cpu/br28/sdk_ld.c")
            set(JIELI_BR28_SDK_ROOT "${_PHON_WS_UP}/git-repos/jieli-gitlab/JL-Studio/jl701n_le_audio_2.0.0/SDK")
        endif()
    endif()
endif()

add_library(phon_platform_br28 STATIC
    src/br28_board_bus.c
    src/br28_flash_crypto.c
    src/br28_audio_bt_usb.c
    src/br28_startup.c
)

target_include_directories(phon_platform_br28 PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(phon_platform_br28 PUBLIC
    phon_hal
    phon_common_util
    phon_board
)

target_compile_definitions(phon_platform_br28 PRIVATE
    CONFIG_CPU_BR28=1
    __GCC_PI32V2__=1
    PHON_PLATFORM_BR28=1
)

if(EXISTS "${JIELI_BR28_SDK_ROOT}/cpu/br28/sdk_ld.c")
    set(JIELI_BR28_SDK_ROOT "${JIELI_BR28_SDK_ROOT}" CACHE PATH "Read-only JL701N (br28) SDK root" FORCE)
    target_compile_definitions(phon_platform_br28 PRIVATE PHON_BR28_HAS_SDK=1)
    target_include_directories(phon_platform_br28 SYSTEM PRIVATE
        "${JIELI_BR28_SDK_ROOT}/interface/driver/cpu/br28"
    )
endif()

target_compile_features(phon_platform_br28 PUBLIC c_std_11)

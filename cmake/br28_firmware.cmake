# cmake/br28_firmware.cmake
#
# JL701N (br28 / pi32v2 r3 +fprev1) Skeleton Cross-Compilation & Link Pipeline
#
# Invoked from root CMakeLists.txt ONLY when S40_TARGET_BR28=ON.
# Verifies that the 3-layer stack (core + board + platform/br28) compiles and
# links cleanly for JL701N (640 KB SRAM 0x100000..0x1A0000, XIP 0x6000120).

message(STATUS "Building OpenFW JL701N (br28 / pi32v2 r3 +fprev1) skeleton")
message(STATUS "  Toolchain     : ${PI32V2_TOOLCHAIN_DIR}")
if(DEFINED JIELI_BR28_SDK_ROOT AND EXISTS "${JIELI_BR28_SDK_ROOT}/cpu/br28/sdk_ld.c")
    message(STATUS "  Read-only SDK : ${JIELI_BR28_SDK_ROOT}")
else()
    message(STATUS "  Read-only SDK : not attached (standalone HAL skeleton mode)")
endif()

set(S40_BR28_LD      "${CMAKE_CURRENT_SOURCE_DIR}/platform/br28/ld/br28_minimal.ld")
set(S40_BR28_USED    "${CMAKE_CURRENT_BINARY_DIR}/br28_used_list.used")
set(S40_BR28_OUT_ELF "${CMAKE_CURRENT_BINARY_DIR}/s40_br28_skeleton.elf")
set(S40_BR28_OUT_MAP "${CMAKE_CURRENT_BINARY_DIR}/s40_br28_skeleton.map")
set(S40_BR28_SEGS    "${CMAKE_CURRENT_BINARY_DIR}/segment_list.txt")

file(WRITE "${S40_BR28_USED}" "_start\napp_main\n")

add_custom_command(
    OUTPUT "${S40_BR28_OUT_ELF}" "${S40_BR28_OUT_MAP}" "${S40_BR28_SEGS}"
    COMMAND "${PI32V2_LTO_WRAPPER}"
            -o "${S40_BR28_OUT_ELF}"
            --plugin-opt=mcpu=r3
            --plugin-opt=-mattr=+fprev1
            --plugin-opt=-pi32v2-large-program=true
            --plugin-opt=-used-symbol-file=${S40_BR28_USED}
            --sort-common
            --gc-sections
            --start-group
            $<TARGET_LINKER_FILE:s40_platform_br28>
            $<TARGET_LINKER_FILE:s40_app>
            $<TARGET_LINKER_FILE:s40_proto>
            $<TARGET_LINKER_FILE:s40_services>
            $<TARGET_LINKER_FILE:s40_dsp>
            $<TARGET_LINKER_FILE:s40_drivers>
            $<TARGET_LINKER_FILE:s40_bsp>
            $<TARGET_LINKER_FILE:${S40_BOARD_TARGET}>
            $<TARGET_LINKER_FILE:s40_common_util>
            --end-group
            -T "${S40_BR28_LD}"
            -M=${S40_BR28_OUT_MAP}
            -L "${PI32V2_SYS_LIB_DIR}"
            "${PI32V2_SYS_LIB_DIR}/libm.a"
            "${PI32V2_SYS_LIB_DIR}/libc.a"
            "${PI32V2_SYS_LIB_DIR}/libm.a"
            "${PI32V2_SYS_LIB_DIR}/libcompiler-rt.a"
    COMMAND "${PI32V2_OBJDUMP}" -section-headers -address-mask=0x7ffffff "${S40_BR28_OUT_ELF}" > "${S40_BR28_SEGS}"
    DEPENDS
        s40_platform_br28 s40_app s40_proto s40_services s40_dsp s40_drivers
        s40_bsp ${S40_BOARD_TARGET} s40_common_util
        "${S40_BR28_LD}" "${S40_BR28_USED}"
    COMMAND_EXPAND_LISTS
    COMMENT "Linking JL701N (br28 / pi32v2 r3 +fprev1) s40_br28_skeleton.elf"
    VERBATIM
)

add_custom_target(s40_br28_skeleton ALL DEPENDS "${S40_BR28_OUT_ELF}" "${S40_BR28_SEGS}")

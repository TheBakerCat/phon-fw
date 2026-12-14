# cmake/br28_firmware.cmake
#
# JL701N (br28 / pi32v2 r3 +fprev1) Skeleton Cross-Compilation & Link Pipeline
#
# Invoked from root CMakeLists.txt ONLY when PHON_TARGET_BR28=ON.
# Verifies that the 3-layer stack (core + board + platform/br28) compiles and
# links cleanly for JL701N (640 KB SRAM 0x100000..0x1A0000, XIP 0x6000120).

message(STATUS "Building Phon JL701N (br28 / pi32v2 r3 +fprev1) skeleton")
message(STATUS "  Toolchain     : ${PI32V2_TOOLCHAIN_DIR}")
if(DEFINED JIELI_BR28_SDK_ROOT AND EXISTS "${JIELI_BR28_SDK_ROOT}/cpu/br28/sdk_ld.c")
    message(STATUS "  Read-only SDK : ${JIELI_BR28_SDK_ROOT}")
else()
    message(STATUS "  Read-only SDK : not attached (standalone HAL skeleton mode)")
endif()

set(PHON_BR28_LD      "${CMAKE_CURRENT_SOURCE_DIR}/platform/br28/ld/br28_minimal.ld")
set(PHON_BR28_USED    "${CMAKE_CURRENT_BINARY_DIR}/br28_used_list.used")
set(PHON_BR28_OUT_ELF "${CMAKE_CURRENT_BINARY_DIR}/phon-fw-br28.elf")
set(PHON_BR28_OUT_MAP "${CMAKE_CURRENT_BINARY_DIR}/phon-fw-br28.map")
set(PHON_BR28_SEGS    "${CMAKE_CURRENT_BINARY_DIR}/segment_list.txt")

file(WRITE "${PHON_BR28_USED}" "_start\napp_main\n")

add_custom_command(
    OUTPUT "${PHON_BR28_OUT_ELF}" "${PHON_BR28_OUT_MAP}" "${PHON_BR28_SEGS}"
    COMMAND "${PI32V2_LTO_WRAPPER}"
            -o "${PHON_BR28_OUT_ELF}"
            --plugin-opt=mcpu=r3
            --plugin-opt=-mattr=+fprev1
            --plugin-opt=-pi32v2-large-program=true
            --plugin-opt=-used-symbol-file=${PHON_BR28_USED}
            --sort-common
            --gc-sections
            --start-group
            $<TARGET_LINKER_FILE:phon_platform_br28>
            $<TARGET_LINKER_FILE:phon_app>
            $<TARGET_LINKER_FILE:phon_fw_proto>
            $<TARGET_LINKER_FILE:phon_services>
            $<TARGET_LINKER_FILE:phon_dsp>
            $<TARGET_LINKER_FILE:phon_drivers>
            $<TARGET_LINKER_FILE:phon_bsp>
            $<TARGET_LINKER_FILE:${PHON_BOARD_TARGET}>
            $<TARGET_LINKER_FILE:phon_common_util>
            --end-group
            -T "${PHON_BR28_LD}"
            -M=${PHON_BR28_OUT_MAP}
            -L "${PI32V2_SYS_LIB_DIR}"
            "${PI32V2_SYS_LIB_DIR}/libm.a"
            "${PI32V2_SYS_LIB_DIR}/libc.a"
            "${PI32V2_SYS_LIB_DIR}/libm.a"
            "${PI32V2_SYS_LIB_DIR}/libcompiler-rt.a"
    COMMAND "${PI32V2_OBJDUMP}" -section-headers -address-mask=0x7ffffff "${PHON_BR28_OUT_ELF}" > "${PHON_BR28_SEGS}"
    DEPENDS
        phon_platform_br28 phon_app phon_fw_proto phon_services phon_dsp phon_drivers
        phon_bsp ${PHON_BOARD_TARGET} phon_common_util
        "${PHON_BR28_LD}" "${PHON_BR28_USED}"
    COMMAND_EXPAND_LISTS
    COMMENT "Linking JL701N (br28 / pi32v2 r3 +fprev1) phon-fw-br28.elf"
    VERBATIM
)

add_custom_target(phon-fw-br28 ALL DEPENDS "${PHON_BR28_OUT_ELF}" "${PHON_BR28_SEGS}")

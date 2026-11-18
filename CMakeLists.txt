cmake_minimum_required(VERSION 3.20)

# Haylou S40 (JieLi JL7083F6 / JL708N / br50) Clean-Slate Open Firmware
#
# Dual-Mode Build System:
#   Mode A (Default Host Verification):
#     cmake -B build-host -GNinja && ctest --test-dir build-host --output-on-failure
#     Compiles all 4 firmware subsystems + unit & full-stack integration tests natively
#     with -DS40_HOST_TEST=1 -fsanitize=address,undefined -Wall -Wextra -Werror.
#
#   Mode B (Target JL7083F6 / br50 / pi32v2 r3 + +fprev1 LTO Firmware):
#     cmake -B build-br50 -GNinja -DS40_TARGET_BR50=ON \
#           -DCMAKE_TOOLCHAIN_FILE=cmake/pi32v2-toolchain.cmake && ninja -C build-br50
#     Preprocesses ld/s40_sdk_ld.c -> build-br50/s40_sdk.ld (leaving jieli-gitlab 100%
#     untouched!), links ONLY the pruned essential .a archives (ZERO rcsp_stack.a,
#     ZERO update.a, ZERO SomatosensoryControl.a, ZERO lib_eq_design_coeff.a, ZERO
#     SpatialAudio.a), extracts app.bin, and packs s40_custom.ufw + s40_custom.s40ota!

project(s40_firmware VERSION 1.0.0 LANGUAGES C ASM)

option(S40_TARGET_BR50 "Build target JL7083F6 (br50 / pi32v2) firmware image" OFF)
option(S40_ENABLE_SANITIZERS "Enable ASan + UBSan in host verification mode" ON)

if(CMAKE_SYSTEM_PROCESSOR STREQUAL "pi32v2")
    set(S40_TARGET_BR50 ON)
endif()

find_package(Python3 REQUIRED COMPONENTS Interpreter)

# -----------------------------------------------------------------------------
# Subsystem Source Inventory (4 Clean-Slate Firmware Subsystems)
# -----------------------------------------------------------------------------
set(S40_BSP_OTA_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/src/boot_and_bsp/app_main.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/boot_and_bsp/s40_bsp.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/boot_and_bsp/s40_usb_console.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/boot_and_bsp/s40_dualbank_ota.c"
)

set(S40_BT_GATT_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/src/bt_and_gatt/s40_bt_manager.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/bt_and_gatt/s40_gatt_server.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/bt_and_gatt/s40_le_audio_auracast.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/bt_and_gatt/s40_battery.c"
)

set(S40_AUDIO_EQ_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/src/audio_and_eq/s40_hw_eq_direct.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/audio_and_eq/s40_audio_pipeline.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/audio_and_eq/s40_anc_controller.c"
)

set(S40_P11_IMU_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/src/p11_and_imu/s40_icm42607p.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/p11_and_imu/s40_head_gestures.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/p11_and_imu/s40_smart_sleep.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/p11_and_imu/p11_wom_overlay.c"
)

set(S40_ALL_FW_SOURCES
    ${S40_BSP_OTA_SOURCES}
    ${S40_BT_GATT_SOURCES}
    ${S40_AUDIO_EQ_SOURCES}
    ${S40_P11_IMU_SOURCES}
)

# =============================================================================
# MODE A: Native Host Verification (macOS / Linux + ASan/UBSan + CTest)
# =============================================================================
if(NOT S40_TARGET_BR50)
    enable_testing()

    set(S40_HOST_WARN_FLAGS -Wall -Wextra -Werror)
    set(S40_HOST_SAN_FLAGS "")
    if(S40_ENABLE_SANITIZERS)
        set(S40_HOST_SAN_FLAGS -fsanitize=address,undefined -fno-omit-frame-pointer)
    endif()

    # Object library compiling all 15 firmware .c files together with strict warnings
    add_library(s40_fw_host_objs OBJECT ${S40_ALL_FW_SOURCES})
    target_include_directories(s40_fw_host_objs PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    target_compile_features(s40_fw_host_objs PUBLIC c_std_11)
    target_compile_definitions(s40_fw_host_objs PUBLIC S40_HOST_TEST=1)
    target_compile_options(s40_fw_host_objs PUBLIC ${S40_HOST_WARN_FLAGS} ${S40_HOST_SAN_FLAGS} -g -O1)

    function(s40_add_host_c_test target_name test_src)
        add_executable(${target_name} "${test_src}" $<TARGET_OBJECTS:s40_fw_host_objs>)
        target_include_directories(${target_name} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/include")
        target_compile_features(${target_name} PRIVATE c_std_11)
        target_compile_definitions(${target_name} PRIVATE S40_HOST_TEST=1 ${ARGN})
        target_compile_options(${target_name} PRIVATE ${S40_HOST_WARN_FLAGS} ${S40_HOST_SAN_FLAGS} -g -O1)
        target_link_options(${target_name} PRIVATE ${S40_HOST_SAN_FLAGS})
        if(UNIX AND NOT APPLE)
            target_link_libraries(${target_name} PRIVATE m)
        endif()
        add_test(NAME ${target_name} COMMAND ${target_name} WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
    endfunction()

    # 1. Subsystem Unit Tests (linked against unified 4-subsystem object set)
    s40_add_host_c_test(test_ota_rescue         "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ota_rescue.c")
    s40_add_host_c_test(test_gatt_proto         "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_gatt_proto.c")
    s40_add_host_c_test(test_hw_eq_sos          "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_hw_eq_sos.c")
    s40_add_host_c_test(test_imu_gestures_sleep "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_imu_gestures_sleep.c")

    # 2. Unified 4-Subsystem End-to-End Firmware Integration Test
    s40_add_host_c_test(test_full_fw_integration "${CMAKE_CURRENT_SOURCE_DIR}/cmake/s40_full_integration_test.c")

    # 3. Python Plaintext stream.bin Compiler & Native JLFS/UFW/OTA Packer Tests
    add_test(
        NAME test_stream_bin_verify
        COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/compile_stream_bin.py" --verify
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    )
    add_test(
        NAME test_pack_and_stream
        COMMAND "${Python3_EXECUTABLE}" -m unittest discover -s "${CMAKE_CURRENT_SOURCE_DIR}/tests" -p "test_*.py" -v
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    )

# =============================================================================
# MODE B: Target JL7083F6 (br50 / pi32v2 r3 + +fprev1 LTO) Firmware Build
# =============================================================================
else()
    if(NOT DEFINED JIELI_SDK_ROOT OR "${JIELI_SDK_ROOT}" STREQUAL "")
        if(DEFINED ENV{JIELI_SDK_ROOT} AND NOT "$ENV{JIELI_SDK_ROOT}" STREQUAL "")
            set(JIELI_SDK_ROOT "$ENV{JIELI_SDK_ROOT}")
        elseif(EXISTS "/sdk/cpu/br50/sdk_ld.c")
            set(JIELI_SDK_ROOT "/sdk")
        else()
            get_filename_component(_WS_UP "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
            if(EXISTS "${_WS_UP}/git-repos/jieli-gitlab/ai_test/jl708n/SDK/cpu/br50/sdk_ld.c")
                set(JIELI_SDK_ROOT "${_WS_UP}/git-repos/jieli-gitlab/ai_test/jl708n/SDK")
            endif()
        endif()
    endif()

    if(NOT EXISTS "${JIELI_SDK_ROOT}/cpu/br50/sdk_ld.c")
        message(FATAL_ERROR
            "Read-only JieLi JL708N SDK not found at JIELI_SDK_ROOT='${JIELI_SDK_ROOT}'. "
            "Pass -DJIELI_SDK_ROOT=<path/to/ai_test/jl708n/SDK>.")
    endif()

    message(STATUS "Building Haylou S40 JL7083F6 (br50 / pi32v2) firmware")
    message(STATUS "  Read-only SDK : ${JIELI_SDK_ROOT}")
    message(STATUS "  Toolchain     : ${PI32V2_TOOLCHAIN_DIR}")

    set(S40_BR50_DEFINES
        -DCONFIG_RELEASE_ENABLE
        -DCONFIG_CPU_BR50
        -D__GCC_PI32V2__
        -DCONFIG_UCOS_ENABLE
        -DCONFIG_EQ_SUPPORT_ASYNC
        -DEQ_CORE_V1
        -DAAC_DEC_IN_MASK
        -DCONFIG_AAC_CODEC_FFT_USE_MUTEX
        -DCONFIG_MMU_ENABLE
        -DCONFIG_SBC_CODEC_HW
        -DCONFIG_MSBC_CODEC_HW
        -DCONFIG_AUDIO_ONCHIP
        -DCONFIG_MEDIA_NEW_ENABLE
        -DCONFIG_NEW_BREDR_ENABLE
        -DCONFIG_NEW_MODEM_ENABLE
        -DCONFIG_NEW_ECC_ENABLE
        -DCONFIG_EFFECT_CORE_V2_ENABLE
        -DEXPORT_CONFIG_USB_ENABLE=1
        -DEXPORT_LE_AUDIO_SUPPORT=1
        -DEXPORT_PLATFORM_ANC_ENABLE=1
        -DEXPORT_PLATFORM_ICSD_ENABLE=1
        -DEXPORT_PLATFORM_HW_MATH_VERSION=2
        -DVFS_ENABLE=1
        -DFS_VERSION=0x020001
        -DSDFILE_VERSION=0x020000
        -DEVENT_HANDLER_NUM_CONFIG=2
        -DEVENT_TOUCH_ENABLE_CONFIG=0
        -DEVENT_POOL_SIZE_CONFIG=256
        -DTIMER_POOL_NUM_CONFIG=15
        -DVM_MAX_SIZE_CONFIG=16384
        -DVM_ITEM_MAX_NUM=256
        -DTCFG_THIRD_PARTY_PROTOCOLS_ENABLE=0
        -DTCFG_BT_SUPPORT_SPP=0
        -DTCFG_USER_TWS_ENABLE=0
        -DTCFG_USER_BLE_ENABLE=1
        -DANC_DUT_MIC_CMP_GAIN_ENABLE=0
    )

    set(S40_BR50_INCLUDES
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/cmake/br50_shim"
        "${CMAKE_CURRENT_SOURCE_DIR}/ld"
        "${JIELI_SDK_ROOT}/interface"
        "${JIELI_SDK_ROOT}/interface/driver"
        "${JIELI_SDK_ROOT}/interface/driver/device"
        "${JIELI_SDK_ROOT}/interface/driver/utils"
        "${JIELI_SDK_ROOT}/interface/driver/cpu/br50"
        "${JIELI_SDK_ROOT}/interface/driver/cpu/periph"
        "${JIELI_SDK_ROOT}/interface/media"
        "${JIELI_SDK_ROOT}/interface/media/cpu/br50"
        "${JIELI_SDK_ROOT}/interface/media/framework/include"
        "${JIELI_SDK_ROOT}/interface/media/cvp"
        "${JIELI_SDK_ROOT}/interface/lib_config/earphone"
        "${JIELI_SDK_ROOT}/interface/system"
        "${JIELI_SDK_ROOT}/interface/system/generic"
        "${JIELI_SDK_ROOT}/interface/system/device"
        "${JIELI_SDK_ROOT}/interface/system/math/cpu/br50"
        "${JIELI_SDK_ROOT}/interface/btctrler"
        "${JIELI_SDK_ROOT}/interface/btctrler/port/br50"
        "${JIELI_SDK_ROOT}/interface/btstack"
        "${JIELI_SDK_ROOT}/interface/btstack/third_party/common"
        "${JIELI_SDK_ROOT}/interface/btstack/third_party/le_audio"
        "${JIELI_SDK_ROOT}/interface/btstack/third_party/broadcast"
        "${JIELI_SDK_ROOT}/interface/utils"
        "${JIELI_SDK_ROOT}/interface/utils/generic"
        "${JIELI_SDK_ROOT}/interface/utils/device"
        "${JIELI_SDK_ROOT}/interface/utils/fs"
        "${JIELI_SDK_ROOT}/interface/utils/math"
        "${JIELI_SDK_ROOT}/cpu"
        "${JIELI_SDK_ROOT}/cpu/br50"
        "${JIELI_SDK_ROOT}/audio"
        "${JIELI_SDK_ROOT}/audio/cpu/br50"
        "${JIELI_SDK_ROOT}/audio/common"
        "${JIELI_SDK_ROOT}/audio/anc"
        "${JIELI_SDK_ROOT}/audio/effect"
        "${JIELI_SDK_ROOT}/audio/interface/include"
        "${JIELI_SDK_ROOT}/audio/framework/include"
        "${JIELI_SDK_ROOT}/apps/common"
        "${JIELI_SDK_ROOT}/apps/common/clock_manager"
        "${JIELI_SDK_ROOT}/apps/common/include"
        "${JIELI_SDK_ROOT}/apps/common/config/include"
        "${JIELI_SDK_ROOT}/apps/common/device"
        "${JIELI_SDK_ROOT}/apps/common/device/sensor"
        "${JIELI_SDK_ROOT}/apps/common/device/usb"
        "${JIELI_SDK_ROOT}/apps/common/device/usb/device"
        "${JIELI_SDK_ROOT}/apps/common/device/key"
        "${JIELI_SDK_ROOT}/apps/earphone/include"
        "${JIELI_SDK_ROOT}/apps/earphone/board/br50"
    )

    # Minimal open SDK glue sources (strictly read-only references; .o emitted in build-br50/)
    set(S40_SDK_GLUE_SOURCES
        "${JIELI_SDK_ROOT}/cpu/br50/setup.c"
        "${JIELI_SDK_ROOT}/cpu/br50/overlay_code.c"
        "${JIELI_SDK_ROOT}/cpu/br50/power/power_config.c"
        "${JIELI_SDK_ROOT}/cpu/br50/power/power_app.c"
        "${JIELI_SDK_ROOT}/cpu/br50/power/key_wakeup.c"
        "${JIELI_SDK_ROOT}/cpu/br50/charge/charge.c"
        "${JIELI_SDK_ROOT}/cpu/br50/charge/charge_config.c"
        "${JIELI_SDK_ROOT}/cpu/config/lib_power_config.c"
        "${JIELI_SDK_ROOT}/audio/cpu/br50/audio_accelerator/hw_fft.c"
        "${JIELI_SDK_ROOT}/apps/common/clock_manager/clock_manager.c"
        "${JIELI_SDK_ROOT}/apps/earphone/log_config/lib_driver_config.c"
        "${JIELI_SDK_ROOT}/apps/earphone/sdk_version.z.S"
        "${CMAKE_CURRENT_SOURCE_DIR}/cmake/br50_shim/s40_sdk_link_glue.c"
    )

    add_library(s40_br50_objs OBJECT ${S40_ALL_FW_SOURCES} ${S40_SDK_GLUE_SOURCES})
    target_include_directories(s40_br50_objs PRIVATE ${S40_BR50_INCLUDES})
    target_compile_definitions(s40_br50_objs PRIVATE ${S40_BR50_DEFINES})
    set_source_files_properties(
        "${JIELI_SDK_ROOT}/cpu/br50/setup.c"
        PROPERTIES COMPILE_DEFINITIONS "exception_analyze_user_callback=sdk_unused_exception_cb"
    )
    set_source_files_properties(
        "${CMAKE_CURRENT_SOURCE_DIR}/src/audio_and_eq/s40_hw_eq_direct.c"
        PROPERTIES COMPILE_DEFINITIONS "eq_get_AllpassCoeff=s40_host_eq_get_AllpassCoeff"
    )

    # Pruned essential static archives ONLY:
    # ZERO rcsp_stack.a, ZERO update.a, ZERO SomatosensoryControl.a,
    # ZERO lib_eq_design_coeff.a, ZERO SpatialAudio.a / 3DSpatial.a / spatial_*.a!
    set(S40_PRUNED_SDK_LIBS
        "${JIELI_SDK_ROOT}/cpu/br50/liba/cpu.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/system.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/device.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/btctrler.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/btstack.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/bt_hash_enc.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/le_audio_profile.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_lc3_codec.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_ldac_dec.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_bt_aac_dec_rom_ext.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/sbc_eng_lib.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_sbc_msbc.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_jl_codec_common.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_limiter.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_gain_mix.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_iir_filter.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_resample_cal.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_resample_fast_cal.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_advaudio_plc.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_esco_audio_plc.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/aec.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/math_fast_func.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/media.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/vm.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/crypto_toolbox_Osize.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/cbuf.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/lbuf.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/printf.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/ascii.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/fs.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/cfg_tool.a"
    )

    set(S40_GEN_USED "${CMAKE_CURRENT_BINARY_DIR}/s40_used_list.used")
    set(S40_GEN_LD   "${CMAKE_CURRENT_BINARY_DIR}/s40_sdk.ld")
    set(S40_OUT_ELF  "${CMAKE_CURRENT_BINARY_DIR}/s40_sdk.elf")
    set(S40_OUT_MAP  "${CMAKE_CURRENT_BINARY_DIR}/s40_sdk.map")
    set(S40_OUT_LST  "${CMAKE_CURRENT_BINARY_DIR}/s40_sdk.lst")
    set(S40_APP_BIN  "${CMAKE_CURRENT_BINARY_DIR}/app.bin")
    set(S40_OUT_UFW  "${CMAKE_CURRENT_BINARY_DIR}/s40_custom.ufw")
    set(S40_OUT_OTA  "${CMAKE_CURRENT_BINARY_DIR}/s40_custom.s40ota")

    set(S40_INC_ARGS "")
    foreach(_inc IN LISTS S40_BR50_INCLUDES)
        list(APPEND S40_INC_ARGS "-I${_inc}")
    endforeach()

    # 1. Preprocess ld/s40_used_list.c & ld/s40_sdk_ld.c into build-br50/
    add_custom_command(
        OUTPUT "${S40_GEN_USED}" "${S40_GEN_LD}"
        COMMAND "${CMAKE_C_COMPILER}" -target pi32v2 -mcpu=r3 ${S40_BR50_DEFINES} ${S40_INC_ARGS}
                -D__LD__ -E -P "${CMAKE_CURRENT_SOURCE_DIR}/ld/s40_used_list.c" -o "${S40_GEN_USED}"
        COMMAND "${CMAKE_C_COMPILER}" -target pi32v2 -mcpu=r3 ${S40_BR50_DEFINES} ${S40_INC_ARGS}
                -D__LD__ -E -P "${CMAKE_CURRENT_SOURCE_DIR}/ld/s40_sdk_ld.c" -o "${S40_GEN_LD}"
        DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/ld/s40_used_list.c"
                "${CMAKE_CURRENT_SOURCE_DIR}/ld/s40_sdk_ld.c"
        COMMENT "Preprocessing S40 linker script & LTO root list into build-br50/"
        VERBATIM
    )

    # 2. Link s40_sdk.elf via pi32v2 lto-wrapper (r3 + +fprev1 FPU)
    add_custom_command(
        OUTPUT "${S40_OUT_ELF}" "${S40_OUT_MAP}"
        COMMAND "${PI32V2_LTO_WRAPPER}"
                -o "${S40_OUT_ELF}"
                $<TARGET_OBJECTS:s40_br50_objs>
                --plugin-opt=-pi32v2-always-use-itblock=false
                --plugin-opt=-enable-ipra=true
                --plugin-opt=-pi32v2-merge-max-offset=4096
                --plugin-opt=-pi32v2-enable-simd=true
                --plugin-opt=mcpu=r3
                --plugin-opt=-mattr=+fprev1
                --plugin-opt=-global-merge-on-const
                --plugin-opt=-inline-threshold=5
                --plugin-opt=-inline-max-allocated-size=32
                --plugin-opt=-inline-normal-into-special-section=true
                --plugin-opt=-dont-used-symbol-list=malloc,free,sprintf,printf,puts,putchar
                --plugin-opt=-pi32v2-enable-rep-memop
                --plugin-opt=-used-symbol-file=${S40_GEN_USED}
                --plugin-opt=-pi32v2-large-program=true
                --plugin-opt=-floating-point-may-trap=true
                --plugin-opt=-pi32v2-csync-before-rti=true
                --sort-common
                --gc-sections
                --start-group
                ${S40_PRUNED_SDK_LIBS}
                --end-group
                -T "${S40_GEN_LD}"
                -M=${S40_OUT_MAP}
                -L "${PI32V2_SYS_LIB_DIR}"
                "${PI32V2_SYS_LIB_DIR}/libm.a"
                "${PI32V2_SYS_LIB_DIR}/libc.a"
                "${PI32V2_SYS_LIB_DIR}/libm.a"
                "${PI32V2_SYS_LIB_DIR}/libcompiler-rt.a"
        DEPENDS s40_br50_objs $<TARGET_OBJECTS:s40_br50_objs> "${S40_GEN_USED}" "${S40_GEN_LD}"
        COMMAND_EXPAND_LISTS
        COMMENT "Linking JL7083F6 (br50 / pi32v2 r3 +fprev1) s40_sdk.elf"
        VERBATIM
    )

    # 3. Extract sections, run lz4_packet (copied to build-br50/ with +x so /sdk stays :ro), and pack
    set(S40_LZ4_PACKET_SRC "${JIELI_SDK_ROOT}/cpu/br50/tools/lz4_packet")
    set(S40_LZ4_PACKET_BIN "${CMAKE_CURRENT_BINARY_DIR}/lz4_packet")
    add_custom_command(
        OUTPUT "${S40_APP_BIN}" "${S40_OUT_LST}" "${S40_OUT_UFW}" "${S40_OUT_OTA}"
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${S40_LZ4_PACKET_SRC}" "${S40_LZ4_PACKET_BIN}"
        COMMAND chmod +x "${S40_LZ4_PACKET_BIN}"
        COMMAND "${PI32V2_OBJDUMP}" -section-headers -address-mask=0x7ffffff "${S40_OUT_ELF}" > "${CMAKE_CURRENT_BINARY_DIR}/segment_list.txt"
        COMMAND "${PI32V2_OBJDUMP}" -D -address-mask=0x7ffffff -print-imm-hex -mcpu=r3 "${S40_OUT_ELF}" > "${S40_OUT_LST}"
        COMMAND "${PI32V2_OBJCOPY}" -O binary -j .text         "${S40_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/text.bin"
        COMMAND "${PI32V2_OBJCOPY}" -O binary -j .data         "${S40_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/data.bin"
        COMMAND "${PI32V2_OBJCOPY}" -O binary -j .data_code    "${S40_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/data_code.bin"
        COMMAND "${PI32V2_OBJCOPY}" -O binary -j .os_data_code "${S40_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/os_data_code.bin"
        COMMAND "${PI32V2_OBJCOPY}" -O binary -j .data_code_z  "${S40_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/data_code_z.bin"
        COMMAND "${PI32V2_OBJCOPY}" -O binary -j .overlay_init "${S40_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/init.bin"
        COMMAND "${PI32V2_OBJCOPY}" -O binary -j .overlay_aec  "${S40_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/aec.bin"
        COMMAND "${PI32V2_OBJCOPY}" -O binary -j .overlay_aac  "${S40_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/aac.bin"
        COMMAND "${S40_LZ4_PACKET_BIN}"
                -dict "${CMAKE_CURRENT_BINARY_DIR}/text.bin"
                -input "${CMAKE_CURRENT_BINARY_DIR}/data_code_z.bin" 0
                       "${CMAKE_CURRENT_BINARY_DIR}/init.bin" 0
                       "${CMAKE_CURRENT_BINARY_DIR}/aec.bin" 0
                       "${CMAKE_CURRENT_BINARY_DIR}/aac.bin" 0
                -o "${CMAKE_CURRENT_BINARY_DIR}/compress.bin"
        COMMAND "${Python3_EXECUTABLE}" -c
                "from pathlib import Path; d=Path('${CMAKE_CURRENT_BINARY_DIR}'); (d/'app.bin').write_bytes(b''.join((d/f).read_bytes() for f in ('text.bin','data.bin','data_code.bin','os_data_code.bin','compress.bin')))"
        COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/pack_s40_fw.py"
                --app-bin "${S40_APP_BIN}"
                --stream-bin "${CMAKE_CURRENT_SOURCE_DIR}/assets/stream.bin"
                --output-dir "${CMAKE_CURRENT_BINARY_DIR}"
                --output-ufw "${S40_OUT_UFW}"
                --output-ota "${S40_OUT_OTA}"
        DEPENDS "${S40_OUT_ELF}"
                "${CMAKE_CURRENT_SOURCE_DIR}/assets/stream.bin"
                "${CMAKE_CURRENT_SOURCE_DIR}/tools/pack_s40_fw.py"
        COMMENT "Extracting app.bin and packing s40_custom.ufw + s40_custom.s40ota"
        VERBATIM
    )

    add_custom_target(s40_fw ALL DEPENDS "${S40_OUT_UFW}" "${S40_OUT_OTA}")
endif()

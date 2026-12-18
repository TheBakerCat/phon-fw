# cmake/br50_firmware.cmake
#
# Mode B: JL7083F6 / br50 / pi32v2 r3 +fprev1 LTO firmware image pipeline
#
# Invoked from root CMakeLists.txt ONLY when PHON_TARGET_BR50=ON.
# All SDK files are accessed read-only; nothing is written to JIELI_SDK_ROOT.
#
# Outputs (all in CMAKE_BINARY_DIR / build-br50/):
#   phon-fw-jl708n.elf  — linked firmware ELF (pi32v2 / br50)
#   phon-fw-jl708n.lst  — full disassembly listing
#   phon-fw-jl708n.map  — linker map
#   app.bin             — raw binary sections assembled
#   phon_s40.ufw        — Phon / JieLi JLFS update firmware package
#   phon_s40.phonota    — OTA delta image (P-256 verified)

# ---------------------------------------------------------------------------
# Validate JIELI_BR50_SDK_DIR / JIELI_SDK_ROOT
# ---------------------------------------------------------------------------
if((NOT DEFINED JIELI_SDK_ROOT OR "${JIELI_SDK_ROOT}" STREQUAL "") AND DEFINED JIELI_BR50_SDK_DIR AND NOT "${JIELI_BR50_SDK_DIR}" STREQUAL "")
    set(JIELI_SDK_ROOT "${JIELI_BR50_SDK_DIR}")
endif()
if(NOT DEFINED JIELI_SDK_ROOT OR "${JIELI_SDK_ROOT}" STREQUAL "")
    if(DEFINED ENV{JIELI_BR50_SDK_DIR} AND NOT "$ENV{JIELI_BR50_SDK_DIR}" STREQUAL "")
        set(JIELI_SDK_ROOT "$ENV{JIELI_BR50_SDK_DIR}")
    elseif(DEFINED ENV{JIELI_SDK_ROOT} AND NOT "$ENV{JIELI_SDK_ROOT}" STREQUAL "")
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
        "JieLi JL708N SDK not found at JIELI_BR50_SDK_DIR='${JIELI_SDK_ROOT}'. "
        "Pass -DJIELI_BR50_SDK_DIR=<path/to/jl708n/SDK>.")
endif()

message(STATUS "Building Phon S40 JL7083F6 (br50 / pi32v2) firmware")
message(STATUS "  Read-only SDK : ${JIELI_SDK_ROOT}")
message(STATUS "  Toolchain     : ${PI32V2_TOOLCHAIN_DIR}")
message(STATUS "  Audio trace   : ${PHON_AUDIO_TRACE}")

# ---------------------------------------------------------------------------
# br50-specific compile definitions (kept here, NOT leaked into upper layers)
# ---------------------------------------------------------------------------
set(PHON_BR50_DEFINES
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
    -DEXPORT_LE_AUDIO_SUPPORT=$<IF:$<BOOL:${PHON_ENABLE_BT}>,1,0>
    -DEXPORT_PLATFORM_ANC_ENABLE=$<IF:$<BOOL:${PHON_ENABLE_ANC}>,1,0>
    -DEXPORT_PLATFORM_ICSD_ENABLE=$<IF:$<BOOL:${PHON_ENABLE_ANC}>,1,0>
    -DEXPORT_PLATFORM_HW_MATH_VERSION=2
    -DVFS_ENABLE=1
    -DFS_VERSION=0x020001
    -DSDFILE_VERSION=0x020000
    -DEVENT_HANDLER_NUM_CONFIG=2
    -DEVENT_TOUCH_ENABLE_CONFIG=0
    -DEVENT_POOL_SIZE_CONFIG=256
    -DTIMER_POOL_NUM_CONFIG=15
    -DVM_MAX_SIZE_CONFIG=32768
    -DVM_ITEM_MAX_NUM=256
    -DTCFG_THIRD_PARTY_PROTOCOLS_ENABLE=0
    -DTCFG_BT_SUPPORT_SPP=0
    -DTCFG_USER_TWS_ENABLE=0
    -DTCFG_USER_BLE_ENABLE=$<IF:$<BOOL:${PHON_ENABLE_BT}>,1,0>
    -DANC_DUT_MIC_CMP_GAIN_ENABLE=0
)

# ---------------------------------------------------------------------------
# SDK include paths (read-only; covers all JL HAL / BSP / media headers)
# ---------------------------------------------------------------------------
set(PHON_BR50_SDK_INCLUDES
    "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/ld"
    "${JIELI_SDK_ROOT}/interface"
    "${JIELI_SDK_ROOT}/interface/driver"
    "${JIELI_SDK_ROOT}/interface/driver/device"
    "${JIELI_SDK_ROOT}/interface/driver/utils"
    "${JIELI_SDK_ROOT}/interface/driver/cpu/br50"
    "${JIELI_SDK_ROOT}/interface/driver/cpu/periph"
    "${JIELI_SDK_ROOT}/interface/media"
    "${JIELI_SDK_ROOT}/interface/media/cpu/br50"
    "${JIELI_SDK_ROOT}/interface/media/framework/include"
    "${JIELI_SDK_ROOT}/interface/media/effects"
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
    "${JIELI_SDK_ROOT}/audio/common/power"
    "${JIELI_SDK_ROOT}/audio/anc"
    "${JIELI_SDK_ROOT}/audio/effect"
    "${JIELI_SDK_ROOT}/audio/interface/include"
    "${JIELI_SDK_ROOT}/audio/framework/include"
    "${JIELI_SDK_ROOT}/audio/framework/plugs/source"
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

# Apply br50 defines + read-only SDK system includes ONLY to phon_platform_br50.
# Upper layers (phon_bsp .. phon_app) remain 100% pure C11 over phon_hal!
if(TARGET phon_platform_br50)
    target_compile_definitions(phon_platform_br50 PRIVATE ${PHON_BR50_DEFINES})
    target_include_directories(phon_platform_br50 SYSTEM PRIVATE ${PHON_BR50_SDK_INCLUDES})
endif()

# Minimal open SDK glue sources (read-only references; .o emitted in build-br50/)
set(PHON_GRAPH_TRACE_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/tools/prepare_br50_graph_trace.py")
set(PHON_A2DP_SOURCE_DIR "${JIELI_SDK_ROOT}/audio/framework/plugs/source")
set(PHON_A2DP_SOURCE "${PHON_A2DP_SOURCE_DIR}/a2dp_file.c")
if(PHON_AUDIO_TRACE)
    set(PHON_A2DP_SOURCE "${CMAKE_CURRENT_BINARY_DIR}/phon_a2dp_file.c")
    add_custom_command(
        OUTPUT "${PHON_A2DP_SOURCE}"
        COMMAND "${Python3_EXECUTABLE}" "${PHON_GRAPH_TRACE_SCRIPT}"
                source "${PHON_A2DP_SOURCE_DIR}/a2dp_file.c" "${PHON_A2DP_SOURCE}"
        DEPENDS "${PHON_GRAPH_TRACE_SCRIPT}" "${PHON_A2DP_SOURCE_DIR}/a2dp_file.c"
        COMMENT "Preparing A2DP source trace checkpoints"
        VERBATIM
    )
endif()
set(PHON_SDK_GLUE_SOURCES
    "${JIELI_SDK_ROOT}/cpu/br50/setup.c"
    "${JIELI_SDK_ROOT}/cpu/br50/overlay_code.c"
    "${JIELI_SDK_ROOT}/cpu/br50/power/power_config.c"
    "${JIELI_SDK_ROOT}/cpu/br50/power/power_app.c"
    "${JIELI_SDK_ROOT}/cpu/br50/power/key_wakeup.c"
    "${JIELI_SDK_ROOT}/cpu/br50/charge/charge.c"
    "${JIELI_SDK_ROOT}/cpu/br50/charge/charge_config.c"
    "${JIELI_SDK_ROOT}/cpu/config/lib_power_config.c"
    "${JIELI_SDK_ROOT}/apps/common/clock_manager/clock_manager.c"
    "${JIELI_SDK_ROOT}/apps/common/debug/debug.c"
    "${JIELI_SDK_ROOT}/apps/common/debug/debug_lite.c"
    "${JIELI_SDK_ROOT}/apps/earphone/log_config/lib_driver_config.c"
    "${JIELI_SDK_ROOT}/apps/earphone/sdk_version.z.S"
)
if(PHON_ENABLE_BT)
    list(APPEND PHON_SDK_GLUE_SOURCES
        "${JIELI_SDK_ROOT}/apps/common/bt_common/bt_fre_offset_storage.c"
    )
endif()
if(PHON_ENABLE_AUDIO_CODECS)
    list(APPEND PHON_SDK_GLUE_SOURCES
        "${JIELI_SDK_ROOT}/audio/cpu/br50/audio_accelerator/hw_fft.c"
        "${JIELI_SDK_ROOT}/audio/common/audio_dvol.c"
        "${JIELI_SDK_ROOT}/audio/common/audio_plc.c"
        "${JIELI_SDK_ROOT}/audio/framework/nodes/plc_node.c"
        "${JIELI_SDK_ROOT}/audio/framework/nodes/volume_node.c"
        "${PHON_A2DP_SOURCE}"
        "${JIELI_SDK_ROOT}/audio/framework/plugs/source/a2dp_streamctrl.c"
        "${JIELI_SDK_ROOT}/audio/framework/plugs/source/pc_spk_file.c"
        "${JIELI_SDK_ROOT}/audio/framework/plugs/source/esco_file.c"
        "${JIELI_SDK_ROOT}/audio/framework/nodes/esco_tx_node.c"
    )
endif()

add_library(phon_sdk_glue OBJECT ${PHON_SDK_GLUE_SOURCES})
target_include_directories(phon_sdk_glue SYSTEM PRIVATE ${PHON_BR50_SDK_INCLUDES})
target_compile_definitions(phon_sdk_glue PRIVATE
    ${PHON_BR50_DEFINES}
    "exception_analyze_user_callback=sdk_unused_exception_cb"
)
set_source_files_properties(
    "${JIELI_SDK_ROOT}/cpu/br50/setup.c"
    PROPERTIES COMPILE_DEFINITIONS "exception_analyze_user_callback=sdk_unused_exception_cb;setup_arch=sdk_orig_setup_arch;cpu_assert=sdk_unused_cpu_assert;power_early_flowing=phon_wrap_power_early_flowing"
)
set_source_files_properties(
    "${JIELI_SDK_ROOT}/audio/framework/nodes/volume_node.c"
    PROPERTIES COMPILE_OPTIONS "-include;${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/include/app_config.h"
)
if(PHON_AUDIO_TRACE)
    # Observe existing PCM edges without changing node ownership.
    set_source_files_properties(
        "${JIELI_SDK_ROOT}/audio/framework/nodes/plc_node.c"
        "${JIELI_SDK_ROOT}/audio/framework/nodes/volume_node.c"
        PROPERTIES COMPILE_DEFINITIONS "jlstream_pull_frame=phon_br50_a2dp_meter_pull;jlstream_push_frame=phon_br50_a2dp_meter_push"
    )
endif()
set_source_files_properties(
    "${PHON_A2DP_SOURCE}"
    PROPERTIES
        COMPILE_DEFINITIONS "a2dp_stream_control_pull_frame=phon_br50_a2dp_pull_frame"
        INCLUDE_DIRECTORIES "${PHON_A2DP_SOURCE_DIR}"
)

# Pruned essential static archives ONLY (R0 audited against phon_sdk.map):
#   Permanently excluded closed blobs:
#     rcsp_stack.a, update.a, SomatosensoryControl.a, lib_eq_design_coeff.a,
#     SpatialAudio.a / 3DSpatial.a / spatial_*.a
#   Pruned in R0 (verified 0 B in phon_sdk.map & unneeded for roadmap):
#     - bt_hash_enc.a      : RCSP adv-only (ble_rcsp_adv.c)
#     - sbc_eng_lib.a      : unused energy detector (codec is lib_sbc_msbc.a + HW)
#     - lib_iir_filter.a   : closed spatial/virtual_bass only (we use C11 SOS + JL_EQ)
#     - lib_resample_cal.a : legacy duplicate of lib_resample_fast_cal.a
#     - device.a           : MSD/MTP/SD block-device table (unused by USB CDC/HID/UAC/SFC)
#   Retained for active stack & upcoming roadmap (Multipoint, Fast Pair, FMDN,
#   LE Audio, UAC, JL_FFT, BT stack, and SDK internal ABI stability):
#     cpu, system, btctrler, btstack, le_audio_profile, codecs/media/ANC/PLC/AEC,
#     vm, fs, cfg_tool, crypto_toolbox_Osize, cbuf, lbuf, printf, ascii,
#     math_fast_func, lib_gain_mix.
option(PHON_OPEN_LDAC_DEC "Use independent open C11 LDAC decoder instead of closed lib_ldac_dec.a" ON)
set(PHON_LDAC_SDK_LIB "")
if(NOT PHON_OPEN_LDAC_DEC)
    set(PHON_LDAC_SDK_LIB "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_ldac_dec.a")
endif()
option(PHON_OPEN_LC3_DEC "Use independent open C11 LC3 decoder/encoder instead of closed lib_lc3_codec.a + lib_jl_codec_common.a" ON)
set(PHON_LC3_SDK_LIB "")
set(PHON_JL_CODEC_COMMON_SDK_LIB "")
if(NOT PHON_OPEN_LC3_DEC)
    set(PHON_LC3_SDK_LIB "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_lc3_codec.a")
    set(PHON_JL_CODEC_COMMON_SDK_LIB "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_jl_codec_common.a")
endif()
option(PHON_OPEN_SBC_MSBC "Use independent open C11 SBC/mSBC codec instead of closed lib_sbc_msbc.a" ON)
set(PHON_SBC_MSBC_SDK_LIB "")
if(NOT PHON_OPEN_SBC_MSBC)
    set(PHON_SBC_MSBC_SDK_LIB "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_sbc_msbc.a")
endif()
option(PHON_OPEN_FS "Use independent open C11 JLFS/Resfile VFS instead of closed fs.a" ON)
set(PHON_FS_SDK_LIB "")
if(NOT PHON_OPEN_FS)
    set(PHON_FS_SDK_LIB "${JIELI_SDK_ROOT}/cpu/br50/liba/fs.a")
endif()
option(PHON_OPEN_VM_CFG "Use independent open C11 VM + SysCfg/BTIF/CfgBin/VOTP instead of closed vm.a + cfg_tool.a" ON)
set(PHON_VM_SDK_LIB "")
set(PHON_CFG_TOOL_SDK_LIB "")
if(NOT PHON_OPEN_VM_CFG)
    set(PHON_VM_SDK_LIB "${JIELI_SDK_ROOT}/cpu/br50/liba/vm.a")
    set(PHON_CFG_TOOL_SDK_LIB "${JIELI_SDK_ROOT}/cpu/br50/liba/cfg_tool.a")
endif()
option(PHON_OPEN_AAC_EXT "Use independent open C11 AAC MaskROM adapter instead of closed lib_bt_aac_dec_rom_ext.a" ON)
set(PHON_AAC_EXT_SDK_LIB "")
if(NOT PHON_OPEN_AAC_EXT)
    set(PHON_AAC_EXT_SDK_LIB "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_bt_aac_dec_rom_ext.a")
endif()
option(PHON_OPEN_LE_AUDIO_PROFILE "Use independent open C11 LE Audio Profile (PACS/ASCS/VCS/MICS/CSIS/BASS/HCI_ISO) instead of closed le_audio_profile.a" ON)
set(PHON_LE_AUDIO_PROFILE_SDK_LIB "")
if(NOT PHON_OPEN_LE_AUDIO_PROFILE)
    set(PHON_LE_AUDIO_PROFILE_SDK_LIB "${JIELI_SDK_ROOT}/cpu/br50/liba/le_audio_profile.a")
endif()
option(PHON_OPEN_MEDIA_DSP "Replace media.a pure-DSP helpers and convert/limiter nodes with open C11" ON)
option(PHON_OPEN_MEDIA_CODECS "Replace media.a codec plugs and sbc_hwaccel with open C11 plugs" ON)
option(PHON_OPEN_MEDIA_UTILS "Replace media.a zero-MMIO utility/fade/analysis/demux/refclk members with open C11" ON)
option(PHON_OPEN_AUDIO_GRAPH "Enable opt-in Phon audio graph scaffolding alongside jlstream" OFF)

#   Replaced in R2 by open C11 phon_dsp (limiter_plc.c + open_limiter_plc_bridge.c):
#     - lib_limiter.a        (2,782 B ROM) -> phon_limiter_t (32-bit Q23 brickwall lookahead)
#     - lib_advaudio_plc.a   (4,310 B ROM) -> phon_plc_t (A2DP/LC3 stereo/mono Q23/i16 PLC)
#     - lib_esco_audio_plc.a (5,374 B ROM) -> phon_plc_t (HFP/eSCO mSBC/CVSD PLC)
#   Replaced in R3 (when PHON_OPEN_LDAC_DEC=ON) by open C11 phon_dsp (ldac_dec.c + open_ldac_bridge.c):
#     - lib_ldac_dec.a + phon_ldac_tst_lean.o (~16.3 KB ROM, eliminates 600s demo timeout)
#   Replaced in R0b/R5b by open_r0b_util_bridge.c + open_crypto_bridge.c + common_util/r0b_compat.c:
#     - ascii.a, math_fast_func.a, lib_gain_mix.a, cbuf.a, lbuf.a (0 B under TWS=0)
#     - crypto_toolbox_Osize.a(sha256.c.o, hmac.c.o, rijndael.c.o, aes_cmac.c.o, endian.c.o)
#   Replaced in Stage 3 (R0c/R5c) by common_util/{crypto,crypto_bt,fmt,icsd_compat}.c +
#   open_{crypto,icsd,printf}_bridge.c:
#     - crypto_toolbox_Osize.a (all remaining members: uECC_new, bigint, Crypto_hash)
#     - printf.a, lib_icsd_common_v2.a, aec.a, lib_resample_fast_cal.a
#   Replaced in Wave 4 (R3c / R1) by dsp/src/sbc_codec.c + open_sbc_msbc_bridge.c
#   and common_util/src/jlfs_ro.c + open_fs_bridge.c:
#     - lib_sbc_msbc.a (6 members)
#     - fs.a (3 members: sdfile, sdfile_compact, sdfile_resfile_compact) + cfg_tool.a(protected_flash.c.o)
#   Replaced in Wave 5 (R3b) by dsp/src/lc3_{tables,common,dec,enc}.c + open_lc3_bridge.c:
#     - lib_lc3_codec.a (4 members, 12.2 KB) + lib_jl_codec_common.a (63 members, 69.2 KB)
#   Replaced in Wave 6 (R1b) by common_util/src/jlvm_cfg.c + open_vm_cfg_bridge.c:
#     - vm.a (1 member: vm.c.o) + cfg_tool.a (4 members: cfg_btif, syscfg_api, cfg_otp, cfg_bin)
#   Replaced in Wave 7A by open_aac_bridge.c:
#     - lib_bt_aac_dec_rom_ext.a (1 member: aac_newapi.o_pi32v2)
#   Replaced in Wave 8 by common_util/src/le_audio_{services,gatt_db}.c + open_le_audio_profile_bridge.c:
#     - le_audio_profile.a (41 members: PACS/ASCS/VCS/MICS/CSIS/BASS/Auracast/HCI_ISO)
set(PHON_PRUNED_SDK_LIBS
    "${JIELI_SDK_ROOT}/cpu/br50/liba/cpu.a"
    "${JIELI_SDK_ROOT}/cpu/br50/liba/system.a"
    "${JIELI_SDK_ROOT}/cpu/br50/liba/media.a"
    ${PHON_VM_SDK_LIB}
    ${PHON_FS_SDK_LIB}
    ${PHON_CFG_TOOL_SDK_LIB}
)
if(PHON_ENABLE_BT)
    list(APPEND PHON_PRUNED_SDK_LIBS
        "${JIELI_SDK_ROOT}/cpu/br50/liba/btctrler.a"
        "${JIELI_SDK_ROOT}/cpu/br50/liba/btstack.a"
        ${PHON_LE_AUDIO_PROFILE_SDK_LIB}
    )
endif()
if(PHON_ENABLE_AUDIO_CODECS)
    list(APPEND PHON_PRUNED_SDK_LIBS
        ${PHON_LC3_SDK_LIB}
        ${PHON_LDAC_SDK_LIB}
        ${PHON_AAC_EXT_SDK_LIB}
        ${PHON_SBC_MSBC_SDK_LIB}
        ${PHON_JL_CODEC_COMMON_SDK_LIB}
    )
endif()

if(NOT DEFINED PHON_BOARD_ARTIFACT_PREFIX OR "${PHON_BOARD_ARTIFACT_PREFIX}" STREQUAL "")
    set(PHON_BOARD_ARTIFACT_PREFIX "phon_${PHON_BOARD}")
endif()
if(NOT DEFINED PHON_BOARD_STREAM_BIN OR "${PHON_BOARD_STREAM_BIN}" STREQUAL "")
    set(PHON_BOARD_STREAM_BIN "${CMAKE_CURRENT_SOURCE_DIR}/boards/${PHON_BOARD}/assets/stream.bin")
endif()
if(NOT DEFINED PHON_BOARD_CHIP_KEY OR "${PHON_BOARD_CHIP_KEY}" STREQUAL "")
    set(PHON_BOARD_CHIP_KEY "0x3496")
endif()

set(PHON_GEN_USED "${CMAKE_CURRENT_BINARY_DIR}/phon_used_list.used")
set(PHON_GEN_LD   "${CMAKE_CURRENT_BINARY_DIR}/phon_sdk.ld")
set(PHON_OUT_ELF  "${CMAKE_CURRENT_BINARY_DIR}/phon-fw-jl708n.elf")
set(PHON_OUT_MAP  "${CMAKE_CURRENT_BINARY_DIR}/phon-fw-jl708n.map")
set(PHON_OUT_LST  "${CMAKE_CURRENT_BINARY_DIR}/phon-fw-jl708n.lst")
set(PHON_APP_BIN  "${CMAKE_CURRENT_BINARY_DIR}/app.bin")
set(PHON_OUT_UFW  "${CMAKE_CURRENT_BINARY_DIR}/${PHON_BOARD_ARTIFACT_PREFIX}.ufw")
set(PHON_OUT_OTA  "${CMAKE_CURRENT_BINARY_DIR}/${PHON_BOARD_ARTIFACT_PREFIX}.phonota")
set(PHON_SFC_OBJECT "${CMAKE_CURRENT_BINARY_DIR}/phon_vm_sfc.o")
set(PHON_LEA_ISO_OBJECT "${CMAKE_CURRENT_BINARY_DIR}/phon_lea_iso.o")
set(PHON_AUDIO_PATCH_MODE lean)
set(PHON_GRAPH_MEMBERS "")
if(PHON_ENABLE_AUDIO_CODECS)
    set(PHON_GRAPH_MEMBERS jlstream jlstream_multi_thread)
endif()
set(PHON_OPTIONAL_AUDIO_OBJECTS "")
if(PHON_AUDIO_TRACE)
    set(PHON_AUDIO_PATCH_MODE trace)
    list(APPEND PHON_GRAPH_MEMBERS os_cpu_c os_core audio_eq audio_src_base)
endif()
set(PHON_GRAPH_OBJECTS "")
foreach(_member IN LISTS PHON_GRAPH_MEMBERS)
    if(_member MATCHES "^os_")
        set(_archive "${JIELI_SDK_ROOT}/cpu/br50/liba/system.a")
    else()
        set(_archive "${JIELI_SDK_ROOT}/cpu/br50/liba/media.a")
    endif()
    set(_output "${CMAKE_CURRENT_BINARY_DIR}/phon_graph_${PHON_AUDIO_PATCH_MODE}_${_member}.o")
    list(APPEND PHON_GRAPH_OBJECTS "${_output}")
    add_custom_command(
        OUTPUT "${_output}"
        COMMAND "${Python3_EXECUTABLE}" "${PHON_GRAPH_TRACE_SCRIPT}"
                "${PI32V2_TOOLCHAIN_DIR}/bin/ar" "${CMAKE_C_COMPILER}"
                "${_archive}" "${_member}" "${_output}" "${PHON_AUDIO_PATCH_MODE}"
        DEPENDS "${PHON_GRAPH_TRACE_SCRIPT}" "${_archive}"
        COMMENT "Preparing ${_member} (${PHON_AUDIO_PATCH_MODE})"
        VERBATIM
    )
endforeach()

if(PHON_ENABLE_BT AND PHON_OPEN_LE_AUDIO_PROFILE)
    target_sources(phon_platform_br50 PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_le_audio_profile_bridge.c"
    )
endif()

option(PHON_LDAC_BENCH "Disable the SDK LDAC demo timeout for development" ON)
set(PHON_LDAC_OBJECT "")
if(PHON_ENABLE_AUDIO_CODECS AND PHON_OPEN_LDAC_DEC)
    target_sources(phon_platform_br50 PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_ldac_bridge.c"
    )
elseif(PHON_ENABLE_AUDIO_CODECS AND PHON_LDAC_BENCH)
    set(PHON_LDAC_ARCHIVE "${JIELI_SDK_ROOT}/cpu/br50/liba/lib_ldac_dec.a")
    set(PHON_LDAC_OBJECT "${CMAKE_CURRENT_BINARY_DIR}/phon_ldac_tst_${PHON_AUDIO_PATCH_MODE}.o")
    add_custom_command(
        OUTPUT "${PHON_LDAC_OBJECT}"
        COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/prepare_br50_ldac_bench.py"
                "${PI32V2_TOOLCHAIN_DIR}/bin/ar" "${CMAKE_C_COMPILER}"
                "${PHON_LDAC_ARCHIVE}" "${PHON_LDAC_OBJECT}" "${PHON_AUDIO_PATCH_MODE}"
        DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tools/prepare_br50_ldac_bench.py" "${PHON_LDAC_ARCHIVE}"
        COMMENT "Preparing the LDAC bench decoder without the 600-second demo timeout"
        VERBATIM
    )
endif()

if(PHON_AUDIO_TRACE)
    foreach(_probe eq_profile dac_profile sync_balance a2dp_rx_profile)
        if(_probe STREQUAL "a2dp_rx_profile")
            set(_archive "${JIELI_SDK_ROOT}/cpu/br50/liba/btctrler.a")
        else()
            set(_archive "${JIELI_SDK_ROOT}/cpu/br50/liba/media.a")
        endif()
        set(_script "${CMAKE_CURRENT_SOURCE_DIR}/tools/prepare_br50_${_probe}.py")
        set(_output "${CMAKE_CURRENT_BINARY_DIR}/phon_${_probe}.o")
        list(APPEND PHON_OPTIONAL_AUDIO_OBJECTS "${_output}")
        add_custom_command(
            OUTPUT "${_output}"
            COMMAND "${Python3_EXECUTABLE}" "${_script}"
                    "${PI32V2_TOOLCHAIN_DIR}/bin/ar" "${CMAKE_C_COMPILER}"
                    "${_archive}" "${_output}"
            DEPENDS "${_script}" "${_archive}" "${PHON_GRAPH_TRACE_SCRIPT}"
            COMMENT "Preparing ${_probe} SDK probes"
            VERBATIM
        )
    endforeach()
endif()

add_custom_command(
    OUTPUT "${PHON_SFC_OBJECT}"
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/prepare_br50_sfc.py"
            "${PI32V2_TOOLCHAIN_DIR}/bin/ar" "${CMAKE_C_COMPILER}"
            "${JIELI_SDK_ROOT}/cpu/br50/liba/cpu.a" "${PHON_SFC_OBJECT}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tools/prepare_br50_sfc.py"
            "${JIELI_SDK_ROOT}/cpu/br50/liba/cpu.a"
    COMMENT "Preparing the br50 SFC object with per-call write policy"
    VERBATIM
)

set(PHON_LEA_ISO_OBJECT "")
if(PHON_ENABLE_BT)
    set(PHON_LEA_ISO_OBJECT "${CMAKE_CURRENT_BINARY_DIR}/phon_lea_iso.o")
    add_custom_command(
        OUTPUT "${PHON_LEA_ISO_OBJECT}"
        COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/prepare_br50_lea_iso.py"
                "${PI32V2_TOOLCHAIN_DIR}/bin/ar" "${CMAKE_C_COMPILER}"
                "${JIELI_SDK_ROOT}/cpu/br50/liba/btctrler.a" "${PHON_LEA_ISO_OBJECT}"
        DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/tools/prepare_br50_lea_iso.py"
                "${JIELI_SDK_ROOT}/cpu/br50/liba/btctrler.a"
        COMMENT "Preparing the br50 btctrler hci_controller object with CIS ISO length fix hook"
        VERBATIM
    )
endif()

# Build -I arg list for the preprocessor invocations
set(PHON_INC_ARGS "")
foreach(_inc IN LISTS PHON_BR50_SDK_INCLUDES)
    list(APPEND PHON_INC_ARGS "-I${_inc}")
endforeach()
# Also include each package's public headers (platform / board / core / deps)
list(APPEND PHON_INC_ARGS "-I${CMAKE_CURRENT_SOURCE_DIR}/deps/phon-proto/include")
foreach(_pkg platform/hal platform/common_util platform/br50 boards "boards/${PHON_BOARD}" bsp drivers dsp services proto app)
    list(APPEND PHON_INC_ARGS "-I${CMAKE_CURRENT_SOURCE_DIR}/${_pkg}/include")
endforeach()

if(PHON_ENABLE_BT)
    target_sources(phon_platform_br50 PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/gfps_gatt.c"
    )
endif()

# 1. Preprocess platform/br50/ld/phon_used_list.c & platform/br50/ld/phon_sdk_ld.c into build-br50/
set(_PHON_LD_DEFINES
    -DPHON_APP_DOOM=${PHON_APP_DOOM}
    -DPHON_ENABLE_BT=$<IF:$<BOOL:${PHON_ENABLE_BT}>,1,0>
    -DPHON_ENABLE_AUDIO_CODECS=$<IF:$<BOOL:${PHON_ENABLE_AUDIO_CODECS}>,1,0>
    -DPHON_ENABLE_ANC=$<IF:$<BOOL:${PHON_ENABLE_ANC}>,1,0>
)
add_custom_command(
    OUTPUT "${PHON_GEN_USED}" "${PHON_GEN_LD}"
    COMMAND "${CMAKE_C_COMPILER}" -target pi32v2 -mcpu=r3 ${PHON_BR50_DEFINES} ${_PHON_LD_DEFINES} ${PHON_INC_ARGS}
            -D__LD__ -E -P "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/ld/phon_used_list.c" -o "${PHON_GEN_USED}"
    COMMAND "${CMAKE_C_COMPILER}" -target pi32v2 -mcpu=r3 ${PHON_BR50_DEFINES} ${_PHON_LD_DEFINES} ${PHON_INC_ARGS}
            -D__LD__ -E -P "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/ld/phon_sdk_ld.c" -o "${PHON_GEN_LD}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/ld/phon_used_list.c"
            "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/ld/phon_sdk_ld.c"
    COMMENT "Preprocessing S40 linker script & LTO root list into build-br50/"
    VERBATIM
)

# 2. Link phon_sdk.elf via pi32v2 lto-wrapper (r3 + +fprev1 FPU)
#    All v2 package archives + pruned SDK archives sit inside --start-group/--end-group
#    so bidirectional references (cpu.a -> app_main -> phon_app -> phon_platform_br50 -> cpu.a,
#    media.a -> phon_dsp design_pe) resolve cleanly in a single LTO pass.
set(_PHON_BR50_BACKEND_INPUT
    "$<IF:$<STREQUAL:$<TARGET_PROPERTY:phon_platform_br50,TYPE>,OBJECT_LIBRARY>,$<TARGET_OBJECTS:phon_platform_br50>,$<TARGET_LINKER_FILE:phon_platform_br50>>"
)
add_library(phon_open_crypto_bridge OBJECT
    "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_crypto_bridge.c"
)
target_include_directories(phon_open_crypto_bridge PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/platform/common_util/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/deps/phon-proto/include"
)
target_compile_definitions(phon_open_crypto_bridge PRIVATE ${PHON_BR50_DEFINES})

add_library(phon_open_r0b_util_bridge OBJECT
    "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_r0b_util_bridge.c"
)
target_include_directories(phon_open_r0b_util_bridge PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/platform/common_util/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/deps/phon-proto/include"
)
target_include_directories(phon_open_r0b_util_bridge SYSTEM PRIVATE ${PHON_BR50_SDK_INCLUDES})
target_compile_definitions(phon_open_r0b_util_bridge PRIVATE ${PHON_BR50_DEFINES})

add_library(phon_open_icsd_bridge OBJECT
    "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_icsd_bridge.c"
)
target_include_directories(phon_open_icsd_bridge PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/platform/common_util/include"
)
target_compile_definitions(phon_open_icsd_bridge PRIVATE ${PHON_BR50_DEFINES})

add_library(phon_open_printf_bridge OBJECT
    "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_printf_bridge.c"
)
target_include_directories(phon_open_printf_bridge PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/platform/common_util/include"
)
target_compile_definitions(phon_open_printf_bridge PRIVATE ${PHON_BR50_DEFINES})

set(PHON_SBC_MSBC_BRIDGE_OBJ "")
if(PHON_ENABLE_AUDIO_CODECS AND PHON_OPEN_SBC_MSBC)
    add_library(phon_open_sbc_msbc_bridge OBJECT
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_sbc_msbc_bridge.c"
    )
    target_include_directories(phon_open_sbc_msbc_bridge PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/dsp/include"
    )
    target_include_directories(phon_open_sbc_msbc_bridge SYSTEM PRIVATE ${PHON_BR50_SDK_INCLUDES})
    target_compile_definitions(phon_open_sbc_msbc_bridge PRIVATE ${PHON_BR50_DEFINES})
    set(PHON_SBC_MSBC_BRIDGE_OBJ "$<TARGET_OBJECTS:phon_open_sbc_msbc_bridge>")
endif()

set(PHON_FS_BRIDGE_OBJ "")
if(PHON_OPEN_FS)
    add_library(phon_open_fs_bridge OBJECT
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_fs_bridge.c"
    )
    target_include_directories(phon_open_fs_bridge PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/common_util/include"
    )
    target_include_directories(phon_open_fs_bridge SYSTEM PRIVATE ${PHON_BR50_SDK_INCLUDES})
    target_compile_definitions(phon_open_fs_bridge PRIVATE ${PHON_BR50_DEFINES})
    set(PHON_FS_BRIDGE_OBJ "$<TARGET_OBJECTS:phon_open_fs_bridge>")
endif()

set(PHON_VM_CFG_BRIDGE_OBJ "")
if(PHON_OPEN_VM_CFG)
    add_library(phon_open_vm_cfg_bridge OBJECT
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_vm_cfg_bridge.c"
    )
    target_include_directories(phon_open_vm_cfg_bridge PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/common_util/include"
    )
    target_include_directories(phon_open_vm_cfg_bridge SYSTEM PRIVATE ${PHON_BR50_SDK_INCLUDES})
    target_compile_definitions(phon_open_vm_cfg_bridge PRIVATE ${PHON_BR50_DEFINES})
    set(PHON_VM_CFG_BRIDGE_OBJ "$<TARGET_OBJECTS:phon_open_vm_cfg_bridge>")
endif()

set(PHON_AAC_BRIDGE_OBJ "")
if(PHON_ENABLE_AUDIO_CODECS AND PHON_OPEN_AAC_EXT)
    add_library(phon_open_aac_bridge OBJECT
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_aac_bridge.c"
    )
    target_include_directories(phon_open_aac_bridge SYSTEM PRIVATE ${PHON_BR50_SDK_INCLUDES})
    target_compile_definitions(phon_open_aac_bridge PRIVATE ${PHON_BR50_DEFINES})
    set(PHON_AAC_BRIDGE_OBJ "$<TARGET_OBJECTS:phon_open_aac_bridge>")
endif()

set(PHON_LC3_BRIDGE_OBJ "")
if(PHON_ENABLE_AUDIO_CODECS AND PHON_OPEN_LC3_DEC)
    list(APPEND PHON_BR50_DEFINES PHON_OPEN_LC3_DEC=1)
    target_compile_definitions(phon_sdk_glue PRIVATE PHON_OPEN_LC3_DEC=1)
    add_library(phon_open_lc3_bridge OBJECT
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_lc3_bridge.c"
    )
    target_include_directories(phon_open_lc3_bridge PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/dsp/include"
    )
    target_include_directories(phon_open_lc3_bridge SYSTEM PRIVATE ${PHON_BR50_SDK_INCLUDES})
    target_compile_definitions(phon_open_lc3_bridge PRIVATE ${PHON_BR50_DEFINES})
    set(PHON_LC3_BRIDGE_OBJ "$<TARGET_OBJECTS:phon_open_lc3_bridge>")
endif()

set(PHON_MEDIA_DSP_BRIDGE_OBJ "")
if(PHON_ENABLE_AUDIO_CODECS AND PHON_OPEN_MEDIA_DSP)
    add_library(phon_open_media_dsp_bridge OBJECT
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_media_dsp_bridge.c"
    )
    target_include_directories(phon_open_media_dsp_bridge PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/dsp/include"
    )
    target_include_directories(phon_open_media_dsp_bridge SYSTEM PRIVATE ${PHON_BR50_SDK_INCLUDES})
    target_compile_definitions(phon_open_media_dsp_bridge PRIVATE ${PHON_BR50_DEFINES})
    set(PHON_MEDIA_DSP_BRIDGE_OBJ "$<TARGET_OBJECTS:phon_open_media_dsp_bridge>")
endif()

set(PHON_MEDIA_CODECS_BRIDGE_OBJ "")
if(PHON_ENABLE_AUDIO_CODECS AND PHON_OPEN_MEDIA_CODECS)
    add_library(phon_open_media_codecs_bridge OBJECT
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_media_codecs_bridge.c"
    )
    target_include_directories(phon_open_media_codecs_bridge PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/dsp/include"
    )
    target_include_directories(phon_open_media_codecs_bridge SYSTEM PRIVATE ${PHON_BR50_SDK_INCLUDES})
    target_compile_definitions(phon_open_media_codecs_bridge PRIVATE ${PHON_BR50_DEFINES})
    set(PHON_MEDIA_CODECS_BRIDGE_OBJ "$<TARGET_OBJECTS:phon_open_media_codecs_bridge>")
endif()

set(PHON_MEDIA_UTILS_BRIDGE_OBJ "")
if(PHON_ENABLE_AUDIO_CODECS AND PHON_OPEN_MEDIA_UTILS)
    add_library(phon_open_media_utils_bridge OBJECT
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_media_utils_bridge.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_media_mixer_bridge.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/br50/open_stream_parse_bridge.c"
    )
    target_include_directories(phon_open_media_utils_bridge PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/dsp/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/platform/common_util/include"
    )
    target_include_directories(phon_open_media_utils_bridge SYSTEM PRIVATE ${PHON_BR50_SDK_INCLUDES})
    target_compile_definitions(phon_open_media_utils_bridge PRIVATE ${PHON_BR50_DEFINES})
    set(PHON_MEDIA_UTILS_BRIDGE_OBJ "$<TARGET_OBJECTS:phon_open_media_utils_bridge>")
endif()

set(_PHON_APP_LINK_LIBS "")
set(_PHON_APP_LINK_DEPS "")
if(PHON_APP_DOOM)
    set(_PHON_APP_LINK_LIBS
        $<TARGET_LINKER_FILE:phon_doom_app>
        $<TARGET_LINKER_FILE:phon_doom_engine>
        $<TARGET_LINKER_FILE:phon_services_boot>
        $<TARGET_LINKER_FILE:phon_drivers>
        $<TARGET_LINKER_FILE:phon_bsp>
        $<TARGET_LINKER_FILE:${PHON_BOARD_TARGET}>
        $<TARGET_LINKER_FILE:phon_common_util>
    )
    set(_PHON_APP_LINK_DEPS
        phon_doom_app phon_doom_engine phon_services_boot phon_drivers phon_bsp ${PHON_BOARD_TARGET} phon_common_util phon_platform_br50
    )
else()
    set(_PHON_APP_LINK_LIBS
        $<TARGET_LINKER_FILE:phon_app>
        $<TARGET_LINKER_FILE:phon_fw_proto>
        $<TARGET_LINKER_FILE:phon_services>
        $<TARGET_LINKER_FILE:phon_dsp>
        $<TARGET_LINKER_FILE:phon_drivers>
        $<TARGET_LINKER_FILE:phon_bsp>
        $<TARGET_LINKER_FILE:${PHON_BOARD_TARGET}>
        $<TARGET_LINKER_FILE:phon_common_util>
    )
    set(_PHON_APP_LINK_DEPS
        phon_app phon_fw_proto phon_services phon_dsp phon_drivers phon_bsp ${PHON_BOARD_TARGET} phon_common_util phon_platform_br50
    )
endif()

add_custom_command(
    OUTPUT "${PHON_OUT_ELF}" "${PHON_OUT_MAP}"
    COMMAND "${PI32V2_LTO_WRAPPER}"
            -o "${PHON_OUT_ELF}"
            $<TARGET_OBJECTS:phon_sdk_glue>
            $<TARGET_OBJECTS:phon_open_crypto_bridge>
            $<TARGET_OBJECTS:phon_open_r0b_util_bridge>
            $<TARGET_OBJECTS:phon_open_icsd_bridge>
            $<TARGET_OBJECTS:phon_open_printf_bridge>
            ${PHON_SBC_MSBC_BRIDGE_OBJ}
            ${PHON_FS_BRIDGE_OBJ}
            ${PHON_VM_CFG_BRIDGE_OBJ}
            ${PHON_AAC_BRIDGE_OBJ}
            ${PHON_LC3_BRIDGE_OBJ}
            ${PHON_MEDIA_DSP_BRIDGE_OBJ}
            ${PHON_MEDIA_CODECS_BRIDGE_OBJ}
            ${PHON_MEDIA_UTILS_BRIDGE_OBJ}
            "${PHON_SFC_OBJECT}"
            ${PHON_LEA_ISO_OBJECT}
            ${PHON_OPTIONAL_AUDIO_OBJECTS}
            ${PHON_GRAPH_OBJECTS}
            ${PHON_LDAC_OBJECT}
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
            --plugin-opt=-used-symbol-file=${PHON_GEN_USED}
            --plugin-opt=-pi32v2-large-program=true
            --plugin-opt=-floating-point-may-trap=true
            --plugin-opt=-pi32v2-csync-before-rti=true
            --sort-common
            --gc-sections
            --wrap=exception_analyze
            --start-group
            ${_PHON_BR50_BACKEND_INPUT}
            ${_PHON_APP_LINK_LIBS}
            ${PHON_PRUNED_SDK_LIBS}
            --end-group
            -T "${PHON_GEN_LD}"
            -M=${PHON_OUT_MAP}
            -L "${PI32V2_SYS_LIB_DIR}"
            "${PI32V2_SYS_LIB_DIR}/libm.a"
            "${PI32V2_SYS_LIB_DIR}/libc.a"
            "${PI32V2_SYS_LIB_DIR}/libm.a"
            "${PI32V2_SYS_LIB_DIR}/libcompiler-rt.a"
    DEPENDS
        phon_sdk_glue $<TARGET_OBJECTS:phon_sdk_glue>
        phon_open_crypto_bridge $<TARGET_OBJECTS:phon_open_crypto_bridge>
        phon_open_r0b_util_bridge $<TARGET_OBJECTS:phon_open_r0b_util_bridge>
        phon_open_icsd_bridge $<TARGET_OBJECTS:phon_open_icsd_bridge>
        phon_open_printf_bridge $<TARGET_OBJECTS:phon_open_printf_bridge>
        ${PHON_SBC_MSBC_BRIDGE_OBJ}
        ${PHON_FS_BRIDGE_OBJ}
        ${PHON_VM_CFG_BRIDGE_OBJ}
        ${PHON_AAC_BRIDGE_OBJ}
        ${PHON_LC3_BRIDGE_OBJ}
        ${PHON_MEDIA_DSP_BRIDGE_OBJ}
        ${PHON_MEDIA_CODECS_BRIDGE_OBJ}
        ${PHON_MEDIA_UTILS_BRIDGE_OBJ}
        ${_PHON_APP_LINK_DEPS}
        "${PHON_GEN_USED}" "${PHON_GEN_LD}" "${PHON_SFC_OBJECT}" ${PHON_LEA_ISO_OBJECT}
        ${PHON_OPTIONAL_AUDIO_OBJECTS} ${PHON_GRAPH_OBJECTS} ${PHON_LDAC_OBJECT}
    COMMAND_EXPAND_LISTS
    COMMENT "Linking JL7083F6 (br50 / pi32v2 r3 +fprev1) phon-fw-jl708n.elf"
    VERBATIM
)

# Provision OTA signing key from PHON_OTA_KEY_FILE, local archive, or ephemeral build key.
set(PHON_OTA_TEST_KEY "")
if(DEFINED PHON_OTA_KEY_FILE AND EXISTS "${PHON_OTA_KEY_FILE}")
    set(PHON_OTA_TEST_KEY "${PHON_OTA_KEY_FILE}")
elseif(DEFINED ENV{PHON_OTA_KEY_FILE} AND EXISTS "$ENV{PHON_OTA_KEY_FILE}")
    set(PHON_OTA_TEST_KEY "$ENV{PHON_OTA_KEY_FILE}")
elseif(EXISTS "/ws/ota.key")
    set(PHON_OTA_TEST_KEY "/ws/ota.key")
elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../_archive/ota-keys/ota-test.key")
    set(PHON_OTA_TEST_KEY "${CMAKE_CURRENT_SOURCE_DIR}/../_archive/ota-keys/ota-test.key")
else()
    set(PHON_OTA_TEST_KEY "${CMAKE_CURRENT_BINARY_DIR}/ota-dev-ephemeral.key")
    if(NOT EXISTS "${PHON_OTA_TEST_KEY}")
        execute_process(
            COMMAND "${Python3_EXECUTABLE}" -c
                "import secrets, pathlib; pathlib.Path('${PHON_OTA_TEST_KEY}').write_bytes(secrets.token_bytes(32))"
            RESULT_VARIABLE _GEN_KEY_RC
        )
        if(NOT _GEN_KEY_RC STREQUAL "0")
            message(FATAL_ERROR "Failed to generate ephemeral OTA dev key")
        endif()
    endif()
endif()
set(PHON_OTA_SIGNING_ARGS --signing-key-file "${PHON_OTA_TEST_KEY}")
set(PHON_OTA_SIGNING_DEPS "${PHON_OTA_TEST_KEY}")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${PHON_OTA_TEST_KEY}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/pack_phon_fw.py")
execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/pack_phon_fw.py"
            ${PHON_OTA_SIGNING_ARGS}
            --write-public-key-header "${CMAKE_CURRENT_BINARY_DIR}/phon_ota_trusted_key.h"
    RESULT_VARIABLE PHON_OTA_KEY_RESULT
)
if(NOT PHON_OTA_KEY_RESULT STREQUAL "0")
    message(FATAL_ERROR "Could not provision the OTA signing public key")
endif()
target_compile_definitions(phon_platform_br50 PRIVATE PHON_OTA_HAS_TRUSTED_KEY=1)
target_include_directories(phon_platform_br50 PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")

# 3. Extract sections, run lz4_packet, and pack phon_s40.ufw + phon_s40.phonota
set(PHON_BASE_UFW_ARGS "")
if(DEFINED PHON_BASE_UFW AND EXISTS "${PHON_BASE_UFW}")
    set(PHON_BASE_UFW_ARGS --base-ufw "${PHON_BASE_UFW}")
elseif(DEFINED ENV{PHON_BASE_UFW} AND EXISTS "$ENV{PHON_BASE_UFW}")
    set(PHON_BASE_UFW_ARGS --base-ufw "$ENV{PHON_BASE_UFW}")
elseif(EXISTS "/ws/base.ufw")
    set(PHON_BASE_UFW_ARGS --base-ufw "/ws/base.ufw")
endif()
set(PHON_PACK_FW_VERSION "${PHON_BUILD_VER_MAJOR}.${PHON_BUILD_VER_MINOR}.${PHON_BUILD_VER_PATCH}")
if(DEFINED PHON_FW_VERSION AND NOT "${PHON_FW_VERSION}" STREQUAL "")
    set(PHON_PACK_FW_VERSION "${PHON_FW_VERSION}")
elseif(DEFINED ENV{PHON_FW_VERSION} AND NOT "$ENV{PHON_FW_VERSION}" STREQUAL "")
    set(PHON_PACK_FW_VERSION "$ENV{PHON_FW_VERSION}")
endif()
set(PHON_PACK_EXTRA_ARGS "")
if(PHON_APP STREQUAL "doom")
    list(APPEND PHON_PACK_EXTRA_ARGS --omit-tone --omit-stream)
endif()
set(PHON_LZ4_PACKET_SRC "${JIELI_SDK_ROOT}/cpu/br50/tools/lz4_packet")
set(PHON_LZ4_PACKET_BIN "${CMAKE_CURRENT_BINARY_DIR}/lz4_packet")
add_custom_command(
    OUTPUT "${PHON_APP_BIN}" "${PHON_OUT_LST}" "${PHON_OUT_UFW}" "${PHON_OUT_OTA}"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${PHON_LZ4_PACKET_SRC}" "${PHON_LZ4_PACKET_BIN}"
    COMMAND chmod +x "${PHON_LZ4_PACKET_BIN}"
    COMMAND "${PI32V2_OBJDUMP}" -section-headers -address-mask=0x7ffffff "${PHON_OUT_ELF}" > "${CMAKE_CURRENT_BINARY_DIR}/segment_list.txt"
    COMMAND "${PI32V2_OBJDUMP}" -D -address-mask=0x7ffffff -print-imm-hex -mcpu=r3 "${PHON_OUT_ELF}" > "${PHON_OUT_LST}"
    COMMAND "${PI32V2_OBJCOPY}" -O binary -j .text         "${PHON_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/text.bin"
    COMMAND "${PI32V2_OBJCOPY}" -O binary -j .data         "${PHON_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/data.bin"
    COMMAND "${PI32V2_OBJCOPY}" -O binary -j .data_code    "${PHON_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/data_code.bin"
    COMMAND "${PI32V2_OBJCOPY}" -O binary -j .os_data_code "${PHON_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/os_data_code.bin"
    COMMAND "${PI32V2_OBJCOPY}" -O binary -j .data_code_z  "${PHON_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/data_code_z.bin"
    COMMAND "${PI32V2_OBJCOPY}" -O binary -j .overlay_init "${PHON_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/init.bin"
    COMMAND "${PI32V2_OBJCOPY}" -O binary -j .overlay_aec  "${PHON_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/aec.bin"
    COMMAND "${PI32V2_OBJCOPY}" -O binary -j .overlay_aac  "${PHON_OUT_ELF}" "${CMAKE_CURRENT_BINARY_DIR}/aac.bin"
    COMMAND "${PHON_LZ4_PACKET_BIN}"
            -dict "${CMAKE_CURRENT_BINARY_DIR}/text.bin"
            -input "${CMAKE_CURRENT_BINARY_DIR}/data_code_z.bin" 0
                   "${CMAKE_CURRENT_BINARY_DIR}/init.bin" 0
                   "${CMAKE_CURRENT_BINARY_DIR}/aec.bin" 0
                   "${CMAKE_CURRENT_BINARY_DIR}/aac.bin" 0
            -o "${CMAKE_CURRENT_BINARY_DIR}/compress.bin"
    COMMAND "${Python3_EXECUTABLE}" -c
            "from pathlib import Path; d=Path('${CMAKE_CURRENT_BINARY_DIR}'); (d/'app.bin').write_bytes(b''.join((d/f).read_bytes() for f in ('text.bin','data.bin','data_code.bin','os_data_code.bin','compress.bin')))"
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/tools/pack_phon_fw.py"
            ${PHON_BASE_UFW_ARGS}
            --board "${PHON_BOARD}"
            --chip-key "${PHON_BOARD_CHIP_KEY}"
            --app-bin "${PHON_APP_BIN}"
            --p11-bin "${JIELI_SDK_ROOT}/cpu/br50/tools/p11_code.bin"
            --stream-bin "${PHON_BOARD_STREAM_BIN}"
            --fw-version "${PHON_PACK_FW_VERSION}"
            --output-dir "${CMAKE_CURRENT_BINARY_DIR}"
            --output-ufw "${PHON_OUT_UFW}"
            --output-ota "${PHON_OUT_OTA}"
            ${PHON_PACK_EXTRA_ARGS}
            ${PHON_OTA_SIGNING_ARGS}
    DEPENDS "${PHON_OUT_ELF}"
            "${JIELI_SDK_ROOT}/cpu/br50/tools/p11_code.bin"
            "${PHON_BOARD_STREAM_BIN}"
            "${CMAKE_CURRENT_SOURCE_DIR}/tools/pack_phon_fw.py"
            ${PHON_OTA_SIGNING_DEPS}
    COMMENT "Extracting app.bin and packing ${PHON_BOARD_ARTIFACT_PREFIX}.ufw + ${PHON_BOARD_ARTIFACT_PREFIX}.phonota"
    VERBATIM
)

add_custom_target(phon-fw-s40 ALL DEPENDS "${PHON_OUT_UFW}" "${PHON_OUT_OTA}")
add_custom_target(phon-fw-jl708n DEPENDS phon-fw-s40)

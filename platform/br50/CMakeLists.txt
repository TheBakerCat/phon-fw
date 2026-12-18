# platform/br50/CMakeLists.txt — Real JL7083F6 (br50 + P11 q32s) Silicon Backend
#
# Compiled ONLY in Mode B (PHON_TARGET_BR50=ON). References the JieLi JL708N SDK
# strictly read-only (D-009) and implements 100% of phon_hal on real silicon.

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
        get_filename_component(_PHON_WS_UP "${CMAKE_SOURCE_DIR}/../../.." ABSOLUTE)
        if(EXISTS "${_PHON_WS_UP}/git-repos/jieli-gitlab/ai_test/jl708n/SDK/cpu/br50/sdk_ld.c")
            set(JIELI_SDK_ROOT "${_PHON_WS_UP}/git-repos/jieli-gitlab/ai_test/jl708n/SDK")
        endif()
    endif()
endif()

# Read-only JieLi USB SIE / CDC-ACM (and optional UAC 1.0 / Custom-HID) device drivers
set(_PHON_BR50_SDK_USB_SOURCES
    "${JIELI_SDK_ROOT}/apps/common/device/usb/usb_config.c"
    "${JIELI_SDK_ROOT}/apps/common/device/usb/usb_epbuf_manager.c"
    "${JIELI_SDK_ROOT}/apps/common/device/usb/device/usb_device.c"
    "${JIELI_SDK_ROOT}/apps/common/device/usb/device/cdc.c"
)
if(PHON_ENABLE_AUDIO_CODECS)
    list(APPEND _PHON_BR50_SDK_USB_SOURCES
        "${JIELI_SDK_ROOT}/apps/common/device/usb/device/uac1.c"
        "${JIELI_SDK_ROOT}/apps/common/device/usb/device/uac_stream.c"
        "${JIELI_SDK_ROOT}/apps/common/device/usb/device/custom_hid.c"
    )
endif()
add_library(phon_br50_sdk_usb OBJECT ${_PHON_BR50_SDK_USB_SOURCES})

target_include_directories(phon_br50_sdk_usb PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${JIELI_SDK_ROOT}/interface"
    "${JIELI_SDK_ROOT}/interface/driver"
    "${JIELI_SDK_ROOT}/interface/driver/device"
    "${JIELI_SDK_ROOT}/interface/driver/utils"
    "${JIELI_SDK_ROOT}/interface/driver/cpu/br50"
    "${JIELI_SDK_ROOT}/interface/driver/cpu/periph"
    "${JIELI_SDK_ROOT}/interface/media"
    "${JIELI_SDK_ROOT}/interface/media/cpu/br50"
    "${JIELI_SDK_ROOT}/interface/media/framework/include"
    "${JIELI_SDK_ROOT}/interface/lib_config/earphone"
    "${JIELI_SDK_ROOT}/audio"
    "${JIELI_SDK_ROOT}/audio/cpu/br50"
    "${JIELI_SDK_ROOT}/audio/common"
    "${JIELI_SDK_ROOT}/audio/common/power"
    "${JIELI_SDK_ROOT}/audio/effect"
    "${JIELI_SDK_ROOT}/audio/interface/include"
    "${JIELI_SDK_ROOT}/audio/framework/include"
    "${JIELI_SDK_ROOT}/audio/framework/plugs/source"
    "${JIELI_SDK_ROOT}/apps/common/config/include"
    "${JIELI_SDK_ROOT}/apps/earphone/include"
    "${JIELI_SDK_ROOT}/apps/earphone/board/br50"
    "${JIELI_SDK_ROOT}/interface/system"
    "${JIELI_SDK_ROOT}/interface/system/generic"
    "${JIELI_SDK_ROOT}/interface/system/device"
    "${JIELI_SDK_ROOT}/interface/utils"
    "${JIELI_SDK_ROOT}/interface/utils/generic"
    "${JIELI_SDK_ROOT}/interface/utils/device"
    "${JIELI_SDK_ROOT}/interface/utils/fs"
    "${JIELI_SDK_ROOT}/interface/utils/math"
    "${JIELI_SDK_ROOT}/cpu"
    "${JIELI_SDK_ROOT}/cpu/br50"
    "${JIELI_SDK_ROOT}/apps/common"
    "${JIELI_SDK_ROOT}/apps/common/clock_manager"
    "${JIELI_SDK_ROOT}/apps/common/include"
    "${JIELI_SDK_ROOT}/apps/common/device"
    "${JIELI_SDK_ROOT}/apps/common/device/usb"
    "${JIELI_SDK_ROOT}/apps/common/device/usb/device"
)

target_compile_definitions(phon_br50_sdk_usb PRIVATE
    -DCONFIG_RELEASE_ENABLE
    -DCONFIG_CPU_BR50
    -D__GCC_PI32V2__
    -DCONFIG_UCOS_ENABLE
    -DCONFIG_MMU_ENABLE
    -DEXPORT_CONFIG_USB_ENABLE=1
    -DVFS_ENABLE=1
    -DEVENT_HANDLER_NUM_CONFIG=2
    -DEVENT_TOUCH_ENABLE_CONFIG=0
    -DEVENT_POOL_SIZE_CONFIG=256
    -DTIMER_POOL_NUM_CONFIG=15
    -Dintr_ep_in_buf=intr_ep_in_buffer
)

target_compile_options(phon_br50_sdk_usb PRIVATE
    -Wno-unused-parameter
    -Wno-unused-variable
    -Wno-unused-function
    -Wno-sign-compare
    -Wno-missing-field-initializers
)

add_library(phon_platform_br50 STATIC
    boot_diag.c
    sdk_cfg/sdk_sys_cfg.c
    sdk_cfg/sdk_log_tags.c
    sdk_cfg/sdk_media_cfg.c
    p11/p11_wom_isr.c
    p11/p11_loader.c
    hal_gpio_i2c_adc.c
    hal_pm_wdt.c
    hal_flash_sfc.c
    hal_usb_composite.c
    hal_audio_hw.c
    hal_sram.c
    $<TARGET_OBJECTS:phon_br50_sdk_usb>
)
if(PHON_ENABLE_BT)
    target_sources(phon_platform_br50 PRIVATE
        sdk_cfg/sdk_bt_cfg.c
        a2dp_player.c
        a2dp_format.c
        a2dp_flow.c
        a2dp_volume.c
        hfp_audio.c
        hfp_mic.c
        hal_bt_radio.c
        hal_ble_gatt.c
        ble_advertising.c
        lea_unicast.c
        lea_mic.c
        lea_auracast.c
    )
endif()
if(PHON_ENABLE_AUDIO_CODECS)
    target_sources(phon_platform_br50 PRIVATE
        uac_player.c
        peq_selftest.c
        peq_engine.c
        peq_node.c
        peq_worker.c
        audio_fx_chain.c
        open_limiter_plc_bridge.c
    )
endif()
if(PHON_ENABLE_ANC)
    target_sources(phon_platform_br50 PRIVATE
        anc_backend.c
        anc_dma_drc.c
        anc_overlay.c
        anc_resfile_diag.c
    )
endif()
target_link_libraries(phon_platform_br50 PRIVATE
    phon_board
)

if(PHON_AUDIO_TRACE)
    target_sources(phon_platform_br50 PRIVATE
        a2dp_balance.c
        audio_profile.c
        dac_profile.c
        graph_trace.c
        ldac_profile.c
        peq_clock_diag.c
        peq_profile.c
    )
    target_compile_definitions(phon_platform_br50 PRIVATE PHON_AUDIO_TRACE=1)
endif()

# BEFORE guarantees platform/br50/include/{sdk_config.h,board_config.h,app_config.h}
# take precedence over ${JIELI_SDK_ROOT}/apps/earphone/board/br50/.
target_include_directories(phon_platform_br50 BEFORE PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_include_directories(phon_platform_br50 PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../../bsp/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../services/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../proto/include"
)

if(PHON_APP_DOOM)
    target_link_libraries(phon_platform_br50 PUBLIC phon_hal PRIVATE phon_common_util)
else()
    target_link_libraries(phon_platform_br50 PUBLIC phon_hal PRIVATE phon_dsp phon_common_util)
endif()

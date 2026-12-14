add_library(phon_services STATIC
    src/ota_crypto.c
    src/ota_dualbank.c
    src/tentative_boot.c
    src/crash_store.c
    src/battery.c
    src/anc_coeff_layout.c
    src/anc_mgr.c
    src/smart_anc.c
    src/fit_calib.c
    src/audio_router.c
    src/bt_audio_mgr.c
    src/auracast_mgr.c
    src/ecosystem.c
    src/smart_sleep.c
    src/touch_mgr.c
    src/led_mgr.c
    src/usb_console.c
    src/usb_cli_cmds.c
    src/usb_cli_smart_anc.c
)
if(PHON_AUDIO_TRACE)
    target_sources(phon_services PRIVATE src/usb_profile_cmds.c)
    target_compile_definitions(phon_services PRIVATE PHON_AUDIO_TRACE=1)
endif()

target_include_directories(phon_services PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(phon_services PUBLIC
    phon_hal
    phon_bsp
    phon_drivers
    phon_dsp
)

target_compile_features(phon_services PUBLIC c_std_11)

add_library(phon_platform_sim STATIC
    sim_board_bus.c
    sim_flash_ecdsa.c
    sim_bt_audio_usb.c
    sim_smart_anc.c
)

target_include_directories(phon_platform_sim PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

if(PHON_APP_DOOM)
    target_link_libraries(phon_platform_sim PUBLIC
        phon_hal
        PRIVATE phon_board
    )
else()
    target_link_libraries(phon_platform_sim PUBLIC
        phon_hal
        PRIVATE phon_dsp phon_board
    )
endif()

target_compile_features(phon_platform_sim PUBLIC c_std_11)

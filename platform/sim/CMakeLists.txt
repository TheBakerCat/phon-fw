add_library(s40_platform_sim STATIC
    sim_board_bus.c
    sim_flash_ecdsa.c
    sim_bt_audio_usb.c
    sim_smart_anc.c
)

target_include_directories(s40_platform_sim PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(s40_platform_sim PUBLIC
    s40_hal
    PRIVATE s40_dsp
)

target_compile_features(s40_platform_sim PUBLIC c_std_11)

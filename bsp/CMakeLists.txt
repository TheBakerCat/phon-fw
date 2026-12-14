add_library(phon_bsp STATIC
    src/adkey.c
    src/led_probe.c
    src/board_init.c
)

target_include_directories(phon_bsp PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(phon_bsp PUBLIC
    phon_board
    phon_hal
)

target_compile_features(phon_bsp PUBLIC c_std_11)

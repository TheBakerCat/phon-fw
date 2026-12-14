add_library(s40_bsp STATIC
    src/adkey.c
    src/led_probe.c
    src/board_init.c
)

target_include_directories(s40_bsp PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(s40_bsp PUBLIC
    s40_board
    s40_hal
)

target_compile_features(s40_bsp PUBLIC c_std_11)

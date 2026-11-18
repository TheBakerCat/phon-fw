add_library(s40_drivers STATIC
    src/icm42607p_core.c
    src/icm42607p_fifo.c
    src/icm42607p_wom_probe.c
)

target_include_directories(s40_drivers PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(s40_drivers PUBLIC
    s40_hal
    s40_bsp
)

target_compile_features(s40_drivers PUBLIC c_std_11)

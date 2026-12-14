add_library(phon_drivers STATIC
    src/icm42607p_core.c
    src/icm42607p_fifo.c
    src/icm42607p_wom_probe.c
)

target_include_directories(phon_drivers PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(phon_drivers PUBLIC
    phon_hal
    phon_bsp
)

target_compile_features(phon_drivers PUBLIC c_std_11)
